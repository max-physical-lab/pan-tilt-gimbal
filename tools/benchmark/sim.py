"""Virtual-time gimbal: runs the whole pipeline (runner, capture, JSON) with no hardware.

The path is planned by the control runtime's own code (``plan_operator_t_ref_path`` and the coordinated planner it
drives), so durations and trajectories match what the real runtime would fly. Around that it models only what the
benchmark observes: a first-order drive lag, 0x35 encoder quantisation in an unaligned raw frame, F5 command rows,
a gyro/accelerometer stream, optional injected ripple, and motor power that grows with speed. A path started with
``encoder_poll_hz`` is polled on its F5 grid: every ``update_rate_hz / encoder_poll_hz``-th F5 slot sends one query per
axis and the reply comes back after a log-normal round trip (median 1.4 ms, p99 about 6 ms, the measured soft-poll
figures), as an encoder row of source ``poll``. Time advances only in ``sleep``.
"""

from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from gimbalctl.motion.coordinated_planner import CoordinatedWaypointPlanner
from gimbalctl.motion.operator_path import plan_operator_t_ref_path
from gimbalctl.motion.value_types import AxisLimits

from benchmark.port import AXES, COUNTS_PER_MOTOR_REV, GEAR_RATIO, BenchmarkError, CanCounters, PowerReading, SetupLost

IMU_PERIOD_S = 1.0 / 52.8
HOLD_PERIOD_S = 0.5  # the runtime re-sends the last target this often once the path has ended
HOLD_FOR_S = 2.0
STEP_S = 0.001
POLL_PERIOD_MS = 20  # the runtime's own encoder poll while no auto-return is configured
POLL_RTT_MEDIAN_MS = 1.4  # round trip of a slot poll as measured on the Pi: median ...
POLL_RTT_SIGMA = 0.626  # ... and log-normal spread putting p99 at about 6 ms
POLL_RTT_CAP_MS = 12.0
SETTLE_S = 0.3
RAW_OFFSET_COUNTS = {1: 123456, 2: -98765}
GYRO_BIAS_DPS = (2.0, -5.6, -2.9)
DEFAULT_LIMITS = {"max_velocity_degrees_per_second": 360.0, "max_acceleration_degrees_per_second_squared": 5000.0, "max_jerk_degrees_per_second_cubed": 60000.0}


@dataclass
class SimGimbal:
    drive_lag_s: float = 0.03
    ripple_deg: float = 0.0
    ripple_hz: float = 30.0
    powered: bool = True
    bus_dies_at_s: float | None = None  # seconds into the path after which no 0x35 frame arrives any more; F5 writes keep "succeeding", as on the real bus
    stream_ends_with_path: bool = False  # like the runtime, which traces 0x35 rows only while an axis moves or settles
    now: float = 1000.0
    log: list[str] = field(default_factory=list)
    poll_loss_every: int = 0  # every n-th slot poll reply never arrives (0: none)
    supports_slot_polling: bool = True  # False: a runtime that predates encoder_poll_hz, which ignores the field
    seed: int = 7

    def __post_init__(self) -> None:
        self._ref = {1: False, 2: False}
        self._enabled = {1: self.powered, 2: self.powered}
        self._auto_return = {1: 0, 2: 0}  # period in ms per axis, 0 = off
        self._command_period_s = 0.005
        self._planner: CoordinatedWaypointPlanner | None = None
        self._t0 = 0.0
        self._settle_until = 0.0
        self._pose, self._vel = np.zeros(2), np.zeros(2)
        self._plant = np.zeros(2)
        self._path_started = False
        self._imu_on = False
        self._enc_rows: dict[int, list] = {1: [], 2: []}
        self._enc_counted = {1: 0, 2: 0}  # the receiver numbers every 0x35 frame it gets, traced or not, and never restarts
        self._cmd_rows: dict[int, list] = {1: [], 2: []}
        self._imu_rows: list[dict[str, Any]] = []
        self._next_enc = self._next_cmd = self._next_imu = self.now
        self._hold_until = self._next_hold = 0.0
        self._f5_frames = self._relayed_frames = self._rx_frames = 0  # modelled bus traffic: the servos answer no F5, so the received frames are the 0x35 stream
        self._power = PowerReading(self.now, {1: 2.0, 2: 4.0})
        self._rng = np.random.default_rng(self.seed)
        self._poll_every = 0  # F5 slots between two slot polls of the running path (0: not polling on the grid)
        self._slot = 0
        self._poll_pending: list[tuple[float, int, float, float]] = []  # (reply due, node, query time, next F5 due)
        self._polls_sent = self._poll_replies = self._poll_timeouts = 0

    # -- time --------------------------------------------------------------------------------------------------
    def clock(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        end = self.now + seconds
        while self.now < end - 1e-12:
            self._step(min(STEP_S, end - self.now))

    def _step(self, dt: float) -> None:
        self.now += dt
        if self._planner is not None:
            elapsed = self.now - self._t0
            sample = self._planner.sample(min(elapsed, self._planner.duration_seconds))
            self._pose = np.array([sample[n][0] for n in AXES])
            self._vel = np.array([sample[n][1] for n in AXES]) if elapsed < self._planner.duration_seconds else np.zeros(2)
            if elapsed >= self._planner.duration_seconds:
                self._planner = None
                self._settle_until = self.now + SETTLE_S
                self._hold_until, self._next_hold = self.now + HOLD_FOR_S, self.now + HOLD_PERIOD_S
        self._plant += (self._pose - self._plant) * (1.0 - math.exp(-dt / self.drive_lag_s))
        self._deliver_poll_replies()
        if self.now >= self._next_cmd:
            self._next_cmd += self._command_period_s
            if self._planner is not None:
                elapsed = self.now - self._t0
                self._command("sim-path", elapsed / self._planner.duration_seconds, segment=self._segment(elapsed))
        if self.now >= self._next_hold and self.now <= self._hold_until and self._planner is None:
            self._next_hold += HOLD_PERIOD_S
            self._command(None, None, hold=True)
        if self.now >= self._next_enc:
            streaming = any(self._auto_return.values())  # without auto-return the runtime polls each axis on its own 20 ms timer
            self._next_enc += min((ms for ms in self._auto_return.values() if ms), default=POLL_PERIOD_MS) / 1000.0
            on_grid = bool(self._poll_every) and self._planner is not None  # the timer yields to the slot polls while they run
            for axis, node in enumerate(AXES):
                if on_grid or (streaming and not self._auto_return[node]) or self._bus_dead() or self._stream_ended():
                    continue
                self._enc_counted[node] += 1
                if not self._path_started:  # the runtime traces 0x35 rows only from the first path on
                    continue
                if not streaming:  # the runtime's own polls are received frames but leave no trace rows (seen on the real runtime)
                    self._rx_frames += 1
                    continue
                degrees = float(self._plant[axis]) + self.ripple_deg * math.sin(2 * math.pi * self.ripple_hz * self.now)
                counts = round(degrees * GEAR_RATIO[node] / 360.0 * COUNTS_PER_MOTOR_REV) + RAW_OFFSET_COUNTS[node]
                self._rx_frames += 1
                self._enc_rows[node].append({
                    "sequence": len(self._enc_rows[node]) + 1, "sample_kind": "raw_encoder_0x35_telemetry", "status": "ok",
                    "monotonic": self.now, "raw_encoder_counts_0x35": counts, "source_sequence": self._enc_counted[node], "stream_generation": 1,
                    "source": "auto_return" if streaming else "poll",
                })
        if self._imu_on and self.now >= self._next_imu:
            self._next_imu += IMU_PERIOD_S
            gyro = [float(self._vel[0]) + GYRO_BIAS_DPS[0], float(self._vel[1]) + GYRO_BIAS_DPS[1], GYRO_BIAS_DPS[2]]
            self._imu_rows.append({
                "source_id": "sim", "sequence": len(self._imu_rows) + 1, "timestamp_ms": int(self.now * 1000.0), "monotonic": self.now,
                "gyro_monotonic": self.now, "accel_monotonic": self.now, "gyro_dps": gyro, "accel_g": [0.0, 0.0, 1.0], "client_receive_s": self.now,
            })
        speed = np.abs(self._vel)
        self._power = PowerReading(self.now, {n: 2.0 * n + 0.01 * speed[n - 1] for n in AXES})

    def _deliver_poll_replies(self) -> None:
        due = sorted(x for x in self._poll_pending if x[0] <= self.now)
        if not due:
            return
        self._poll_pending = [x for x in self._poll_pending if x[0] > self.now]
        for at, node, requested, next_f5 in due:
            self._poll_replies += 1
            lost = self.poll_loss_every and self._poll_replies % self.poll_loss_every == 0
            if lost or self._bus_dead():
                self._poll_timeouts += 1
                continue
            self._enc_counted[node] += 1
            self._rx_frames += 1
            degrees = float(self._plant[node - 1]) + self.ripple_deg * math.sin(2 * math.pi * self.ripple_hz * at)
            counts = round(degrees * GEAR_RATIO[node] / 360.0 * COUNTS_PER_MOTOR_REV) + RAW_OFFSET_COUNTS[node]
            self._enc_rows[node].append({
                "sequence": len(self._enc_rows[node]) + 1, "sample_kind": "raw_encoder_0x35_telemetry", "status": "ok",
                "monotonic": at, "raw_encoder_counts_0x35": counts, "source_sequence": self._enc_counted[node], "stream_generation": 1,
                "source": "poll", "poll_rtt_ms": round((at - requested) * 1000.0, 3), "reply_to_next_f5_margin_ms": round((next_f5 - at) * 1000.0, 3),
            })

    def _schedule_slot_polls(self) -> None:
        """The pacer writes one query per axis with this F5 slot; each is answered after its own round trip."""
        self._slot += 1
        if self._slot % self._poll_every:
            return
        for node in AXES:
            rtt_ms = min(POLL_RTT_CAP_MS, float(self._rng.lognormal(math.log(POLL_RTT_MEDIAN_MS), POLL_RTT_SIGMA)))
            self._poll_pending.append((self.now + rtt_ms / 1000.0, node, self.now, self.now + self._command_period_s))
        self._polls_sent += len(AXES)

    def _bus_dead(self) -> bool:
        return self.bus_dies_at_s is not None and self._path_started and self.now >= self._t0 + self.bus_dies_at_s

    def _stream_ended(self) -> bool:
        return self.stream_ends_with_path and self._path_started and self._planner is None and self.now >= self._settle_until

    def _segment(self, elapsed: float) -> tuple[int, int]:
        """The runtime's own labelling: the index of the planner segment holding ``elapsed`` and the segment count."""
        bounds = np.cumsum(self._planner.segment_durations).tolist()
        return min(len(bounds) - 1, bisect_right(bounds, elapsed)), len(bounds)

    def _command(self, path_id: str | None, progress: float | None, *, hold: bool = False, segment: tuple[int, int] | None = None) -> None:
        if hold:
            self._relayed_frames += len(AXES)
        else:
            self._f5_frames += len(AXES)
        for axis, node in enumerate(AXES):
            row = {
                "sequence": len(self._cmd_rows[node]) + 1, "monotonic": self.now, "position_degrees": float(self._pose[axis]),
                "path_id": path_id, "path_progress_normalized": progress, "can_write_duration_ms": 0.05,
                "path_segment_index": None if segment is None else segment[0], "path_segment_count": None if segment is None else segment[1],
                "write_status": "success", "write_error_type": None, "write_error_message": None, "stale_generation_at_completion": False,
            }
            self._cmd_rows[node].append(row | {"hold": True} if hold else row)
        if self._poll_every and not hold:
            self._schedule_slot_polls()

    # -- reads -------------------------------------------------------------------------------------------------
    def release_identity(self) -> dict[str, Any]:
        return {"control_core": {"release_id": "simulated"}, "facade": {"release_id": "simulated"}}

    def status(self) -> dict:
        return {
            "motor_power": {"enabled": self.powered}, "readiness": {"state": "ready" if self.powered else "off"},
            "axes": [{"node_id": n, "online": self.powered, "can_enabled": self._enabled[n], "collision": False} for n in AXES],
        }

    def motion_snapshot(self) -> dict[str, Any]:
        axes = {}
        for node in AXES:
            axes[str(node)] = {
                "reference_captured": self._ref[node], "state": ("settled" if self._path_started else "ready") if self._ref[node] else "idle",
                "planned_position_degrees": float(self._pose[node - 1]), "feedback_age_seconds": 0.0,
                "position_range_degrees": {"minimum": None, "maximum": None}, **DEFAULT_LIMITS,
            }
        return {"axes": axes}

    def power(self) -> PowerReading | None:
        return self._power

    def can_counters(self) -> CanCounters | None:
        return CanCounters(
            self.now, self._f5_frames, self._relayed_frames, self._rx_frames, 0,
            polls_scheduled=self._polls_sent, polls_sent=self._polls_sent, poll_timeouts=self._poll_timeouts,
        )

    def path_state(self) -> str | None:
        if self._planner is not None:
            return "running"
        if self._bus_dead():  # like the runtime, which notices only once the path is over
            return "fault"
        return "awaiting_encoder_settle" if self.now < self._settle_until else None

    def encoder_rows(self, node: int, after: int):
        rows = self._enc_rows[node][after:after + 4096]
        return rows, after + len(rows)

    def command_rows(self, node: int, after: int):
        rows = self._cmd_rows[node][after:after + 4096]
        return rows, after + len(rows)

    def start_imu(self) -> None:
        self._imu_on = True

    def stop_imu(self) -> None:
        self._imu_on = False

    def imu_rows(self, after: int):
        rows = self._imu_rows[after:]
        return rows, after + len(rows)

    # -- commands ----------------------------------------------------------------------------------------------
    def start_path(self, waypoints, t_ref_s, rate_hz, encoder_poll_hz=None) -> dict[str, Any]:
        if not all(self._ref.values()):
            raise BenchmarkError("sim: position reference not captured")
        waited = 0.0
        while self.path_state() is not None:  # like the real API client, wait for the previous path to finish settling
            if waited > 30.0:
                raise BenchmarkError("sim: axes did not settle")
            self.sleep(0.05)
            waited += 0.05
        snapshot = self.motion_snapshot()
        maps = [{1: pan, 2: tilt} for pan, tilt in waypoints]
        scale = plan_operator_t_ref_path(snapshot, maps, t_ref_seconds=t_ref_s)
        if scale.status != "ready":
            return {"status": scale.status, "reason": scale.reason}
        limits = {n: _limits(snapshot["axes"][str(n)]) for n in AXES}
        start = {n: float(self._pose[n - 1]) for n in AXES}
        self._command_period_s = 1.0 / rate_hz
        self._poll_every = 0
        if encoder_poll_hz and self.supports_slot_polling:
            if not 50 <= encoder_poll_hz <= rate_hz or rate_hz % encoder_poll_hz:
                return {"status": "invalid", "reason": f"sim: encoder_poll_hz {encoder_poll_hz} must divide update_rate_hz {rate_hz} and be at least 50"}
            self._poll_every, self._slot = rate_hz // encoder_poll_hz, 0
        self._planner = CoordinatedWaypointPlanner(limits, start, maps, requested_duration_seconds=scale.requested_duration_seconds)
        self._t0 = self.now
        self._path_started = True
        started: dict[str, Any] = {"status": "started", "path": {"state": "running", "duration_seconds": self._planner.duration_seconds, "waypoint_count": len(waypoints)}}
        return started | ({"encoder_poll_hz": encoder_poll_hz} if self.supports_slot_polling else {})

    def cancel_path(self) -> None:
        if self._planner is not None:  # a stop is not a plan: hold where the drive is
            self._planner = None
            self._vel = np.zeros(2)
            self._settle_until = self.now + SETTLE_S

    def enable_axis(self, node: int) -> None:
        self._enabled[node] = True

    def set_encoder_auto_return(self, node: int, period_ms: int, allow_unsafe: bool = False) -> None:
        if self._bus_dead():
            raise BenchmarkError("sim: HTTP 503: drive reconcile is backing off after an unanswered attempt")
        self._auto_return[node] = period_ms

    def capture_reference(self, node: int) -> None:
        self._ref[node] = True
        self._pose[node - 1] = self._plant[node - 1] = 0.0
        self._path_started = False
        self._enc_rows[node].clear()  # like the real runtime, a new reference empties the trace rings and restarts their sequences
        self._poll_pending = [x for x in self._poll_pending if x[1] != node]
        self._cmd_rows[node].clear()

    def confirm_enabled(self, rate_hz: int | None = None, encoder_poll_hz: int | None = None) -> None:
        if encoder_poll_hz and not self.supports_slot_polling:
            raise BenchmarkError("sim: the control runtime did not take encoder_poll_hz: it predates slot polling")
        if not all(self._enabled.values()):
            raise SetupLost("sim: an axis lost its enable ack")

    def release(self, node: int) -> None:
        if self._planner is not None:
            raise BenchmarkError("sim: axis still moving")
        if self._bus_dead():
            raise BenchmarkError("sim: HTTP 409: axis is in fault")
        self._ref[node] = False


def _limits(axis: dict[str, Any]) -> AxisLimits:
    return AxisLimits(
        axis["max_velocity_degrees_per_second"], axis["max_acceleration_degrees_per_second_squared"], axis["max_jerk_degrees_per_second_cubed"], None, None,
    )
