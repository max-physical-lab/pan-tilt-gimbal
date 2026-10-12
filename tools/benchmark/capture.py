"""In-memory capture of everything a run observes: encoder, F5 command, IMU and motor-power time series plus run marks.

Rows are kept exactly as the sources served them. Encoder, command and IMU rows carry the Pi's monotonic clock;
marks and power readings carry the client's, and ``client_minus_device_s`` converts between the two.

On a real-time port (HTTP) a background thread polls, so a poll that stalls for seconds (the runtime holds its lock
through CAN timeouts) never delays the runner. On a virtual-time port (the simulator) time only advances inside
``wait``, so polling stays inline.
"""

from __future__ import annotations

import threading
from dataclasses import asdict
from typing import Any

from benchmark import health
from benchmark.port import AXES, BenchmarkError, GimbalPort
from benchmark.safety import ACTIVE_PATH_STATES, FAULT_PATH_STATES, Guard

POLL_SECONDS = 0.05  # ~12 encoder rows per axis per poll at 250 Hz; the API rings hold ~30 s, so there is ample slack
POWER_SECONDS = 0.2
GUARD_EVERY_POLLS = 4
WAIT_SLICE_SECONDS = 0.02
ENCODER_KIND = "raw_encoder_0x35_telemetry"  # 0x31 settle rows live in another coordinate frame and are not motion samples


class Capture:
    def __init__(self, port: GimbalPort, guard: Guard | None = None) -> None:
        self.port, self._guard = port, guard
        self._background = bool(getattr(port, "real_time", False))
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._failure: BaseException | None = None
        self._abort: str | None = None
        self._polls = 0
        self._last_power = -1e9
        self._reading = None
        self._offset: float | None = None  # min over polls of (client time - newest device row time)
        self._cursor: dict[tuple[str, int], int] = {}  # from sequence 0: capturing the reference empties the API's rings
        self._imu_cursor = 0
        self._watching = False
        self._armed_device_s: float | None = None
        self._silent: dict[int, dict[str, Any]] = {}  # axis -> the first time its encoder stream was found silent
        self._confirmed = False
        self.events: list[dict[str, Any]] = []
        self.encoder: dict[int, list[dict[str, Any]]] = {n: [] for n in AXES}
        self.commands: dict[int, list[dict[str, Any]]] = {n: [] for n in AXES}
        self.imu: list[dict[str, Any]] = []
        self.power: list[dict[str, Any]] = []
        self.can_counters: list[dict[str, Any]] = []
        self.gap_rows = {"encoder": 0, "commands": 0}
        self.skipped_rows = {"encoder_other_kind": 0}

    def mark(self, label: str, **fields: Any) -> None:
        self.events.append({"t": self.port.clock(), "label": label, **fields})

    # -- polling -----------------------------------------------------------------------------------------------
    def poll(self) -> None:
        """Pull whatever new rows the sources have; called often enough that the API's 8192-row rings never overflow."""
        for node in AXES:
            for stream, fetch, sink in (("encoder", self.port.encoder_rows, self.encoder[node]), ("commands", self.port.command_rows, self.commands[node])):
                before, previous = self.port.clock(), self._cursor.get((stream, node), 0)
                rows, latest = fetch(node, previous)
                midpoint = (before + self.port.clock()) / 2.0
                self._cursor[(stream, node)] = latest
                if rows and isinstance(rows[-1].get("monotonic"), (int, float)):
                    sample = midpoint - float(rows[-1]["monotonic"])
                    self._offset = sample if self._offset is None else min(self._offset, sample)
                expected = previous + 1 if previous else (rows[0]["sequence"] if rows else 0)
                for row in rows:
                    if row["sequence"] != expected:
                        self.gap_rows[stream] += row["sequence"] - expected  # rows the API ring dropped before we polled
                    expected = row["sequence"] + 1
                    if stream == "encoder" and row.get("sample_kind") != ENCODER_KIND:
                        self.skipped_rows["encoder_other_kind"] += 1
                        continue
                    sink.append(row)
                if stream == "encoder":
                    self._note_silence(node, midpoint)
        rows, self._imu_cursor = self.port.imu_rows(self._imu_cursor)
        self.imu.extend(rows)
        now = self.port.clock()
        if now - self._last_power >= POWER_SECONDS:
            self._last_power = now
            reading = self.port.power()
            if reading is not None:
                self._reading = reading
                self.power.append({"t": reading.t, "watts": {str(n): w for n, w in reading.motor_watts.items()}, "saturated": reading.saturated})

    # -- liveness of the encoder stream ------------------------------------------------------------------------
    def watch(self, on: bool) -> None:
        """Judge the encoder streams' liveness from now on (the trajectory is running), or stop judging it.

        The runner switches the watch off at the planned end of the path: afterwards the runtime traces rows only while it
        settles, and those rows may legitimately pause.
        """
        self._armed_device_s = None if self._offset is None or not on else self.port.clock() - self._offset
        self._watching = on

    @property
    def bus_dead(self) -> bool:
        return self._confirmed

    def _note_silence(self, node: int, midpoint: float) -> None:
        rows = self.encoder[node]
        if not self._watching or self._offset is None or node in self._silent:
            return
        if self._armed_device_s is None:
            self._armed_device_s = midpoint - self._offset  # the offset was unknown when the watch began
        newest = max(float(rows[-1]["monotonic"]) if rows else self._armed_device_s, self._armed_device_s)  # a stalled start is not silence
        quiet = (midpoint - self._offset) - newest
        if quiet > health.SILENCE_SECONDS:
            self._silent[node] = {"node": node, "silent_s": round(quiet, 3), "last_row_device_s": newest}

    def stream_failure(self) -> str | None:
        """Why the run must stop: an encoder stream went silent while the runtime still reports an active (or faulted) path.

        A stream that falls silent because the path has ended is not a failure, so the runtime is asked before aborting.
        """
        if not self._silent:
            return None
        if not self._confirmed:
            try:
                state = self.port.path_state()
            except BenchmarkError:
                return None  # cannot tell now; the next poll asks again
            if state not in ACTIVE_PATH_STATES and state not in FAULT_PATH_STATES:
                self._silent.clear()
                self._watching = False
                return None
            self._confirmed = True
        return health.describe(list(self._silent.values()))

    def sample_counters(self) -> None:
        """Read the CAN owner's frame counters now.

        Only at calm moments, never on a schedule: they come from the ~85 kB status page, which the runtime serves from a
        cache that lags by up to a second, so only totals over long windows mean anything, and polling it loads the Pi.
        """
        reading = self.port.can_counters()
        if reading is not None:
            self.can_counters.append(asdict(reading))

    def start(self) -> None:
        """Begin background polling (real-time ports only); the guard is then checked from the polling thread."""
        if not self._background or self._thread is not None:
            return
        self._thread = threading.Thread(target=self._poll_forever, name="benchmark-capture", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
            self._thread = None

    def _poll_forever(self) -> None:
        polls = 0
        while not self._stop.is_set():
            try:
                self.poll()
                polls += 1
                if self._abort is None:
                    self._abort = self.stream_failure()
                if self._guard is not None and polls % GUARD_EVERY_POLLS == 0 and self._abort is None:
                    self._abort = self._guard.check(self._reading)
            except BaseException as exc:  # noqa: BLE001 - handed to the runner thread, which tears the run down
                self._failure = exc
                return
            self._stop.wait(POLL_SECONDS)

    def wait(self, seconds: float) -> str | None:
        """Sleep ``seconds`` of the port's clock while recording; returns the guard's abort reason if it fires.

        The deadline is read from the clock, not counted in sleeps: a slow poll must not stretch the wait.
        """
        end = self.port.clock() + seconds
        while True:
            if self._thread is not None:
                if self._failure is not None:
                    raise self._failure
                if self._abort:
                    return self._abort
            remaining = end - self.port.clock()
            if remaining <= 1e-9:
                return None
            if self._thread is not None:
                self.port.sleep(min(WAIT_SLICE_SECONDS, remaining))
                continue
            self.port.sleep(min(POLL_SECONDS, remaining))
            self.poll()
            self._polls += 1
            if reason := self.stream_failure():
                return reason
            if self._guard is not None and self._polls % GUARD_EVERY_POLLS == 0:
                reason = self._guard.check(self.port.power())
                if reason:
                    return reason

    # -- result ------------------------------------------------------------------------------------------------
    def data(self) -> dict[str, Any]:
        offset = self._offset
        return {
            "clock": {
                "client_minus_device_s": offset,
                "note": "client time = device (Pi monotonic) time + client_minus_device_s; events and power are on the client clock, "
                        "encoder/commands/imu rows on the device clock (IMU rows also carry client_receive_s)",
            },
            "events": [e | {"t_device": None if offset is None else e["t"] - offset} for e in self.events],
            "encoder": {str(n): rows for n, rows in self.encoder.items()},
            "commands": {str(n): rows for n, rows in self.commands.items()},
            "imu": self.imu,
            "power": self.power,
            "health": {"stream_silent": list(self._silent.values()) if self._confirmed else []},
            "can_counters": sorted(self.can_counters, key=lambda c: c["t"]),
            "counts": {
                "encoder": {str(n): len(rows) for n, rows in self.encoder.items()},
                "commands": {str(n): len(rows) for n, rows in self.commands.items()},
                "imu": len(self.imu), "power": len(self.power), "can_counters": len(self.can_counters),
                "gap_rows": dict(self.gap_rows), "skipped_rows": dict(self.skipped_rows),
            },
        }
