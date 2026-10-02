from __future__ import annotations

import hashlib
import itertools
import json
from pathlib import Path
import random
import sys
import threading
import time
from datetime import datetime, timezone
import uuid

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from gimbalctl.motion_speed_ladder_runtime import (  # noqa: E402
    CAP_CANARY_PROFILE,
    CONTINUOUS_WAYPOINT_COUNT,
    ENDPOINT_TRACKING_HARD_FAULT_THRESHOLD_DEGREES,
    MAX_CONSECUTIVE_DRIVE_SPEED_READBACK_ERRORS,
    MotionSpeedLadderRuntime,
    SPEED_CAP_LADDER_DPS,
    UPDATE_RATE_CANDIDATES_HZ,
    WAYPOINT_ORDERING_POLICY,
    SweepRuntimeError,
    _encoder_velocity_quantization_margin_dps,
    motion_speed_ladder_f5_command_scale,
)


@pytest.mark.parametrize(
    ("cap_dps", "expected_tilt_field", "expected_tilt_scale"),
    [
        (15.0, 9, 0.9),
        (30.0, 19, 0.95),
        (60.0, 39, 0.975),
        (120.0, 79, 0.9875),
        (240.0, 159, 0.99375),
        (480.0, 319, 0.996875),
        (960.0, 639, 0.9984375),
    ],
)
def test_speed_ladder_compensates_tilt_one_rpm_readback_bias(
    cap_dps: float,
    expected_tilt_field: int,
    expected_tilt_scale: float,
) -> None:
    assert motion_speed_ladder_f5_command_scale(2, cap_dps, 16) == pytest.approx(
        expected_tilt_scale
    )
    assert int(cap_dps * 4 / 6 * expected_tilt_scale + 1e-9) == expected_tilt_field
    assert motion_speed_ladder_f5_command_scale(1, cap_dps, 16) == 1.0
    assert motion_speed_ladder_f5_command_scale(2, cap_dps, 16, policy="nominal") == 1.0


def test_encoder_velocity_quantization_margin_tracks_tilt_ratio_and_sample_interval() -> None:
    margin = _encoder_velocity_quantization_margin_dps(0.109975, 4.0)
    assert margin == pytest.approx(360.0 / (16384 * 4 * 0.109975))
    assert margin == pytest.approx(0.0499, abs=0.0001)
    assert _encoder_velocity_quantization_margin_dps(0.0, 4.0) == 0.0
    assert _encoder_velocity_quantization_margin_dps(0.1, None) == 0.0


def test_screening_geometry_requires_reachable_cap_and_plateau() -> None:
    plan = MotionSpeedLadderRuntime._validate_screening_request({
        "axis": 1,
        "velocity_cap_dps": 30,
        "start_degrees": -58,
        "end_degrees": 58,
    })
    assert plan is not None
    assert plan["f5_speed_command_policy"] == "nominal"
    geometry = MotionSpeedLadderRuntime._screening_geometry(plan, {
        "max_acceleration_degrees_per_second_squared": 20,
        "max_jerk_degrees_per_second_cubed": 80,
        "position_range_degrees": {"minimum": -60, "maximum": 60},
    })
    assert geometry["minimum_distance_to_cap_degrees"] == pytest.approx(52.5)
    assert geometry["minimum_required_distance_degrees"] == pytest.approx(67.5)
    assert geometry["predicted_cap_plateau_seconds"] == pytest.approx(2.1166667)

    too_short = dict(plan, velocity_cap_dps=60.0)
    with pytest.raises(SweepRuntimeError, match="path is too short"):
        MotionSpeedLadderRuntime._screening_geometry(too_short, {
            "max_acceleration_degrees_per_second_squared": 20,
            "max_jerk_degrees_per_second_cubed": 80,
            "position_range_degrees": {"minimum": -60, "maximum": 60},
        })


@pytest.mark.parametrize(
    "screening",
    [
        {"axis": True, "velocity_cap_dps": 30, "start_degrees": -58, "end_degrees": 58},
        {"axis": 1, "velocity_cap_dps": 45, "start_degrees": -58, "end_degrees": 58},
        {"axis": 1, "velocity_cap_dps": 30, "start_degrees": -58, "end_degrees": 58, "update_rate_hz": 750},
        {"axis": 1, "velocity_cap_dps": 30, "start_degrees": -58, "end_degrees": 58, "f5_speed_command_policy": "faster"},
        {"axis": 1, "velocity_cap_dps": 30, "start_degrees": -58, "end_degrees": 58, "f5_speed_command_scale": True},
        {"axis": 1, "velocity_cap_dps": 30, "start_degrees": -58, "end_degrees": 58, "f5_speed_command_scale": 1.01},
        {"axis": 1, "velocity_cap_dps": 30, "start_degrees": -58, "end_degrees": 58, "f5_speed_command_scale": 0.9, "f5_speed_command_policy": "nominal"},
        {"axis": 1, "velocity_cap_dps": 30, "start_degrees": -58, "end_degrees": 58, "unexpected": 1},
    ],
)
def test_screening_request_rejects_ambiguous_or_unsupported_fields(screening: dict) -> None:
    with pytest.raises(ValueError):
        MotionSpeedLadderRuntime._validate_screening_request(screening)


class _FakeMotionPlant:
    def __init__(self, root: Path) -> None:
        self.root = root
        self.lock = threading.RLock()
        self.rate = 100
        self.active_session: str | None = None
        self.clock = time.monotonic()
        self.caps = {1: 15.0, 2: 15.0}
        self.profile_caps = {1: 15.0, 2: 15.0}
        self.profile_command_scales = {1: 0.97, 2: 0.97}
        self.cap_policies: list[dict[int, str]] = []
        self.cap_scale_overrides: list[dict[int, float]] = []
        self.can_enabled = {1: False, 2: False}
        self.can_enable_changes: list[tuple[int, bool]] = []
        self.waypoint_duration_seconds = 1.0
        self.axes = {
            str(axis): {
                "state": "speed",
                "reference_captured": False,
                "position_range_degrees": {"minimum": -360.0, "maximum": 360.0},
                "max_velocity_degrees_per_second": 15.0,
                "max_acceleration_degrees_per_second_squared": 20.0,
                "max_jerk_degrees_per_second_cubed": 80.0,
                "gear_reduction_ratio_motor_rev_per_platform_rev": 6.0 if axis == 1 else 4.0,
                "motor_subdivision": 16,
                "f5_speed_command_scale": 0.97,
                "trace_sequence": 0,
                "observed_speed_sequence": 0,
                "encoder_feedback_sequence": 0,
                "due_tick_count": 0,
                "successful_f5_write_count": 0,
                "missed_deadline_count": 0,
                "command_loss_ratio": 0.0,
                "deadline_miss_ratio": 0.0,
                "f5_write_error_count": 0,
                "busy_tick_count": 0,
            }
            for axis in (1, 2)
        }
        self.traces = {axis: {kind: [] for kind in ("command", "speed", "encoder")} for axis in (1, 2)}
        self.capture_files: dict[str, Path] = {}
        self.runtime_health = {"ready": True, "reason": None}
        self.fail_health_after_first_move = False
        self.fault_axis_on_move: int | None = None
        self.overspeed_axis: int | None = None
        self.overspeed_dps = 16.5
        self.speed_readback_failure_axis: int | None = None
        self.emergency_stop_count = 0
        self.emergency_stop_confirmed = True
        self.stop_count = 0
        self.move_calls: list[tuple[int, float, dict[int, float]]] = []
        self.capture_motion_encoder = False

    def snapshot(self) -> dict:
        with self.lock:
            return {"requested_update_rate_hz": self.rate, "axes": json.loads(json.dumps(self.axes))}

    def capture_reference(self, session_id: str, axis: int) -> dict:
        with self.lock:
            assert self.can_enabled[axis] is True
            state = self.axes[str(axis)]
            state["state"] = "ready"
            state["reference_captured"] = True
            return {
                "status": "ok",
                "motion": {
                    "reference_captured": True,
                    "reference_coordinate_counts": 0,
                "position_range_degrees": state["position_range_degrees"],
                "f5_speed_command_scale": state["f5_speed_command_scale"],
                "max_acceleration_degrees_per_second_squared": state[
                    "max_acceleration_degrees_per_second_squared"
                ],
                "max_jerk_degrees_per_second_cubed": state[
                    "max_jerk_degrees_per_second_cubed"
                ],
                },
            }

    def set_active(self, session_id: str | None) -> None:
        self.active_session = session_id

    def set_caps(
        self,
        session_id: str,
        caps: dict[int, float],
        command_policy_by_axis: dict[int, str] | None = None,
        command_scale_by_axis: dict[int, float] | None = None,
    ) -> dict:
        self.caps = dict(caps)
        self.cap_policies.append(dict(command_policy_by_axis or {}))
        self.cap_scale_overrides.append(dict(command_scale_by_axis or {}))
        for axis, cap in caps.items():
            self.axes[str(axis)]["max_velocity_degrees_per_second"] = cap
            self.axes[str(axis)]["f5_speed_command_scale"] = (
                command_scale_by_axis[axis]
                if command_scale_by_axis is not None and axis in command_scale_by_axis
                else motion_speed_ladder_f5_command_scale(
                    axis,
                    cap,
                    self.axes[str(axis)]["motor_subdivision"],
                    policy=(command_policy_by_axis or {}).get(axis, "conservative"),
                )
            )
        return {"status": "ok"}

    def set_can_enabled(self, session_id: str, axis: int, enabled: bool) -> dict:
        self.can_enabled[axis] = enabled
        self.can_enable_changes.append((axis, enabled))
        return {
            "status": "ok",
            "node_id": axis,
            "enabled": enabled,
            "stop_readback_rpm": 0 if not enabled else None,
        }

    def set_rate(self, session_id: str, rate: int) -> dict:
        self.rate = rate
        return {"status": "ok", "requested_update_rate_hz": rate}

    def move_target(self, session_id: str, axis: int, target: float) -> dict:
        self.move_calls.append((axis, target, dict(self.caps)))
        self._emit_motion((axis,))
        if self.fault_axis_on_move == axis:
            self.axes[str(axis)]["state"] = "fault"
            self.axes[str(axis)]["write_error"] = "CanTimeout: no speed response"
            self.fault_axis_on_move = None
        if self.fail_health_after_first_move:
            self.runtime_health = {"ready": False, "reason": "test interlock"}
            self.axes[str(axis)]["state"] = "moving"
        return {"status": "accepted", "motion": {"planned_peak_velocity_degrees_per_second": 2.0}}

    def move_waypoints(self, session_id: str, points: list[dict[int, float]]) -> dict:
        self._emit_motion((1, 2))
        return {"status": "accepted", "path": {"duration_seconds": self.waypoint_duration_seconds}}

    def _emit_motion(self, axes: tuple[int, ...]) -> None:
        with self.lock:
            for axis in axes:
                state = self.axes[str(axis)]
                state["state"] = "moving"
                command_rows = []
                for _ in range(12):
                    self.clock += 1.0 / self.rate
                    state["trace_sequence"] += 1
                    row = {
                        "sequence": state["trace_sequence"],
                        "monotonic": round(self.clock, 6),
                        "can_write_duration_ms": 0.4,
                        "position_degrees": 1.0,
                        "velocity_degrees_per_second": (
                            self.caps[axis] if self.capture_motion_encoder else 2.0
                        ),
                        "target_coordinate_counts": 10,
                        "speed_limit_rpm": 20,
                        "planned_acceleration_degrees_per_second_squared": 3.0,
                        "planned_jerk_degrees_per_second_cubed": 4.0,
                    }
                    command_rows.append(row)
                self.traces[axis]["command"].extend(command_rows)
                state["due_tick_count"] += len(command_rows)
                state["successful_f5_write_count"] += len(command_rows)
                speed_sample_count = 6 if axis == self.speed_readback_failure_axis else 2
                for _ in range(speed_sample_count):
                    self.clock += 0.1
                    state["observed_speed_sequence"] += 1
                    speed_row = {
                        "sequence": state["observed_speed_sequence"],
                        "monotonic": round(self.clock, 6),
                        "speed_rpm": -2,
                        "velocity_degrees_per_second": (
                            self.overspeed_dps if axis == self.overspeed_axis else 2.0
                        ),
                    }
                    if axis == self.speed_readback_failure_axis:
                        speed_row.update({"status": "read_error", "error": "fixture timeout"})
                    self.traces[axis]["speed"].append(speed_row)
                    state["encoder_feedback_sequence"] += 1
                    self.traces[axis]["encoder"].append({
                        "sequence": state["encoder_feedback_sequence"],
                        "sample_kind": "settle_feedback",
                        "status": "ok",
                        "monotonic": round(self.clock, 6),
                        "coordinate_counts": 10,
                        "relative_position_degrees": 1.0,
                        "speed_rpm": 0,
                        "speed_degrees_per_second": 0.0,
                        "target_degrees": 1.0,
                        "tracking_error_degrees": 0.01,
                    })
                if self.capture_motion_encoder:
                    for _ in range(4):
                        self.clock += 0.05
                        state["encoder_feedback_sequence"] += 1
                        self.traces[axis]["encoder"].append({
                            "sequence": state["encoder_feedback_sequence"],
                            "sample_kind": "motion_encoder",
                            "status": "ok",
                            "monotonic": round(self.clock, 6),
                            "coordinate_counts": 10,
                            "relative_position_degrees": 1.0,
                            "tracking_error_degrees": 0.01,
                            "encoder_velocity_degrees_per_second": self.caps[axis],
                            "encoder_velocity_radians_per_second": self.caps[axis] * 3.141592653589793 / 180.0,
                            "planned_velocity_degrees_per_second": self.caps[axis],
                            "velocity_error_degrees_per_second": 0.0,
                            "sample_interval_seconds": 0.05,
                        })
                state["state"] = (
                    "moving" if axis == self.speed_readback_failure_axis else "settled"
                )

    def trace_reader(self, axis: int, after: int, limit: int, kind: str) -> dict:
        rows = self.traces[axis][kind]
        selected = [row for row in rows if row["sequence"] > after][:limit]
        return {
            "first_available_sequence": rows[0]["sequence"] if rows else None,
            "latest_sequence": rows[-1]["sequence"] if rows else 0,
            "dropped_samples": 0,
            "samples": selected,
        }

    def imu_capture(self, action: str, run_id: str, session_id: str, metadata: dict) -> dict:
        path = self.root / f"{run_id}.source.jsonl"
        if action == "start":
            path.write_text('{"gyro_dps":[0,0,0]}\n', encoding="utf-8")
            self.capture_files[run_id] = path
            return {"state": "capturing", "run_id": run_id, "path": str(path)}
        raw = path.read_bytes()
        return {
            "state": "complete",
            "run_id": run_id,
            "path": str(path),
            "sha256": hashlib.sha256(raw).hexdigest(),
        }

    def stop_motion(self, session_id: str) -> dict:
        self.stop_count += 1
        for state in self.axes.values():
            if state["reference_captured"]:
                state["state"] = "settled"
        return {"status": "stopping"}

    def emergency_stop(self, session_id: str) -> dict:
        self.emergency_stop_count += 1
        if self.emergency_stop_confirmed:
            self._restore_profile_after_reference_release()
            for state in self.axes.values():
                state["state"] = "speed"
                state["reference_captured"] = False
        return {"all_axes_stopped": self.emergency_stop_confirmed}

    def release_references(self, session_id: str) -> dict:
        self._restore_profile_after_reference_release()
        for state in self.axes.values():
            state["state"] = "speed"
            state["reference_captured"] = False
        return {"released": True}

    def _restore_profile_after_reference_release(self) -> None:
        self.caps = dict(self.profile_caps)
        for axis in (1, 2):
            self.axes[str(axis)]["max_velocity_degrees_per_second"] = self.profile_caps[axis]
            self.axes[str(axis)]["f5_speed_command_scale"] = self.profile_command_scales[axis]

    def runtime(self, root: Path) -> MotionSpeedLadderRuntime:
        return MotionSpeedLadderRuntime(
            experiment_root=root,
            preflight=lambda: {"ready": True},
            monitor=lambda session_id: dict(self.runtime_health),
            set_active=self.set_active,
            capture_reference=self.capture_reference,
            set_can_enabled=self.set_can_enabled,
            set_velocity_caps=self.set_caps,
            set_update_rate=self.set_rate,
            move_target=self.move_target,
            move_waypoints=self.move_waypoints,
            stop_motion=self.stop_motion,
            emergency_stop=self.emergency_stop,
            release_references=self.release_references,
            motion_snapshot=self.snapshot,
            command_trace=lambda axis, after, limit: self.trace_reader(axis, after, limit, "command"),
            speed_trace=lambda axis, after, limit: self.trace_reader(axis, after, limit, "speed"),
            encoder_trace=lambda axis, after, limit: self.trace_reader(axis, after, limit, "encoder"),
            imu_capture=self.imu_capture,
        )


def _make_resumable_source(
    runtime: MotionSpeedLadderRuntime,
    archive_root: Path,
    *,
    session_id: str,
    qualification_session_id: str,
    seed: int,
    speed_scale: float | None = None,
    experiment_mode: str = "full_ladder",
) -> None:
    source_dir = archive_root / f"motion-speed-ladder-20261001T000000Z-{session_id}"
    source_dir.mkdir(parents=True)
    bounds = {1: (-60.0, 60.0), 2: (-180.0, 180.0)}
    plans = runtime._build_targets(seed, bounds)
    (source_dir / "session.json").write_text(json.dumps({
        "schema": "pan-tilt-gimbal.motion-speed-ladder.session.v1",
        "session_id": session_id,
        "seed": seed,
        "qualification_session_id": qualification_session_id,
        "video_recording": False,
    }), encoding="utf-8")
    (source_dir / "plan.json").write_text(json.dumps({
        "schema": "pan-tilt-gimbal.motion-speed-ladder.plan.v1",
        "session_id": session_id,
        "seed": seed,
        "experiment_mode": experiment_mode,
        "bounds_degrees": {str(axis): list(bounds[axis]) for axis in (1, 2)},
        "targets_by_axis": {str(axis): plans[axis]["targets"] for axis in (1, 2)},
        "continuous_waypoints_by_axis": {
            str(axis): plans[axis]["waypoints"] for axis in (1, 2)
        },
        "synchronized_waypoints": plans["synchronized_waypoints"],
    }), encoding="utf-8")
    (source_dir / "events.jsonl").write_text(json.dumps({
        "event": "holding_torque_restored_for_group",
        "details": {
            "references": {
                "1": {"reference_coordinate_counts": 0},
                "2": {"reference_coordinate_counts": 0},
            },
        },
    }) + "\n", encoding="utf-8")
    group_dir = source_dir / "groups" / "axis-1-15dps"
    group_dir.mkdir(parents=True)
    command_rows = [
        {"axis": 1, "sequence": index, "move_index": index, "monotonic": float(index), "hold": False}
        for index in (1, 2)
    ]
    speed_rows = [
        {
            "axis": 1,
            "sequence": index,
            "status": "ok",
            "speed_rpm": 2,
            "velocity_degrees_per_second": 2.0,
        }
        for index in (1, 2)
    ]
    encoder_rows = [
        {
            "axis": 1,
            "move_index": index,
            "monotonic": index + 0.1,
            "tracking_error_degrees": 0.01,
        }
        for index in (1, 2)
    ]
    for filename, rows in (
        ("commands.jsonl", command_rows),
        ("drive-speed-readbacks.jsonl", speed_rows),
        ("encoder-readbacks.jsonl", encoder_rows),
    ):
        (group_dir / filename).write_text(
            "".join(json.dumps(row) + "\n" for row in rows),
            encoding="utf-8",
        )
    (group_dir / "imu.jsonl").write_text('{"gyro_dps":[0,0,0]}\n', encoding="utf-8")
    axis_metrics = {
        **({} if speed_scale is None else {"f5_speed_command_scale": speed_scale}),
        "f5_speed_limit_rpm": int(15.0 * (1.0 if speed_scale is None else speed_scale)),
        "motor_subdivision": 16,
        "f5_command_count": 2,
        "drive_speed_readback_count": 2,
        "drive_readback_peak_velocity_dps": 2.0,
        "measured_update_rate_hz": 100.0,
        "update_interval_ms": {"p95": 10.0},
        "command_loss_ratio": 0.0,
        "deadline_miss_ratio": 0.0,
        "f5_write_error_count": 0,
        "encoder_endpoint_error_degrees": 0.01,
        "encoder_endpoint_move_count": 2,
        "encoder_expected_move_count": 2,
        "encoder_endpoint_coverage_complete": True,
    }
    (group_dir / "summary.json").write_text(json.dumps({
        "schema": "pan-tilt-gimbal.motion-speed-ladder.group.v1",
        "group_id": "axis-1-15dps",
        "stage": "speed_cap_ladder",
        "axis": 1,
        "velocity_cap_dps": 15,
        "label": "Pan at 15 degrees/second cap",
        "error": None,
        "metrics": {
            "requested_update_rate_hz": 100,
            "axes": {"1": axis_metrics, "2": {}},
        },
    }), encoding="utf-8")
    runtime._session_id = session_id
    runtime._session_dir = source_dir
    runtime._seed = seed
    runtime._started_utc = datetime.now(timezone.utc).isoformat()
    runtime._groups_planned = 15
    runtime._groups_finished = 1
    runtime._selected_update_rate_hz = 100
    runtime._qualification_session_id = qualification_session_id
    runtime._control_owner_retained = False
    runtime._finalize_archive(source_dir, "failed", time.monotonic(), "simulated later-group fault")


def test_ladder_plan_is_fixed_seed_bounded_and_contains_return_waypoint() -> None:
    bounds = {1: (-60.0, 60.0), 2: (-180.0, 180.0)}
    first = MotionSpeedLadderRuntime._build_targets(1234, bounds)
    second = MotionSpeedLadderRuntime._build_targets(1234, bounds)
    assert first == second
    for axis, (low, high) in bounds.items():
        assert len(first[axis]["targets"]) == 10
        assert all(low <= target <= high for target in first[axis]["targets"])
        points = first[axis]["waypoints"]
        assert len(points) == 13
        assert points[-1] == {1: 0.0, 2: 0.0}
        assert all(low <= point[axis] <= high for point in points)
        assert [point[axis] for point in points[:-1]] == sorted(
            point[axis] for point in points[:-1]
        )
    assert SPEED_CAP_LADDER_DPS == (15, 30, 60, 120, 240, 480, 960)
    assert UPDATE_RATE_CANDIDATES_HZ == (100, 200, 500)

    tilt_rng = random.Random(1234 + 2 * 104729)
    for _ in range(10):
        tilt_rng.uniform(*bounds[2])
    expected_tilt_waypoints = sorted(
        round(tilt_rng.uniform(*bounds[2]), 3)
        for _ in range(CONTINUOUS_WAYPOINT_COUNT)
    )
    assert [point[2] for point in first[2]["waypoints"][:-1]] == expected_tilt_waypoints


def test_synchronized_waypoints_use_minimum_travel_order_deterministically() -> None:
    points = [
        {1: -4.0, 2: 8.0},
        {1: 7.0, 2: 5.0},
        {1: 3.0, 2: -9.0},
        {1: -8.0, 2: -2.0},
        {1: 0.0, 2: 0.0},
    ]
    ordered = MotionSpeedLadderRuntime._order_synchronized_waypoints(points)
    assert ordered == MotionSpeedLadderRuntime._order_synchronized_waypoints(points)
    assert ordered[-1] == points[-1]
    assert {tuple(point[axis] for axis in (1, 2)) for point in ordered} == {
        tuple(point[axis] for axis in (1, 2)) for point in points
    }

    start = {1: 0.0, 2: 0.0}
    metric = MotionSpeedLadderRuntime._synchronized_route_distance

    def cost(route: tuple[dict[int, float], ...] | list[dict[int, float]]) -> float:
        full_route = [start, *route]
        return sum(metric(first, second) for first, second in itertools.pairwise(full_route))

    brute_force_minimum = min(cost((*route, points[-1])) for route in itertools.permutations(points[:-1]))
    assert cost(ordered) == pytest.approx(brute_force_minimum)


def test_waypoint_ordering_policy_is_recorded_in_research_plan() -> None:
    plans = MotionSpeedLadderRuntime._build_targets(
        20261004,
        {1: (-60.0, 60.0), 2: (-180.0, 180.0)},
    )
    assert WAYPOINT_ORDERING_POLICY == "minimum_travel_order_v1"
    assert plans[1]["waypoints"][-1] == {1: 0.0, 2: 0.0}
    assert plans[2]["waypoints"][-1] == {1: 0.0, 2: 0.0}
    assert plans["synchronized_waypoints"][-1] == {1: 0.0, 2: 0.0}


def test_axis_rungs_plan_to_cap_and_scale_canary_for_a_measurable_cruise_window() -> None:
    assert MotionSpeedLadderRuntime._planner_velocity_cap_dps(1, 30) == 30
    assert MotionSpeedLadderRuntime._planner_velocity_cap_dps(2, 15) == 15
    assert MotionSpeedLadderRuntime._planner_velocity_cap_dps(2, 30) == 30
    assert MotionSpeedLadderRuntime._planner_velocity_cap_dps(2, 60) == 60
    assert MotionSpeedLadderRuntime._cap_canary_moves(
        1, 30, (-60.0, 60.0)
    ) == [
        ("target", 1, -58.0),
        ("target", 1, 58.0),
        ("target", 1, 0.0),
    ]
    assert MotionSpeedLadderRuntime._cap_canary_moves(
        2, 15, (-180.0, 180.0)
    ) == []
    assert MotionSpeedLadderRuntime._cap_canary_moves(
        2, 30, (-180.0, 180.0)
    ) == [
        ("target", 2, -178.0),
        ("target", 2, 178.0),
        ("target", 2, 0.0),
    ]
    assert MotionSpeedLadderRuntime._cap_canary_moves(
        1, 60, (-60.0, 60.0)
    ) == [
        ("target", 1, -58.0),
        ("target", 1, 58.0),
        ("target", 1, 0.0),
    ]
    assert MotionSpeedLadderRuntime._cap_canary_moves(
        1, 30, (-20.0, 20.0)
    ) == [
        ("target", 1, -18.0),
        ("target", 1, 18.0),
        ("target", 1, 0.0),
    ]
    assert MotionSpeedLadderRuntime._archived_canary_matches_current(
        1,
        30,
        (-60.0, 60.0),
        {
            "profile": CAP_CANARY_PROFILE,
            "targets_degrees": [-58.0, 58.0, 0.0],
        },
    )
    assert not MotionSpeedLadderRuntime._archived_canary_matches_current(
        1,
        30,
        (-60.0, 60.0),
        {"targets_degrees": [55.0, 0.0]},
    )


@pytest.mark.parametrize(
    ("f5_policy", "f5_scale", "expected_policy_label", "expected_scale"),
    [
        ("nominal", None, "nominal_cap", 1.0),
        ("conservative", None, "nominal_equivalent_for_pan", 1.0),
        ("explicit_scale", 0.966667, "explicit_scale_0.966667", 0.966667),
    ],
)
def test_selected_cap_screening_runs_only_requested_path_and_seals_manifest(
    tmp_path: Path,
    f5_policy: str,
    f5_scale: float | None,
    expected_policy_label: str,
    expected_scale: float,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    plant = _FakeMotionPlant(evidence_root)
    plant.capture_motion_encoder = True
    runtime = plant.runtime(archive_root)

    screening = {
        "axis": 1,
        "velocity_cap_dps": 30,
        "start_degrees": -58,
        "end_degrees": 58,
        "repetitions": 2,
        "update_rate_hz": 200,
    }
    if f5_scale is None:
        screening["f5_speed_command_policy"] = f5_policy
    else:
        screening["f5_speed_command_scale"] = f5_scale
    started = runtime.start(screening=screening)
    assert started["mode"] == "cap_screening"
    assert started["planned_groups"] == 1
    assert runtime._thread is not None
    runtime._thread.join(timeout=10.0)
    assert not runtime._thread.is_alive()

    status = runtime.snapshot()
    assert status["state"] == "completed"
    assert status["finished_groups"] == 1
    assert status["selected_update_rate_hz"] == 200
    assert plant.rate == 100  # original controller update rate is restored after the session
    assert plant.active_session is None
    assert plant.can_enabled == {1: False, 2: False}
    assert plant.caps == {1: 15.0, 2: 15.0}
    assert all(plant.axes[str(axis)]["f5_speed_command_scale"] == 0.97 for axis in (1, 2))
    assert [target for _, target, _ in plant.move_calls] == [-58, 58, -58, 58, -58]
    assert plant.move_calls[0][2] == {1: 15.0, 2: 15.0}
    assert all(call[2] == {1: 30.0, 2: 15.0} for call in plant.move_calls[1:])
    if f5_scale is None:
        assert {1: f5_policy} in plant.cap_policies
    else:
        assert {1: f5_scale} in plant.cap_scale_overrides

    session_dir = runtime.find_session_dir(status["session_id"])
    plan = json.loads((session_dir / "plan.json").read_text(encoding="utf-8"))
    assert plan["experiment_mode"] == "cap_screening"
    assert plan["group_execution_order"] == ["screen-axis-1-30dps"]
    group = json.loads(
        (session_dir / "groups" / "screen-axis-1-30dps" / "summary.json").read_text(encoding="utf-8")
    )
    assert group["stage"] == "cap_screening"
    assert plan["screening_plan"]["f5_speed_command_policy"] == f5_policy
    assert plan["screening_plan"]["f5_speed_command_scale"] == f5_scale
    assert plan["f5_speed_command_policy_by_axis"]["1"] == expected_policy_label
    assert plan["f5_speed_command_scale_by_cap_dps_by_axis"]["1"]["30"] == expected_scale
    assert group["f5_speed_command_policy"] == expected_policy_label
    assert group["rate_verdict"]["cap_attainment_passed"] is True
    assert group["metrics"]["axes"]["1"]["encoder_velocity_peak_degrees_per_second"] == 30.0
    manifest = runtime.read_manifest(status["session_id"])
    assert manifest["planned_groups"] == manifest["finished_groups"] == 1
    for item in manifest["files"]:
        path = runtime.artifact_path(status["session_id"], item["path"])
        assert hashlib.sha256(path.read_bytes()).hexdigest() == item["sha256"]


def test_ladder_session_runs_fully_offline_and_seals_manifest(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    plant = _FakeMotionPlant(evidence_root)
    plant.waypoint_duration_seconds = 240.895345
    runtime = plant.runtime(archive_root)
    original_verdict = runtime._rate_verdict

    def mark_500hz_timing_miss(group: dict, rate_hz: int) -> dict:
        verdict = original_verdict(group, rate_hz)
        if group.get("group_id") == "update-rate-500hz":
            verdict["timing_quality_passed"] = False
            verdict["passed"] = False
        return verdict

    runtime._rate_verdict = mark_500hz_timing_miss  # type: ignore[method-assign]

    started = runtime.start(seed=4321)
    assert started["state"] == "preflight"
    runtime._thread.join(timeout=10.0)
    assert runtime._thread is not None and not runtime._thread.is_alive()

    status = runtime.snapshot()
    assert status["state"] == "completed"
    assert status["finished_groups"] == 18
    assert status["selected_update_rate_hz"] == 500
    assert plant.active_session is None
    assert plant.rate == 100
    assert plant.caps == {1: 15.0, 2: 15.0}
    assert all(plant.axes[str(axis)]["f5_speed_command_scale"] == 0.97 for axis in (1, 2))
    assert plant.can_enabled == {1: False, 2: False}
    assert sum(enabled is False for _, enabled in plant.can_enable_changes) == 2 * 18
    assert sum(enabled is True for _, enabled in plant.can_enable_changes) == 2 * 18
    events = (runtime.find_session_dir(status["session_id"]) / "events.jsonl").read_text()
    assert events.count('"event": "holding_torque_released_between_groups"') == 17
    assert events.count('"event": "holding_torque_restored_for_group"') == 18
    assert events.count('"event": "holding_torque_released_after_session"') == 1
    assert events.count('"event": "velocity_cap_not_reached"') == 15

    manifest = runtime.read_manifest(status["session_id"])
    assert manifest["state"] == "completed"
    assert manifest["planned_groups"] == manifest["finished_groups"] == 18
    assert {"plan.json", "events.jsonl", "SHA256SUMS"}.issubset(
        {item["path"] for item in manifest["files"]} | {"SHA256SUMS"}
    )
    for item in manifest["files"]:
        artifact = runtime.artifact_path(status["session_id"], item["path"])
        assert artifact.stat().st_size == item["bytes"]
        assert hashlib.sha256(artifact.read_bytes()).hexdigest() == item["sha256"]
    manifest_file = runtime.artifact_path(status["session_id"], "manifest.json")
    manifest_digest = hashlib.sha256(manifest_file.read_bytes()).hexdigest()
    assert runtime.artifact_path(status["session_id"], "manifest.sha256").read_text().startswith(
        f"{manifest_digest}  manifest.json"
    )
    sums = runtime.artifact_path(status["session_id"], "SHA256SUMS").read_text(encoding="utf-8")
    assert hashlib.sha256(sums.encode("utf-8")).hexdigest() == manifest["sha256sums_sha256"]
    with pytest.raises(ValueError, match="stay within"):
        runtime.artifact_path(status["session_id"], "../outside")
    with pytest.raises(FileNotFoundError, match="not listed"):
        runtime.artifact_path(status["session_id"], "unlisted.txt")

    plan_path = runtime.artifact_path(status["session_id"], "plan.json")
    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    expected_group_order = [
        f"axis-{axis}-{cap}dps"
        for axis in (1, 2)
        for cap in SPEED_CAP_LADDER_DPS
    ] + ["dual-axis-960dps"]
    assert plan["group_execution_order"] == expected_group_order
    assert plan["cap_canary_profile"] == CAP_CANARY_PROFILE
    assert plan["waypoint_ordering_policy"] == WAYPOINT_ORDERING_POLICY
    event_rows = [json.loads(line) for line in events.splitlines()]
    started_group_ids = [
        row["details"]["group_id"]
        for row in event_rows
        if row.get("event") == "group_started"
        and row.get("details", {}).get("group_id") in expected_group_order
    ]
    assert started_group_ids == expected_group_order
    selection_event = next(
        row["details"]
        for row in event_rows
        if row.get("event") == "update_rate_selected"
    )
    assert selection_event["selected_rate_hz"] == 500
    assert selection_event["selection_policy"] == (
        "highest_rate_with_error_free_safe_complete_motion_evidence"
    )
    rate_500 = next(
        result for result in selection_event["results"] if result["requested_rate_hz"] == 500
    )
    assert rate_500["timing_quality_passed"] is False
    assert selection_event["results"][-1]["requested_rate_hz"] == 500
    assert selection_event["results"][-1]["safety_data_passed"] is True
    assert plan["f5_speed_command_policy_by_axis"] == {
        "1": "nominal_cap",
        "2": "nominal_cap_minus_empirical_one_motor_rpm_bias",
    }
    assert plan["f5_speed_command_scale_by_cap_dps_by_axis"]["1"] == {
        str(cap): 1.0 for cap in SPEED_CAP_LADDER_DPS
    }
    assert plan["f5_speed_command_scale_by_cap_dps_by_axis"]["2"] == {
        "15": 0.9,
        "30": 0.95,
        "60": 0.975,
        "120": 0.9875,
        "240": 0.99375,
        "480": 0.996875,
        "960": 0.9984375,
    }
    assert plan["panel_default_f5_speed_command_scale_by_axis"] == {"1": 0.97, "2": 0.97}
    assert len(plan["targets_by_axis"]["1"]) == 10
    assert len(plan["continuous_waypoints_by_axis"]["2"]) == 13
    assert (runtime.find_session_dir(status["session_id"]) / "groups" / "dual-axis-960dps" / "imu.jsonl").is_file()
    first_group = next(
        path for path in runtime.find_session_dir(status["session_id"]).glob("groups/*/summary.json")
    )
    first_summary = json.loads(first_group.read_text(encoding="utf-8"))
    assert first_summary["metrics"]["axes"]["1"]["planned_peak_acceleration_dps2"] == 3.0
    assert first_summary["metrics"]["axes"]["1"]["planned_peak_jerk_dps3"] == 4.0
    tilt_30_summary = json.loads(
        (runtime.find_session_dir(status["session_id"]) / "groups" / "axis-2-30dps" / "summary.json")
        .read_text(encoding="utf-8")
    )
    assert tilt_30_summary["velocity_cap_dps"] == 30
    assert tilt_30_summary["planner_velocity_cap_dps"] == 30
    assert tilt_30_summary["preflight_canary"]["profile"] == CAP_CANARY_PROFILE
    assert tilt_30_summary["preflight_canary"]["targets_degrees"] == [-178.0, 178.0, 0.0]
    assert [move["target_degrees"] for move in tilt_30_summary["moves"][:3]] == [
        -178.0,
        178.0,
        0.0,
    ]
    first_commands = first_group.parent / "commands.jsonl"
    waypoint_start = next(
        json.loads(line)
        for line in first_commands.read_text(encoding="utf-8").splitlines()
        if '"record_type": "move_started"' in line and '"kind": "waypoints"' in line
    )
    assert waypoint_start["planned_duration_seconds"] == pytest.approx(240.895345)
    assert waypoint_start["settle_timeout_seconds"] == pytest.approx(300.895345)
    assert waypoint_start["planner"]["duration_seconds"] == pytest.approx(240.895345)


def test_timing_quality_misses_are_recorded_without_blocking_the_ladder(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(tmp_path / "experiments")
    original_verdict = runtime._rate_verdict

    def timing_miss(group: dict, rate_hz: int) -> dict:
        verdict = original_verdict(group, rate_hz)
        for check in verdict["checks_by_axis"]:
            check["deadline_misses_at_most_1_percent"] = False
            check["command_loss_at_most_5_percent"] = False
        verdict["timing_quality_passed"] = False
        verdict["passed"] = False
        return verdict

    runtime._rate_verdict = timing_miss  # type: ignore[method-assign]
    started = runtime.start(seed=4321)
    runtime._thread.join(timeout=10.0)
    assert runtime._thread is not None and not runtime._thread.is_alive()

    status = runtime.snapshot()
    assert status["state"] == "completed"
    assert status["finished_groups"] == 18
    assert status["planned_groups"] == 18
    assert status["selected_update_rate_hz"] == 500
    events = (runtime.find_session_dir(started["session_id"]) / "events.jsonl").read_text()
    assert events.count('"event": "timing_quality_miss_recorded"') == 18
    assert '"group_id": "axis-1-15dps"' in events


def test_resume_reuses_only_the_checksummed_safe_prefix_and_continues_ladder(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    archive_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(archive_root)
    source_session_id = str(uuid.uuid4())
    qualification_session_id = str(uuid.uuid4())
    seed = 20261003
    _make_resumable_source(
        runtime,
        archive_root,
        session_id=source_session_id,
        qualification_session_id=qualification_session_id,
        seed=seed,
    )
    runtime._load_reusable_qualification = lambda _session_id: {
        "source_session_id": qualification_session_id,
        "source_manifest_sha256": "a" * 64,
        "qualified_rates_hz": [100],
        "selected_rate_hz": 100,
        "summary_sha256_by_rate": {"100": "b" * 64},
    }  # type: ignore[method-assign]

    started = runtime.start(resume_session_id=source_session_id)
    assert started["resumed_from_session_id"] == source_session_id
    assert started["reused_group_ids"] == ["axis-1-15dps"]
    assert started["seed"] == seed
    assert started["qualification_session_id"] == qualification_session_id
    runtime._thread.join(timeout=10.0)
    assert runtime._thread is not None and not runtime._thread.is_alive()

    status = runtime.snapshot()
    assert status["state"] == "completed"
    assert status["finished_groups"] == status["planned_groups"] == 15
    assert status["reused_group_ids"] == ["axis-1-15dps"]
    assert not any(axis == 1 and caps[1] == 15.0 for axis, _target, caps in plant.move_calls)
    events = (runtime.find_session_dir(started["session_id"]) / "events.jsonl").read_text()
    assert '"event": "resume_safe_prefix_reused"' in events
    manifest = runtime.read_manifest(started["session_id"])
    assert manifest["state"] == "completed"
    assert manifest["finished_groups"] == 15


def test_resume_follows_checksums_to_reuse_groups_from_prior_resume_session(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    archive_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(archive_root)
    source_session_id = str(uuid.uuid4())
    qualification_session_id = str(uuid.uuid4())
    seed = 20261003
    _make_resumable_source(
        runtime,
        archive_root,
        session_id=source_session_id,
        qualification_session_id=qualification_session_id,
        seed=seed,
    )

    resumed_session_id = str(uuid.uuid4())
    resumed_dir = archive_root / f"motion-speed-ladder-20261001T000001Z-{resumed_session_id}"
    resumed_dir.mkdir()
    (resumed_dir / "session.json").write_text(json.dumps({
        "schema": "pan-tilt-gimbal.motion-speed-ladder.session.v1",
        "session_id": resumed_session_id,
        "seed": seed,
        "qualification_session_id": qualification_session_id,
        "resumed_from_session_id": source_session_id,
        "video_recording": False,
    }), encoding="utf-8")
    (resumed_dir / "plan.json").write_text(json.dumps({
        "schema": "pan-tilt-gimbal.motion-speed-ladder.plan.v1",
        "session_id": resumed_session_id,
        "seed": seed,
        "resumed_from_session_id": source_session_id,
    }), encoding="utf-8")
    (resumed_dir / "events.jsonl").write_text(json.dumps({
        "event": "holding_torque_restored_for_group",
        "details": {
            "references": {
                "1": {"reference_coordinate_counts": 0},
                "2": {"reference_coordinate_counts": 0},
            },
        },
    }) + "\n", encoding="utf-8")
    runtime._session_id = resumed_session_id
    runtime._session_dir = resumed_dir
    runtime._seed = seed
    runtime._started_utc = datetime.now(timezone.utc).isoformat()
    runtime._groups_planned = 15
    runtime._groups_finished = 0
    runtime._selected_update_rate_hz = 100
    runtime._qualification_session_id = qualification_session_id
    runtime._control_owner_retained = False
    runtime._finalize_archive(resumed_dir, "failed", time.monotonic(), "simulated repeated failure")

    resumed = runtime._load_resumable_prefix(resumed_session_id)

    assert resumed["reused_group_ids"] == ["axis-1-15dps"]
    assert resumed["reused_group_source_session_ids"] == {
        "axis-1-15dps": source_session_id,
    }


def test_resume_does_not_reuse_motion_data_from_a_different_f5_speed_scale(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    archive_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(archive_root)
    source_session_id = str(uuid.uuid4())
    _make_resumable_source(
        runtime,
        archive_root,
        session_id=source_session_id,
        qualification_session_id=str(uuid.uuid4()),
        seed=20261003,
        speed_scale=0.30,
    )

    with pytest.raises(SweepRuntimeError, match="no contiguous checksummed group"):
        runtime._load_resumable_prefix(source_session_id)


def test_cap_screening_archive_cannot_resume_as_full_speed_ladder(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    archive_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(archive_root)
    source_session_id = str(uuid.uuid4())
    _make_resumable_source(
        runtime,
        archive_root,
        session_id=source_session_id,
        qualification_session_id=str(uuid.uuid4()),
        seed=20261003,
        experiment_mode="cap_screening",
    )

    with pytest.raises(SweepRuntimeError, match="cannot be resumed as a full speed ladder"):
        runtime._load_resumable_prefix(source_session_id)


def test_safety_data_gate_still_stops_before_next_rung(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(tmp_path / "experiments")
    original_verdict = runtime._rate_verdict

    def safety_data_failure(group: dict, rate_hz: int) -> dict:
        verdict = original_verdict(group, rate_hz)
        verdict["checks_by_axis"][0]["no_f5_write_errors"] = False
        verdict["safety_data_passed"] = False
        verdict["passed"] = False
        return verdict

    runtime._rate_verdict = safety_data_failure  # type: ignore[method-assign]
    started = runtime.start(seed=4321)
    runtime._thread.join(timeout=10.0)
    assert runtime._thread is not None and not runtime._thread.is_alive()

    status = runtime.snapshot()
    assert status["state"] == "failed"
    assert status["finished_groups"] == 1
    assert "safety/data-integrity gate failed" in (status["error"] or "")
    events = (runtime.find_session_dir(started["session_id"]) / "events.jsonl").read_text()
    assert '"event": "safety_data_gate_failed"' in events


def test_measured_peak_above_live_safety_envelope_stops_before_next_rung(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    plant.overspeed_axis = 2
    plant.overspeed_dps = 33.0
    runtime = plant.runtime(tmp_path / "experiments")

    started = runtime.start(seed=4321)
    runtime._thread.join(timeout=10.0)
    assert runtime._thread is not None and not runtime._thread.is_alive()

    status = runtime.snapshot()
    assert status["state"] == "failed"
    assert status["finished_groups"] == 0
    assert "33.000 > 31.000" in (status["error"] or "")
    assert plant.stop_count >= 1
    assert plant.can_enabled == {1: False, 2: False}
    session_dir = runtime.find_session_dir(started["session_id"])
    assert not (session_dir / "groups" / "axis-1-15dps").exists()
    events = (session_dir / "events.jsonl").read_text()
    assert '"event": "live_speed_cap_exceeded"' in events
    assert '"event": "live_speed_cap_stop"' in events


def test_group_cap_reached_metric_uses_drive_readback_not_planned_velocity(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    group_dir = tmp_path / "group"
    group_dir.mkdir()
    (group_dir / "commands.jsonl").write_text(
        '{"axis":1,"sequence":1,"move_index":1,"monotonic":10.0,"velocity_degrees_per_second":15.0}\n',
        encoding="utf-8",
    )
    (group_dir / "drive-speed-readbacks.jsonl").write_text(
        '{"axis":1,"status":"ok","velocity_degrees_per_second":12.0}\n',
        encoding="utf-8",
    )
    (group_dir / "encoder-readbacks.jsonl").write_text("", encoding="utf-8")
    zero_baseline = {
        key: 0
        for key in (
            "due_tick_count", "successful_f5_write_count", "missed_deadline_count",
            "f5_write_error_count", "busy_tick_count",
        )
    }
    metrics = runtime._group_metrics(
        group_dir,
        100,
        {"velocity_cap_dps": 15},
        {"1": zero_baseline, "2": zero_baseline},
    )["axes"]["1"]

    assert metrics["planned_velocity_cap_reached"] is True
    assert metrics["velocity_cap_reached"] is False


def test_group_metrics_scopes_cap_attainment_to_each_motion_stage(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    group_dir = tmp_path / "group"
    group_dir.mkdir()
    (group_dir / "commands.jsonl").write_text(
        '{"axis":1,"sequence":1,"move_index":1,"monotonic":10.0,"velocity_degrees_per_second":30.0}\n'
        '{"axis":1,"sequence":2,"move_index":2,"monotonic":10.1,"velocity_degrees_per_second":30.0}\n'
        '{"axis":1,"sequence":3,"move_index":3,"monotonic":10.2,"velocity_degrees_per_second":6.7}\n',
        encoding="utf-8",
    )
    (group_dir / "drive-speed-readbacks.jsonl").write_text(
        '{"axis":1,"status":"ok","move_index":1,"velocity_degrees_per_second":30.0}\n'
        '{"axis":1,"status":"ok","move_index":2,"velocity_degrees_per_second":27.0}\n'
        '{"axis":1,"status":"ok","move_index":3,"velocity_degrees_per_second":7.0}\n',
        encoding="utf-8",
    )
    (group_dir / "encoder-readbacks.jsonl").write_text("", encoding="utf-8")
    zero_baseline = {
        key: 0
        for key in (
            "due_tick_count", "successful_f5_write_count", "missed_deadline_count",
            "f5_write_error_count", "busy_tick_count",
        )
    }
    move_results = [
        {"move_index": 1, "move_stage": "preflight_canary"},
        {"move_index": 2, "move_stage": "random_target"},
        {"move_index": 3, "move_stage": "continuous_waypoints"},
    ]

    metrics = runtime._group_metrics(
        group_dir,
        100,
        {"velocity_cap_dps": 30},
        {"1": zero_baseline, "2": zero_baseline},
        move_results=move_results,
    )["axes"]["1"]

    assert metrics["drive_readback_peak_velocity_dps"] == 30.0
    assert metrics["velocity_cap_reached"] is False
    assert metrics["velocity_cap_move_checks"] == [
        {
            "move_index": 1,
            "move_stage": "preflight_canary",
            "planned_peak_velocity_dps": 30.0,
            "planned_velocity_cap_reached": True,
            "drive_readback_peak_velocity_dps": 30.0,
            "attainment_required": True,
            "attainment_passed": True,
        },
        {
            "move_index": 2,
            "move_stage": "random_target",
            "planned_peak_velocity_dps": 30.0,
            "planned_velocity_cap_reached": True,
            "drive_readback_peak_velocity_dps": 27.0,
            "attainment_required": True,
            "attainment_passed": False,
        },
        {
            "move_index": 3,
            "move_stage": "continuous_waypoints",
            "planned_peak_velocity_dps": 6.7,
            "planned_velocity_cap_reached": False,
            "drive_readback_peak_velocity_dps": 7.0,
            "attainment_required": False,
            "attainment_passed": None,
        },
    ]


@pytest.mark.parametrize(
    ("measured_encoder_peak_dps", "attainment_passed"),
    [(31.018347, True), (16.5, False)],
)
def test_encoder_cap_verdict_uses_count_resolution_without_accepting_low_speed(
    tmp_path: Path,
    measured_encoder_peak_dps: float,
    attainment_passed: bool,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    group_dir = tmp_path / "group"
    group_dir.mkdir()
    command_rows = [{
        "axis": 2,
        "sequence": 1,
        "move_index": 1,
        "monotonic": 10.0,
        "velocity_degrees_per_second": 30.0,
        "can_write_duration_ms": 0.3,
    }]
    speed_rows = [{
        "axis": 2,
        "status": "ok",
        "move_index": 1,
        "velocity_degrees_per_second": 30.0,
    }]
    encoder_rows = [
        {
            "axis": 2,
            "status": "ok",
            "sample_kind": "motion_encoder",
            "sequence": sequence,
            "move_index": 1,
            "monotonic": 10.0 + sequence * 0.11,
            "relative_position_degrees": 0.0,
            "tracking_error_degrees": 0.1,
            "encoder_velocity_degrees_per_second": measured_encoder_peak_dps,
            "planned_velocity_degrees_per_second": 30.0,
            "velocity_error_degrees_per_second": measured_encoder_peak_dps - 30.0,
            "sample_interval_seconds": 0.109975,
        }
        for sequence in (1, 2)
    ]
    for name, rows in (
        ("commands.jsonl", command_rows),
        ("drive-speed-readbacks.jsonl", speed_rows),
        ("encoder-readbacks.jsonl", encoder_rows),
    ):
        (group_dir / name).write_text(
            "".join(json.dumps(row) + "\n" for row in rows),
            encoding="utf-8",
        )
    zero_baseline = {
        key: 0
        for key in (
            "due_tick_count", "successful_f5_write_count", "missed_deadline_count",
            "f5_write_error_count", "busy_tick_count",
        )
    }

    metrics = runtime._group_metrics(
        group_dir,
        200,
        {"velocity_cap_dps": 30.0, "encoder_velocity_evidence_required": True},
        {"1": zero_baseline, "2": zero_baseline},
        move_results=[{"move_index": 1, "move_stage": "random_target"}],
    )
    group = {"axis": 2, "velocity_cap_dps": 30.0, "metrics": metrics}
    verdict = runtime._rate_verdict(group, 200)
    axis_metrics = metrics["axes"]["2"]
    move_check = axis_metrics["velocity_cap_move_checks"][0]
    axis_check = verdict["checks_by_axis"][0]

    assert axis_metrics["encoder_velocity_peak_degrees_per_second"] == pytest.approx(
        measured_encoder_peak_dps
    )
    assert move_check["attainment_passed"] is attainment_passed
    assert axis_check["encoder_velocity_within_live_safety_envelope"] is (
        measured_encoder_peak_dps <= 31.0 + move_check["encoder_peak_quantization_margin_dps"]
    )
    if measured_encoder_peak_dps > 31.0:
        assert move_check["encoder_peak_quantization_margin_dps"] == pytest.approx(0.0499, abs=0.0001)


@pytest.mark.parametrize(
    ("stop_confirmed", "owner_retained"),
    [(True, False), (False, True)],
)
def test_persistent_speed_readback_loss_triggers_immediate_emergency_stop(
    tmp_path: Path,
    stop_confirmed: bool,
    owner_retained: bool,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    plant.emergency_stop_confirmed = stop_confirmed
    runtime = plant.runtime(tmp_path / "experiments")
    streaks = {1: 0}
    transient_rows = [
        {"axis": 1, "status": "read_error", "sequence": 1, "error": "timeout"},
        {"axis": 1, "status": "read_error", "sequence": 2, "error": "timeout"},
        {"axis": 1, "status": "ok", "sequence": 3},
        {"axis": 1, "status": "read_error", "sequence": 4, "error": "timeout"},
    ]

    assert runtime._advance_drive_speed_readback_error_streaks(
        transient_rows,
        (1,),
        streaks,
    ) is None
    assert streaks[1] == 1
    burst = [
        {"axis": 1, "status": "read_error", "sequence": sequence, "error": "timeout"}
        for sequence in range(5, MAX_CONSECUTIVE_DRIVE_SPEED_READBACK_ERRORS + 4)
    ]
    with pytest.raises(SweepRuntimeError, match="consecutive times on axis 1"):
        runtime._enforce_drive_speed_readback_health(burst, (1,), streaks)

    assert plant.emergency_stop_count == 1
    assert runtime.snapshot()["control_owner_retained"] is owner_retained


def test_speed_readback_loss_stops_even_when_event_journal_fails(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(tmp_path / "experiments")

    def fail_event_write(event: str, details: dict) -> None:
        raise OSError(f"fixture journal failure for {event}")

    runtime._append_event = fail_event_write  # type: ignore[method-assign]
    streaks = {1: 0}
    samples = [
        {"axis": 1, "status": "read_error", "sequence": sequence, "error": "timeout"}
        for sequence in range(1, MAX_CONSECUTIVE_DRIVE_SPEED_READBACK_ERRORS + 1)
    ]

    with pytest.raises(SweepRuntimeError, match="immediate emergency stop confirmed=True"):
        runtime._enforce_drive_speed_readback_health(samples, (1,), streaks)

    assert plant.emergency_stop_count == 1
    assert runtime.snapshot()["control_owner_retained"] is False


def test_confirmed_session_cleanup_clears_readback_stop_retention(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    plant.emergency_stop_confirmed = False
    plant.speed_readback_failure_axis = 1
    runtime = plant.runtime(tmp_path / "experiments")

    runtime.start(seed=4321)
    runtime._thread.join(timeout=10.0)
    assert runtime._thread is not None and not runtime._thread.is_alive()

    status = runtime.snapshot()
    assert status["state"] == "failed"
    assert "drive speed readback failed" in (status["error"] or "")
    assert status["control_owner_retained"] is False
    assert plant.active_session is None
    assert plant.can_enabled == {1: False, 2: False}
    assert plant.emergency_stop_count == 1

    plant.speed_readback_failure_axis = None
    restarted = runtime.start(seed=4321)
    runtime._thread.join(timeout=10.0)
    assert runtime._thread is not None and not runtime._thread.is_alive()
    assert runtime.snapshot()["state"] == "completed"
    assert restarted["state"] == "preflight"


def test_rate_verdict_separates_timing_quality_from_safety_data() -> None:
    axis_metrics = {
        "measured_update_rate_hz": 80.0,
        "update_interval_ms": {"p95": 18.0},
        "command_loss_ratio": 0.02,
        "deadline_miss_ratio": 0.03,
        "f5_command_count": 3,
        "drive_speed_readback_count": 3,
        "f5_write_error_count": 0,
        "encoder_settling_readback_count": 3,
        "encoder_endpoint_error_degrees": 0.1,
        "encoder_endpoint_move_count": 2,
        "encoder_endpoint_coverage_complete": True,
    }
    group = {"axis": 1, "metrics": {"axes": {"1": axis_metrics, "2": axis_metrics}}}

    timing_miss = MotionSpeedLadderRuntime._rate_verdict(group, 100)
    assert timing_miss["passed"] is False
    assert timing_miss["timing_quality_passed"] is False
    assert timing_miss["safety_data_passed"] is True

    axis_metrics["command_loss_ratio"] = 0.06
    data_quality_miss = MotionSpeedLadderRuntime._rate_verdict(group, 100)
    assert data_quality_miss["passed"] is False
    assert data_quality_miss["timing_quality_passed"] is False
    assert data_quality_miss["safety_data_passed"] is True

    axis_metrics["f5_write_error_count"] = 1
    data_failure = MotionSpeedLadderRuntime._rate_verdict(group, 100)
    assert data_failure["passed"] is False
    assert data_failure["safety_data_passed"] is False

    cap_miss_axis_metrics = {
        **axis_metrics,
        "measured_update_rate_hz": 100.0,
        "update_interval_ms": {"p95": 10.0},
        "command_loss_ratio": 0.0,
        "deadline_miss_ratio": 0.0,
        "f5_command_count": 3,
        "drive_speed_readback_count": 3,
        "drive_readback_peak_velocity_dps": 12.0,
        "f5_write_error_count": 0,
        "encoder_endpoint_coverage_complete": True,
    }
    cap_miss = MotionSpeedLadderRuntime._rate_verdict({
        "axis": 1,
        "velocity_cap_dps": 15.0,
        "metrics": {"axes": {"1": cap_miss_axis_metrics}},
    }, 100)
    assert cap_miss["timing_quality_passed"] is True
    assert cap_miss["safety_data_passed"] is True
    assert cap_miss["cap_attainment_passed"] is False
    assert cap_miss["passed"] is False
    assert cap_miss["checks_by_axis"][0]["drive_peak_within_1_dps_of_velocity_cap"] is False

    cap_30_under_target = MotionSpeedLadderRuntime._rate_verdict({
        "axis": 2,
        "velocity_cap_dps": 30.0,
        "metrics": {"axes": {"2": {
            **cap_miss_axis_metrics,
            "drive_readback_peak_velocity_dps": 16.5,
        }}},
    }, 100)
    assert cap_30_under_target["cap_attainment_passed"] is False
    assert cap_30_under_target["passed"] is False

    cap_30_near_target = MotionSpeedLadderRuntime._rate_verdict({
        "axis": 2,
        "velocity_cap_dps": 30.0,
        "metrics": {"axes": {"2": {
            **cap_miss_axis_metrics,
            "drive_readback_peak_velocity_dps": 30.0,
        }}},
    }, 100)
    assert cap_30_near_target["cap_attainment_passed"] is True
    assert cap_30_near_target["passed"] is True

    # A full-range canary must not hide a miss in a primary random-target move.
    canary_pass_random_target_miss = MotionSpeedLadderRuntime._rate_verdict({
        "axis": 1,
        "velocity_cap_dps": 30.0,
        "metrics": {"axes": {"1": {
            **cap_miss_axis_metrics,
            "drive_readback_peak_velocity_dps": 30.0,
            "velocity_cap_move_checks": [
                {
                    "move_index": 1,
                    "move_stage": "preflight_canary",
                    "planned_peak_velocity_dps": 30.0,
                    "attainment_required": True,
                    "drive_readback_peak_velocity_dps": 30.0,
                    "attainment_passed": True,
                },
                {
                    "move_index": 17,
                    "move_stage": "random_target",
                    "planned_peak_velocity_dps": 30.0,
                    "attainment_required": True,
                    "drive_readback_peak_velocity_dps": 27.0,
                    "attainment_passed": False,
                },
                {
                    "move_index": 24,
                    "move_stage": "continuous_waypoints",
                    "planned_peak_velocity_dps": 6.7,
                    "attainment_required": False,
                    "drive_readback_peak_velocity_dps": 7.0,
                    "attainment_passed": None,
                },
            ],
        }}},
    }, 100)
    assert canary_pass_random_target_miss["cap_attainment_passed"] is False
    assert canary_pass_random_target_miss["passed"] is False
    assert canary_pass_random_target_miss["checks_by_axis"][0]["cap_attainment_trials"][1][
        "drive_readback_peak_velocity_dps"
    ] == 27.0

    for measured_peak in (29.0, 30.0, 31.0):
        cap_30_boundary = MotionSpeedLadderRuntime._rate_verdict({
            "axis": 2,
            "velocity_cap_dps": 30.0,
            "metrics": {"axes": {"2": {
                **cap_miss_axis_metrics,
                "drive_readback_peak_velocity_dps": measured_peak,
            }}},
        }, 100)
        assert cap_30_boundary["cap_attainment_passed"] is True
        assert cap_30_boundary["safety_data_passed"] is True

    # Tilt readback advances in 1.5 dps steps at the installed 4:1 ratio.
    # Therefore 30.0 is attainable inside 29–31; the adjacent values are not.
    tilt_28_5 = MotionSpeedLadderRuntime._rate_verdict({
        "axis": 2,
        "velocity_cap_dps": 30.0,
        "metrics": {"axes": {"2": {
            **cap_miss_axis_metrics,
            "drive_readback_peak_velocity_dps": 28.5,
        }}},
    }, 100)
    assert tilt_28_5["cap_attainment_passed"] is False
    assert tilt_28_5["safety_data_passed"] is True

    tilt_31_5 = MotionSpeedLadderRuntime._rate_verdict({
        "axis": 2,
        "velocity_cap_dps": 30.0,
        "metrics": {"axes": {"2": {
            **cap_miss_axis_metrics,
            "drive_readback_peak_velocity_dps": 31.5,
        }}},
    }, 100)
    assert tilt_31_5["cap_attainment_passed"] is False
    assert tilt_31_5["operational_safety_passed"] is False

    cap_30_over_readback = MotionSpeedLadderRuntime._rate_verdict({
        "axis": 2,
        "velocity_cap_dps": 30.0,
        "metrics": {"axes": {"2": {
            **cap_miss_axis_metrics,
            "drive_readback_peak_velocity_dps": 31.01,
        }}},
    }, 100)
    assert cap_30_over_readback["cap_attainment_passed"] is False
    assert cap_30_over_readback["operational_safety_passed"] is False

    over_cap_group = {
        "axis": 2,
        "velocity_cap_dps": 15.0,
        "metrics": {
            "axes": {
                "2": {
                    **axis_metrics,
                    "drive_readback_peak_velocity_dps": 16.5,
                    "f5_write_error_count": 0,
                },
            },
        },
    }
    over_cap = MotionSpeedLadderRuntime._rate_verdict(over_cap_group, 200)
    assert over_cap["passed"] is False
    assert over_cap["safety_data_passed"] is True
    assert over_cap["operational_safety_passed"] is False
    assert over_cap["cap_attainment_passed"] is False
    assert over_cap["checks_by_axis"][0]["drive_readback_within_cap_plus_1_dps"] is False


def test_cap_overshoot_above_current_rung_envelope_stops_before_next_rung(
    tmp_path: Path,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    axis_metrics = {
        "measured_update_rate_hz": 100.0,
        "update_interval_ms": {"p95": 10.0},
        "command_loss_ratio": 0.0,
        "deadline_miss_ratio": 0.0,
        "f5_command_count": 3,
        "drive_speed_readback_count": 3,
        "drive_readback_peak_velocity_dps": 24.0,
        "f5_write_error_count": 0,
        "encoder_endpoint_coverage_complete": True,
        "encoder_endpoint_move_count": 1,
        "encoder_endpoint_error_degrees": 0.1,
    }
    group = {
        "group_id": "axis-2-15dps",
        "axis": 2,
        "velocity_cap_dps": 15.0,
        "live_safety_cap_dps": 16.0,
        "metrics": {"axes": {"2": axis_metrics}},
    }
    group["rate_verdict"] = MotionSpeedLadderRuntime._rate_verdict(group, 100)
    emitted: list[tuple[str, dict]] = []
    runtime._append_event = lambda name, details: emitted.append((name, details))  # type: ignore[method-assign]

    with pytest.raises(SweepRuntimeError, match="safety/data-integrity gate failed"):
        runtime._record_group_gate_outcome(
            group,
            phase="speed_cap_ladder",
            has_following_group=True,
        )

    assert group["rate_verdict"]["cap_attainment_passed"] is False
    assert group["rate_verdict"]["passed"] is False
    assert group["rate_verdict"]["operational_safety_passed"] is False
    assert any(
        name == "safety_data_gate_failed"
        and any(
            "drive_readback_within_live_safety_envelope" in failed_check
            for failed_check in details["failed_checks"]
        )
        for name, details in emitted
    )


def test_motor_torque_release_requires_a_near_zero_speed_readback() -> None:
    assert MotionSpeedLadderRuntime._can_disable_confirmed({
        "status": "ok",
        "enabled": False,
        "stop_readback_rpm": 0,
    })
    assert MotionSpeedLadderRuntime._can_disable_confirmed({
        "status": "ok",
        "enabled": False,
        "stop_readback_rpm": -1,
    })
    assert not MotionSpeedLadderRuntime._can_disable_confirmed({
        "status": "ok",
        "enabled": False,
        "stop_readback_rpm": None,
    })
    assert not MotionSpeedLadderRuntime._can_disable_confirmed({
        "status": "ok",
        "enabled": False,
        "stop_readback_rpm": 2,
    })


def test_stop_wait_accepts_fresh_zero_speed_feedback_with_static_position_residual(
    tmp_path: Path,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    sequence = 10
    snapshot_count = 0
    stationary_samples = 0

    def snapshot() -> dict:
        nonlocal sequence, snapshot_count, stationary_samples
        snapshot_count += 1
        # Polls repeat the previous encoder sample; only each third snapshot
        # represents a genuinely new, stationary feedback sample.
        if snapshot_count >= 4 and (snapshot_count - 4) % 2 == 0:
            sequence += 1
            stationary_samples += 1
        return {
            "axes": {
                "1": {
                    "state": "settling",
                    "reference_captured": True,
                    "encoder_feedback_sequence": sequence,
                    "stationary_feedback_samples": stationary_samples,
                    "feedback_age_seconds": 0.01,
                    "tracking_error_degrees": 0.3,
                    "tracking_speed_degrees_per_second": 0.0,
                    "trajectory_remaining_seconds": 0.0,
                    "planned_velocity_degrees_per_second": 0.0,
                    "planned_acceleration_degrees_per_second_squared": 0.0,
                    "planned_jerk_degrees_per_second_cubed": 0.0,
                },
            },
        }

    runtime.motion_snapshot = snapshot  # type: ignore[method-assign]
    runtime.stop_motion = lambda _session_id: {"status": "ok"}  # type: ignore[method-assign]
    started = time.monotonic()

    assert runtime._stop_and_wait("test-session") is True
    assert time.monotonic() - started < 1.0


def test_stop_wait_does_not_count_repeated_snapshots_as_encoder_feedback(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    monkeypatch.setattr(
        "gimbalctl.motion_speed_ladder_runtime.MOTION_SETTLE_TIMEOUT_SECONDS",
        0.06,
    )
    sequence = 5

    def snapshot() -> dict:
        nonlocal sequence
        sequence += 1
        return {
            "axes": {
                "1": {
                    "state": "settling",
                    "reference_captured": True,
                    "encoder_feedback_sequence": sequence,
                    "stationary_feedback_samples": 0,
                    "feedback_age_seconds": 0.01,
                    "tracking_speed_degrees_per_second": 0.0,
                    "trajectory_remaining_seconds": 0.0,
                    "planned_velocity_degrees_per_second": 0.0,
                    "planned_acceleration_degrees_per_second_squared": 0.0,
                    "planned_jerk_degrees_per_second_cubed": 0.0,
                },
            },
        }

    runtime.motion_snapshot = snapshot  # type: ignore[method-assign]
    runtime.stop_motion = lambda _session_id: {"status": "ok"}  # type: ignore[method-assign]

    assert runtime._stop_and_wait("test-session") is False


def test_move_fails_fast_when_encoder_is_stationary_outside_operational_tolerance(
    tmp_path: Path,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    sequence = 0

    def snapshot() -> dict:
        nonlocal sequence
        sequence += 1
        return {
            "axes": {
                "1": {
                    "state": "settling",
                    "reference_captured": True,
                    "encoder_feedback_sequence": sequence,
                    "stationary_feedback_samples": sequence,
                    "feedback_age_seconds": 0.01,
                    "tracking_error_degrees": 0.36,
                    "tracking_speed_degrees_per_second": 0.0,
                    "trajectory_remaining_seconds": 0.0,
                },
            },
        }

    runtime.motion_snapshot = snapshot  # type: ignore[method-assign]
    runtime._collect_traces = lambda *_args, **_kwargs: []  # type: ignore[method-assign]
    runtime._check_runtime_interlocks = lambda: None  # type: ignore[method-assign]

    started = time.monotonic()
    with pytest.raises(SweepRuntimeError, match="encoder stopped outside the 0.35-degree"):
        runtime._wait_for_settled(
            (1,),
            command_sink=None,  # type: ignore[arg-type]
            speed_sink=None,  # type: ignore[arg-type]
            encoder_sink=None,  # type: ignore[arg-type]
            wall_origin=datetime.now(timezone.utc),
            monotonic_origin=started,
            timeout_seconds=10.0,
        )
    assert time.monotonic() - started < 2.0


def test_moderate_endpoint_error_does_not_trigger_gross_divergence_stop(
    tmp_path: Path,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    sequence = 0

    def snapshot() -> dict:
        nonlocal sequence
        sequence += 1
        return {
            "axes": {
                "1": {
                    "state": "settling",
                    "reference_captured": True,
                    "encoder_feedback_sequence": sequence,
                    "stationary_feedback_samples": 0,
                    "feedback_age_seconds": 0.01,
                    "tracking_error_degrees": 3.0,
                    "tracking_speed_degrees_per_second": 0.0,
                    "trajectory_remaining_seconds": 0.0,
                    "planned_velocity_degrees_per_second": 0.0,
                    "planned_acceleration_degrees_per_second_squared": 0.0,
                    "planned_jerk_degrees_per_second_cubed": 0.0,
                },
            },
        }

    runtime.motion_snapshot = snapshot  # type: ignore[method-assign]
    runtime._collect_traces = lambda *_args, **_kwargs: []  # type: ignore[method-assign]
    runtime._check_runtime_interlocks = lambda: None  # type: ignore[method-assign]

    with pytest.raises(SweepRuntimeError, match="did not reach encoder-settled state") as exc_info:
        runtime._wait_for_settled(
            (1,),
            command_sink=None,  # type: ignore[arg-type]
            speed_sink=None,  # type: ignore[arg-type]
            encoder_sink=None,  # type: ignore[arg-type]
            wall_origin=datetime.now(timezone.utc),
            monotonic_origin=time.monotonic(),
            timeout_seconds=0.05,
        )
    assert "encoder stopped outside" not in str(exc_info.value)


def test_large_endpoint_error_that_is_still_converging_is_allowed(
    tmp_path: Path,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(tmp_path / "experiments")
    samples = iter((
        (1, "settling", -12.705688, 15.0),
        (2, "settling", -11.205688, 15.0),
        (3, "settling", -9.705688, 15.0),
        (4, "settled", -0.05, 0.0),
    ))
    final_sample = (4, "settled", -0.05, 0.0)

    def snapshot() -> dict:
        sequence, state, error, speed = next(samples, final_sample)
        return {
            "axes": {
                "1": {
                    "state": state,
                    "encoder_feedback_sequence": sequence,
                    "feedback_age_seconds": 0.01,
                    "tracking_error_degrees": error,
                    "tracking_speed_degrees_per_second": speed,
                    "target_degrees": 0.0,
                },
            },
        }

    runtime.motion_snapshot = snapshot  # type: ignore[method-assign]
    runtime._collect_traces = lambda *_args, **_kwargs: []  # type: ignore[method-assign]
    runtime._check_runtime_interlocks = lambda: None  # type: ignore[method-assign]

    started = time.monotonic()
    runtime._wait_for_settled(
        (1,),
        command_sink=None,  # type: ignore[arg-type]
        speed_sink=None,  # type: ignore[arg-type]
        encoder_sink=None,  # type: ignore[arg-type]
        wall_origin=datetime.now(timezone.utc),
        monotonic_origin=started,
        timeout_seconds=1.0,
    )

    assert time.monotonic() - started < 1.0
    assert plant.emergency_stop_count == 0


@pytest.mark.parametrize(
    ("errors", "expected_trigger"),
    [
        ([-20.760498] * 40, "tracking_error_stalled"),
        ([-20.760498, -20.760498, -22.0], "tracking_error_increased"),
    ],
)
def test_gross_fresh_endpoint_error_without_progress_triggers_emergency_stop(
    tmp_path: Path,
    errors: list[float],
    expected_trigger: str,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(tmp_path / "experiments")
    events: list[tuple[str, dict]] = []
    sequence = 320
    error_samples = iter(errors)
    last_error = errors[-1]

    def snapshot() -> dict:
        nonlocal sequence
        sequence += 1
        error = next(error_samples, last_error)
        return {
            "axes": {
                "1": {
                    "state": "settling",
                    "encoder_feedback_sequence": sequence,
                    "feedback_age_seconds": 0.01,
                    "tracking_error_degrees": error,
                    "tracking_speed_degrees_per_second": 0.0,
                    "target_degrees": 0.0,
                },
            },
        }

    runtime.motion_snapshot = snapshot  # type: ignore[method-assign]
    runtime._collect_traces = lambda *_args, **_kwargs: []  # type: ignore[method-assign]
    runtime._check_runtime_interlocks = lambda: None  # type: ignore[method-assign]
    runtime._append_event = lambda name, details: events.append((name, details))  # type: ignore[method-assign]

    started = time.monotonic()
    with pytest.raises(SweepRuntimeError, match="fresh encoder endpoint error") as exc_info:
        runtime._wait_for_settled(
            (1,),
            command_sink=None,  # type: ignore[arg-type]
            speed_sink=None,  # type: ignore[arg-type]
            encoder_sink=None,  # type: ignore[arg-type]
            wall_origin=datetime.now(timezone.utc),
            monotonic_origin=started,
            timeout_seconds=2.0,
        )

    assert time.monotonic() - started < 1.5
    assert f"{ENDPOINT_TRACKING_HARD_FAULT_THRESHOLD_DEGREES:g} degrees" in str(exc_info.value)
    assert "emergency stop confirmed=True" in str(exc_info.value)
    assert plant.emergency_stop_count == 1
    assert events[0][0] == "endpoint_feedback_safety_stop"
    assert events[0][1]["axes"][1]["tracking_error_degrees"] == pytest.approx(last_error)
    assert events[0][1]["axes"][1]["fault_trigger"] == expected_trigger
    assert events[0][1]["stop_confirmed"] is True


def test_stale_encoder_feedback_after_endpoint_triggers_emergency_stop(
    tmp_path: Path,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(tmp_path / "experiments")
    events: list[tuple[str, dict]] = []

    runtime.motion_snapshot = lambda: {  # type: ignore[method-assign]
        "axes": {
            "1": {
                "state": "settling",
                "encoder_feedback_sequence": 321,
                "feedback_age_seconds": 8.0,
                "tracking_error_degrees": 0.2,
                "tracking_speed_degrees_per_second": 0.0,
                "target_degrees": 0.0,
            },
        },
    }
    runtime._collect_traces = lambda *_args, **_kwargs: []  # type: ignore[method-assign]
    runtime._check_runtime_interlocks = lambda: None  # type: ignore[method-assign]
    runtime._append_event = lambda name, details: events.append((name, details))  # type: ignore[method-assign]

    started = time.monotonic()
    with pytest.raises(SweepRuntimeError, match="remained stale") as exc_info:
        runtime._wait_for_settled(
            (1,),
            command_sink=None,  # type: ignore[arg-type]
            speed_sink=None,  # type: ignore[arg-type]
            encoder_sink=None,  # type: ignore[arg-type]
            wall_origin=datetime.now(timezone.utc),
            monotonic_origin=started,
            timeout_seconds=10.0,
        )

    assert time.monotonic() - started < 2.0
    assert "emergency stop confirmed=True" in str(exc_info.value)
    assert plant.emergency_stop_count == 1
    assert events[0][0] == "endpoint_feedback_safety_stop"
    assert events[0][1]["axes"][1]["reason"] == "stale_encoder_feedback"


def test_can_disable_retries_only_while_drive_reports_motion(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    results = iter((
        {
            "status": "blocked",
            "enabled": True,
            "stop_readback_rpm": 24,
            "reason": "motor_is_still_moving",
        },
        {"status": "ok", "enabled": False, "stop_readback_rpm": 0},
    ))
    calls: list[tuple[str, int, bool]] = []

    def disable(session_id: str, node_id: int, enabled: bool) -> dict:
        calls.append((session_id, node_id, enabled))
        return next(results)

    runtime.set_can_enabled = disable
    released = runtime._set_can_disabled_with_retry("test-session", 2)

    assert len(calls) == 2
    assert released["status"] == "ok"
    assert released["enabled"] is False
    assert released["disable_attempts"] == 2

    error_calls: list[int] = []

    def fail_transport(_session_id: str, node_id: int, _enabled: bool) -> dict:
        error_calls.append(node_id)
        return {"status": "error", "reason": "can_timeout"}

    runtime.set_can_enabled = fail_transport
    failed = runtime._set_can_disabled_with_retry("test-session", 2)

    assert error_calls == [2]
    assert failed["disable_attempts"] == 1
    assert failed["reason"] == "can_timeout"


def test_live_speed_guard_uses_requested_cap_without_planner_headroom(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    plant.axes["2"]["max_velocity_degrees_per_second"] = 30.0
    runtime = plant.runtime(tmp_path / "experiments")
    runtime._stop_and_wait = lambda _session_id: True  # type: ignore[method-assign]

    runtime._enforce_measured_speed_caps(
        [{"axis": 2, "velocity_degrees_per_second": 29.0}],
        (2,),
        safety_velocity_caps_by_axis={2: 30.0},
    )
    runtime._enforce_measured_speed_caps(
        [{"axis": 2, "velocity_degrees_per_second": 31.0}],
        (2,),
        safety_velocity_caps_by_axis={2: 30.0},
    )
    with pytest.raises(SweepRuntimeError, match="31.100 > 31.000"):
        runtime._enforce_measured_speed_caps(
            [{"axis": 2, "velocity_degrees_per_second": 31.1}],
            (2,),
            safety_velocity_caps_by_axis={2: 30.0},
        )


def test_live_speed_guard_applies_ladder_readback_margin_only_once(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(tmp_path / "experiments")
    runtime._stop_and_wait = lambda _session_id: True  # type: ignore[method-assign]

    # A cap-30 group records its inclusive live boundary as 31.0. The guard
    # itself adds the one-degree readback margin, so its base cap must be 30.
    base_cap = runtime._readback_guard_base_cap_dps({
        "velocity_cap_dps": 30.0,
        "live_safety_cap_dps": 31.0,
    })
    assert base_cap == 30.0
    runtime._enforce_measured_speed_caps(
        [{"axis": 2, "velocity_degrees_per_second": 31.0}],
        (2,),
        safety_velocity_caps_by_axis={2: base_cap},
    )
    with pytest.raises(SweepRuntimeError, match="31.500 > 31.000"):
        runtime._enforce_measured_speed_caps(
            [{"axis": 2, "velocity_degrees_per_second": 31.5}],
            (2,),
            safety_velocity_caps_by_axis={2: base_cap},
        )

    # A 15-degree rung has a 16 dps inclusive readback boundary. Tilt's
    # 16.5 dps (11 RPM at 4:1) reading must stop the run immediately.
    low_cap_base = runtime._readback_guard_base_cap_dps({
        "velocity_cap_dps": 15.0,
        "live_safety_cap_dps": 16.0,
    })
    assert low_cap_base == 15.0
    runtime._enforce_measured_speed_caps(
        [{"axis": 2, "velocity_degrees_per_second": 16.0}],
        (2,),
        safety_velocity_caps_by_axis={2: low_cap_base},
    )
    with pytest.raises(SweepRuntimeError, match="16.500 > 16.000"):
        runtime._enforce_measured_speed_caps(
            [{"axis": 2, "velocity_degrees_per_second": 16.5}],
            (2,),
            safety_velocity_caps_by_axis={2: low_cap_base},
        )


def test_group_metrics_separate_speed_read_errors_from_valid_samples(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(tmp_path / "experiments")
    group_dir = tmp_path / "group"
    group_dir.mkdir()
    (group_dir / "commands.jsonl").write_text("", encoding="utf-8")
    (group_dir / "encoder-readbacks.jsonl").write_text("", encoding="utf-8")
    (group_dir / "drive-speed-readbacks.jsonl").write_text(
        '{"axis":1,"status":"read_error","request_round_trip_seconds":0.25,"velocity_degrees_per_second":null}\n'
        '{"axis":1,"status":"ok","request_round_trip_seconds":0.04,"velocity_degrees_per_second":2.0}\n',
        encoding="utf-8",
    )
    zero_baseline = {
        key: 0
        for key in (
            "due_tick_count",
            "successful_f5_write_count",
            "missed_deadline_count",
            "f5_write_error_count",
            "busy_tick_count",
        )
    }

    metrics = runtime._group_metrics(
        group_dir,
        100,
        {"velocity_cap_dps": 15},
        {"1": zero_baseline, "2": zero_baseline},
    )

    assert metrics["drive_speed_readback_count"] == 1
    assert metrics["drive_speed_readback_error_count"] == 1
    assert metrics["axes"]["1"]["drive_readback_peak_velocity_dps"] == 2.0
    assert metrics["axes"]["1"]["drive_speed_readback_error_ratio"] == 0.5
    assert metrics["axes"]["1"]["drive_speed_readback_round_trip_ms"]["mean"] == 40.0
    assert metrics["axes"]["1"]["drive_speed_readback_error_round_trip_ms"]["mean"] == 250.0


def test_group_metrics_separate_endpoint_error_from_peak_tracking_error(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    group_dir = tmp_path / "group"
    group_dir.mkdir()
    (group_dir / "commands.jsonl").write_text(
        '{"axis":1,"sequence":1,"move_index":1,"monotonic":10.0}\n'
        '{"axis":1,"sequence":2,"move_index":2,"monotonic":20.0}\n',
        encoding="utf-8",
    )
    (group_dir / "drive-speed-readbacks.jsonl").write_text(
        '{"axis":1,"status":"ok","velocity_degrees_per_second":15.0}\n',
        encoding="utf-8",
    )
    (group_dir / "encoder-readbacks.jsonl").write_text(
        '{"axis":1,"move_index":1,"monotonic":10.1,"tracking_error_degrees":12.0}\n'
        '{"axis":1,"move_index":1,"monotonic":11.0,"tracking_error_degrees":0.08}\n'
        '{"axis":1,"move_index":2,"monotonic":20.1,"tracking_error_degrees":8.0}\n'
        '{"axis":1,"move_index":2,"monotonic":21.0,"tracking_error_degrees":-0.12}\n',
        encoding="utf-8",
    )
    zero_baseline = {
        key: 0
        for key in (
            "due_tick_count",
            "successful_f5_write_count",
            "missed_deadline_count",
            "f5_write_error_count",
            "busy_tick_count",
        )
    }

    metrics = runtime._group_metrics(
        group_dir,
        100,
        {"velocity_cap_dps": 15},
        {"1": zero_baseline, "2": zero_baseline},
    )
    axis_metrics = metrics["axes"]["1"]

    assert axis_metrics["encoder_endpoint_error_degrees"] == pytest.approx(0.12)
    assert axis_metrics["encoder_peak_tracking_error_degrees"] == pytest.approx(12.0)
    assert axis_metrics["encoder_endpoint_move_count"] == 2
    assert axis_metrics["encoder_expected_move_count"] == 2
    assert axis_metrics["encoder_endpoint_coverage_complete"] is True


def test_rate_verdict_requires_encoder_endpoint_for_every_commanded_move() -> None:
    axis_metrics = {
        "measured_update_rate_hz": 100.0,
        "update_interval_ms": {"p95": 10.0},
        "command_loss_ratio": 0.0,
        "deadline_miss_ratio": 0.0,
        "f5_command_count": 2,
        "drive_speed_readback_count": 1,
        "drive_readback_peak_velocity_dps": 15.0,
        "f5_write_error_count": 0,
        "encoder_endpoint_error_degrees": 0.05,
        "encoder_endpoint_move_count": 1,
        "encoder_endpoint_coverage_complete": False,
    }
    group = {
        "axis": 1,
        "velocity_cap_dps": 15,
        "metrics": {"axes": {"1": axis_metrics, "2": axis_metrics}},
    }

    verdict = MotionSpeedLadderRuntime._rate_verdict(group, 100)

    assert verdict["safety_data_passed"] is False
    assert verdict["checks_by_axis"][0]["encoder_endpoint_data_complete"] is False


def test_position_accuracy_miss_is_recorded_without_blocking_next_safe_group(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    events: list[tuple[str, dict]] = []
    runtime._append_event = lambda event, details: events.append((event, details))  # type: ignore[method-assign]
    axis_metrics = {
        "measured_update_rate_hz": 100.0,
        "update_interval_ms": {"p95": 10.0},
        "command_loss_ratio": 0.0,
        "deadline_miss_ratio": 0.0,
        "f5_command_count": 4,
        "drive_speed_readback_count": 4,
        "drive_readback_peak_velocity_dps": 29.0,
        "f5_write_error_count": 0,
        "encoder_endpoint_error_degrees": 0.216,
        "encoder_endpoint_move_count": 2,
        "encoder_endpoint_coverage_complete": True,
    }
    group = {
        "group_id": "axis-1-30dps",
        "axis": 1,
        "velocity_cap_dps": 30.0,
        "metrics": {"axes": {"1": axis_metrics}},
    }
    group["rate_verdict"] = MotionSpeedLadderRuntime._rate_verdict(group, 100)

    runtime._record_group_gate_outcome(
        group,
        phase="speed_cap_ladder",
        has_following_group=True,
    )

    assert group["rate_verdict"]["safety_data_passed"] is True
    assert group["rate_verdict"]["cap_attainment_passed"] is True
    assert group["rate_verdict"]["position_accuracy_passed"] is False
    accuracy_event = next(details for event, details in events if event == "position_accuracy_miss_recorded")
    assert accuracy_event["continued_to_next_group"] is True
    assert accuracy_event["misses"][0]["maximum_endpoint_error_degrees"] == pytest.approx(0.216)


def test_motion_fault_uses_verified_emergency_stop_before_releasing_owner(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    plant = _FakeMotionPlant(evidence_root)
    plant.fault_axis_on_move = 2
    runtime = plant.runtime(archive_root)

    started = runtime.start(seed=4321)
    runtime._thread.join(timeout=10.0)
    assert runtime._thread is not None and not runtime._thread.is_alive()

    status = runtime.snapshot()
    assert status["state"] == "failed"
    assert "motion fault" in status["error"]
    assert "CanTimeout: no speed response" in status["error"]
    assert plant.emergency_stop_count == 1
    assert plant.active_session is None
    assert status["control_owner_retained"] is False
    assert all(axis["reference_captured"] is False for axis in plant.axes.values())
    events = (runtime.find_session_dir(started["session_id"]) / "events.jsonl").read_text()
    assert '"event": "emergency_stop_after_motion_fault"' in events


def test_ladder_reuses_highest_error_free_rate_even_when_timing_quality_misses(
    tmp_path: Path,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    archive_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(archive_root)

    source_session_id = str(uuid.uuid4())
    source_dir = archive_root / f"motion-speed-ladder-20260930T000000Z-{source_session_id}"
    source_dir.mkdir()
    all_passed_checks = [
        {
            "axis": axis,
            "rate_at_least_90_percent": True,
            "p95_interval_within_1_5_periods": True,
            "command_loss_at_most_5_percent": True,
            "deadline_misses_at_most_1_percent": True,
            "drive_speed_readback_error_free": True,
            "no_f5_write_errors": True,
            "encoder_settled": True,
        }
        for axis in (1, 2)
    ]
    for rate, passed in ((100, True), (200, False)):
        rate_metrics = {
            "measured_update_rate_hz": float(rate) if rate == 100 else rate * 0.91,
            "update_interval_ms": {"p95": 11.0 if rate == 100 else 9.4},
            "command_loss_ratio": 0.01 if rate == 100 else 0.08,
            "deadline_miss_ratio": 0.0 if rate == 100 else 0.08,
            "f5_command_count": 3,
            "drive_speed_readback_count": 3,
            "f5_write_error_count": 0,
            "encoder_settling_readback_count": 4,
            "encoder_endpoint_error_degrees": 0.05,
        }
        summary = {
            "schema": "pan-tilt-gimbal.motion-speed-ladder.group.v1",
            "group_id": f"update-rate-{rate}hz",
            "stage": "update_rate_qualification",
            "metrics": {
                "requested_update_rate_hz": rate,
                "axes": {"1": dict(rate_metrics), "2": dict(rate_metrics)},
            },
            "rate_verdict": {
                "passed": passed,
                "checks_by_axis": all_passed_checks if passed else [
                    {**check, "p95_interval_within_1_5_periods": False}
                    for check in all_passed_checks
                ],
            },
        }
        group_dir = source_dir / "groups" / f"update-rate-{rate}hz"
        group_dir.mkdir(parents=True)
        (group_dir / "summary.json").write_text(json.dumps(summary), encoding="utf-8")
        command_rows = []
        encoder_rows = []
        speed_rows = []
        for axis in (1, 2):
            for move_index in (1, 2):
                base_time = float(axis * 10 + move_index)
                command_rows.append({
                    "axis": axis,
                    "sequence": len(command_rows) + 1,
                    "move_index": move_index,
                    "monotonic": base_time,
                    "hold": False,
                })
                encoder_rows.extend((
                    {
                        "axis": axis,
                        "move_index": move_index,
                        "monotonic": base_time + 0.1,
                        "tracking_error_degrees": 1.2,
                        "speed_degrees_per_second": 1.0,
                    },
                    {
                        "axis": axis,
                        "move_index": move_index,
                        "monotonic": base_time + 0.2,
                        "tracking_error_degrees": 0.05,
                        "speed_degrees_per_second": 0.0,
                    },
                ))
            for sample_index in (1, 2, 3):
                if rate == 100 and axis == 1 and sample_index == 3:
                    speed_rows.append({
                        "axis": axis,
                        "sequence": sample_index,
                        "status": "read_error",
                        "error": "fixture timeout",
                    })
                else:
                    speed_rows.append({
                        "axis": axis,
                        "sequence": sample_index,
                        "status": "ok",
                        "velocity_degrees_per_second": 2.0,
                    })
        (group_dir / "commands.jsonl").write_text(
            "".join(f"{json.dumps(row)}\n" for row in command_rows),
            encoding="utf-8",
        )
        (group_dir / "encoder-readbacks.jsonl").write_text(
            "".join(f"{json.dumps(row)}\n" for row in encoder_rows),
            encoding="utf-8",
        )
        (group_dir / "drive-speed-readbacks.jsonl").write_text(
            "".join(f"{json.dumps(row)}\n" for row in speed_rows),
            encoding="utf-8",
        )
        (group_dir / "imu.jsonl").write_text('{"fixture":true}\n', encoding="utf-8")

    runtime._session_id = source_session_id
    runtime._seed = 20260930
    runtime._started_utc = datetime.now(timezone.utc).isoformat()
    runtime._groups_planned = 18
    runtime._groups_finished = 2
    runtime._finalize_archive(source_dir, "failed", time.monotonic(), "500 Hz qualification fault")

    started = runtime.start(seed=20260930, qualification_session_id=source_session_id)
    assert started["selected_update_rate_hz"] == 200
    assert started["qualification_session_id"] == source_session_id
    assert started["planned_groups"] == 15
    runtime._thread.join(timeout=10.0)
    assert runtime._thread is not None and not runtime._thread.is_alive()

    status = runtime.snapshot()
    assert status["state"] == "completed"
    assert status["selected_update_rate_hz"] == 200
    assert status["finished_groups"] == 15
    assert plant.rate == 100
    manifest = runtime.read_manifest(status["session_id"])
    assert manifest["qualification_session_id"] == source_session_id
    plan = json.loads(runtime.artifact_path(status["session_id"], "plan.json").read_text(encoding="utf-8"))
    assert plan["reused_qualification"]["qualified_rates_hz"] == [200]
    assert not (runtime.find_session_dir(status["session_id"]) / "groups" / "update-rate-500hz").exists()


def test_ladder_rejects_modified_qualification_summary(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    archive_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(archive_root)
    source_session_id = str(uuid.uuid4())
    source_dir = archive_root / f"motion-speed-ladder-20260930T000000Z-{source_session_id}"
    source_dir.mkdir()
    summary_path = source_dir / "groups" / "update-rate-100hz" / "summary.json"
    summary_path.parent.mkdir(parents=True)
    summary_path.write_text("{}", encoding="utf-8")
    runtime._session_id = source_session_id
    runtime._seed = 20260930
    runtime._started_utc = datetime.now(timezone.utc).isoformat()
    runtime._finalize_archive(source_dir, "failed", time.monotonic(), "test source")
    summary_path.write_text('{"group_id":"update-rate-100hz"}', encoding="utf-8")

    with pytest.raises(SweepRuntimeError, match="checksum does not match"):
        runtime.start(seed=1, qualification_session_id=source_session_id)
    assert runtime.snapshot()["state"] == "idle"
    assert len(list(archive_root.glob("motion-speed-ladder-*"))) == 1


def test_failed_owner_claim_is_archived_and_retained_owner_blocks_restarts(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    plant = _FakeMotionPlant(evidence_root)
    plant.active_session = "preexisting-owner"

    def reject_owner(session_id: str | None) -> None:
        if session_id is not None:
            raise SweepRuntimeError("another experiment already owns the control channel")
        plant.active_session = None

    plant.set_active = reject_owner  # type: ignore[method-assign]
    runtime = plant.runtime(archive_root)

    with pytest.raises(SweepRuntimeError, match="another experiment"):
        runtime.start(seed=8)
    failed = runtime.snapshot()
    assert failed["state"] == "failed"
    manifest = runtime.read_manifest(failed["session_id"])
    assert manifest["state"] == "failed"
    assert "another experiment" in manifest["error"]

    runtime._control_owner_retained = True
    with pytest.raises(SweepRuntimeError, match="previous session retained"):
        runtime.start(seed=9)


def test_finalizing_session_rejects_cancel_and_new_start(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    runtime = _FakeMotionPlant(evidence_root).runtime(archive_root)
    runtime._state = "finalizing"

    assert runtime.cancel()["state"] == "finalizing"
    with pytest.raises(SweepRuntimeError, match="already active"):
        runtime.start(seed=10)
    assert not archive_root.exists()


class _MemorySink:
    def __init__(self) -> None:
        self.rows: list[dict] = []

    def write(self, row: dict) -> None:
        self.rows.append(row)


def _trace_row(sequence: int) -> dict:
    return {"sequence": sequence, "monotonic": float(sequence), "velocity_degrees_per_second": 0.0}


def test_ring_eviction_of_already_collected_samples_does_not_fail_trace_collection(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    runtime._trace_cursors[(1, "command")] = 8192
    runtime._trace_drops[(1, "command")] = 0

    def command_trace(axis: int, after: int, limit: int) -> dict:
        if axis == 1:
            return {
                "first_available_sequence": 3,
                "latest_sequence": 8194,
                "dropped_samples": 12,
                "samples": [_trace_row(8193), _trace_row(8194)],
            }
        return {"first_available_sequence": None, "latest_sequence": 0, "dropped_samples": 0, "samples": []}

    runtime.command_trace = command_trace
    sinks = (_MemorySink(), _MemorySink(), _MemorySink())
    now = time.monotonic()
    runtime._collect_traces(
        *sinks,
        "ring-wrap",
        datetime.now(timezone.utc),
        now,
    )

    assert [row["sequence"] for row in sinks[0].rows] == [8193, 8194]
    assert runtime._trace_cursors[(1, "command")] == 8194


def test_ring_eviction_of_uncollected_samples_fails_trace_collection(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    runtime = _FakeMotionPlant(evidence_root).runtime(tmp_path / "experiments")
    runtime._trace_cursors[(1, "command")] = 1
    runtime.command_trace = lambda axis, after, limit: {
        "first_available_sequence": 3,
        "latest_sequence": 3,
        "dropped_samples": 1,
        "samples": [_trace_row(3)],
    }

    with pytest.raises(SweepRuntimeError, match="evidence gap.*oldest retained 3"):
        runtime._collect_traces(
            _MemorySink(),
            _MemorySink(),
            _MemorySink(),
            "missed-wrap",
            datetime.now(timezone.utc),
            time.monotonic(),
        )


def test_runtime_interlock_failure_stops_current_group_and_archives_failed_session(tmp_path: Path) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    archive_root = tmp_path / "experiments"
    plant = _FakeMotionPlant(evidence_root)
    plant.fail_health_after_first_move = True
    runtime = plant.runtime(archive_root)

    runtime.start(seed=4321)
    assert runtime._thread is not None
    runtime._thread.join(timeout=10.0)

    status = runtime.snapshot()
    assert status["state"] == "failed"
    assert "runtime interlock failed" in status["error"]
    assert plant.stop_count >= 1
    assert max(plant.caps.values()) == 15.0
    manifest = runtime.read_manifest(status["session_id"])
    assert manifest["state"] == "failed"


def test_encoder_speed_guard_accounts_for_one_count_but_rejects_material_overspeed(
    tmp_path: Path,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    runtime = plant.runtime(tmp_path / "experiments")
    runtime._stop_and_wait = lambda _session_id: True  # type: ignore[method-assign]

    runtime._enforce_measured_encoder_speed_caps(
        [{
            "axis": 2,
            "status": "ok",
            "encoder_velocity_degrees_per_second": 31.018347,
            "sample_interval_seconds": 0.109975,
        }],
        (2,),
        safety_velocity_caps_by_axis={2: 30.0},
    )
    with pytest.raises(SweepRuntimeError, match="32.000 > 31.050"):
        runtime._enforce_measured_encoder_speed_caps(
            [{
                "axis": 2,
                "status": "ok",
                "encoder_velocity_degrees_per_second": 32.0,
                "sample_interval_seconds": 0.109975,
            }],
            (2,),
            safety_velocity_caps_by_axis={2: 30.0},
        )
    with pytest.raises(SweepRuntimeError, match="16.500 > 16.050"):
        runtime._enforce_measured_encoder_speed_caps(
            [{
                "axis": 2,
                "status": "ok",
                "encoder_velocity_degrees_per_second": 16.5,
                "sample_interval_seconds": 0.109975,
            }],
            (2,),
            safety_velocity_caps_by_axis={2: 15.0},
        )


def test_emergency_reference_invalidation_does_not_add_cleanup_cap_restore_failure(
    tmp_path: Path,
) -> None:
    evidence_root = tmp_path / "observer-captures"
    evidence_root.mkdir()
    plant = _FakeMotionPlant(evidence_root)
    plant.speed_readback_failure_axis = 1
    runtime = plant.runtime(tmp_path / "experiments")

    started = runtime.start(seed=4321)
    assert runtime._thread is not None
    runtime._thread.join(timeout=10.0)
    assert not runtime._thread.is_alive()

    status = runtime.snapshot()
    assert status["state"] == "failed"
    assert "drive speed readback failed" in (status["error"] or "")
    assert "could not be restored" not in (status["error"] or "")
    assert plant.emergency_stop_count == 1
    assert plant.active_session is None
    assert plant.can_enabled == {1: False, 2: False}
    motion = plant.snapshot()["axes"]
    for axis in (1, 2):
        assert motion[str(axis)]["reference_captured"] is False
        assert motion[str(axis)]["max_velocity_degrees_per_second"] == plant.profile_caps[axis]
        assert motion[str(axis)]["f5_speed_command_scale"] == plant.profile_command_scales[axis]
    events = (runtime.find_session_dir(started["session_id"]) / "events.jsonl").read_text()
    assert '"event": "speed_cap_profile_verified_after_reference_release"' in events
    assert '"verified": true' in events
