"""Session runner for planned-position speed-cap research.

All motion is delegated to the process's existing planned-position loop. This
module owns sequencing, evidence capture, cancellation, and archive integrity;
it never opens CAN, changes GPIO, or sends motor frames itself.
"""

from __future__ import annotations

import json
import hashlib
import math
import os
import random
import shutil
import statistics
import stat
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath
from typing import Any, Callable, Iterable

from .axis_calibration import PAN_GEAR_REDUCTION_RATIO, TILT_GEAR_REDUCTION_RATIO
from .gimbal_can import DEFAULT_ENCODER_COUNTS_PER_REVOLUTION
from .gimbal_sweep_runtime import (
    SweepRuntimeError,
    _archive_capture,
    _utc_now,
    _write_new_json,
    sha256_file,
)
from .motion_runtime import (
    EXPERIMENT_F5_SPEED_COMMAND_SCALE,
    F5_SPEED_PARAMETER_BASE_SUBDIVISION,
    POSITION_SETTLE_ACCELERATION_EPSILON_DPS2,
    POSITION_SETTLE_JERK_EPSILON_DPS3,
    POSITION_SETTLE_VELOCITY_EPSILON_DPS,
    POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES,
)


SPEED_CAP_LADDER_DPS = (15, 30, 60, 120, 240, 480, 960)
# The 15 dps rung is a measurement step before the first target rung. A miss
# there must remain a failed cap result, but it need not abort the experiment
# while measured motion stays inside the first target rung's hard envelope.
MINIMUM_LIVE_SAFETY_CAP_DPS = 30.0
SPEED_CAP_GROUP_ORDER = tuple(
    (axis, cap, f"axis-{axis}-{cap}dps")
    for axis in (1, 2)
    for cap in SPEED_CAP_LADDER_DPS
)


def motion_speed_ladder_f5_command_scale(
    axis: int,
    velocity_cap_dps: float,
    motor_subdivision: int,
    *,
    policy: str = "conservative",
) -> float:
    """Map the requested cap to the F5 field policy selected by the experiment.

    ``conservative`` preserves the historical ladder calibration. A selected
    cap-screening run can request ``nominal`` so it tests the nearest integer
    F5 field instead of making the requested cap unreachable by construction.
    Measured 0x32 speed remains the authority for attainment and safety.
    """

    if axis not in (1, 2):
        raise ValueError("axis must be 1 (Pan) or 2 (Tilt)")
    if (
        isinstance(velocity_cap_dps, bool)
        or not isinstance(velocity_cap_dps, (int, float))
        or not math.isfinite(float(velocity_cap_dps))
        or float(velocity_cap_dps) <= 0.0
    ):
        raise ValueError("velocity_cap_dps must be finite and positive")
    if (
        isinstance(motor_subdivision, bool)
        or not isinstance(motor_subdivision, int)
        or not 1 <= motor_subdivision <= 256
    ):
        raise ValueError("motor_subdivision must be an integer from 1 to 256")
    if policy not in {"conservative", "nominal"}:
        raise ValueError("policy must be 'conservative' or 'nominal'")
    if policy == "nominal":
        return 1.0
    if axis == 1:
        return EXPERIMENT_F5_SPEED_COMMAND_SCALE

    nominal_field = (
        float(velocity_cap_dps)
        * TILT_GEAR_REDUCTION_RATIO
        * motor_subdivision
        / (6.0 * F5_SPEED_PARAMETER_BASE_SUBDIVISION)
    )
    nominal_integer_field = math.floor(nominal_field + 1e-9)
    one_motor_rpm_in_fields = max(
        1,
        math.ceil(motor_subdivision / F5_SPEED_PARAMETER_BASE_SUBDIVISION - 1e-9),
    )
    calibrated_field = nominal_integer_field - one_motor_rpm_in_fields
    if calibrated_field < 1:
        return EXPERIMENT_F5_SPEED_COMMAND_SCALE
    return calibrated_field / nominal_field
# Keep qualification within the research plan's 100/200/500 Hz envelope.
# The earlier 750/1000 Hz qualification picked 1000 despite timing misses, and
# the 1000 Hz dual-axis run lost CAN readbacks almost immediately.
UPDATE_RATE_CANDIDATES_HZ = (100, 200, 500)
MAX_CONSECUTIVE_DRIVE_SPEED_READBACK_ERRORS = 5
SINGLE_POINT_TARGET_COUNT = 10
CONTINUOUS_WAYPOINT_COUNT = 12
MIN_FREE_BYTES = 1_073_741_824
MOTION_SETTLE_TIMEOUT_SECONDS = 90.0
REFERENCE_HANDOFF_SETTLE_TIMEOUT_SECONDS = 10.0
MOTION_SETTLE_TIMEOUT_MARGIN_SECONDS = 60.0
UPDATE_RATE_BENCHMARK_EXCURSION_DEGREES = 3.0
RESEARCH_EXCURSION_DEGREES = {1: 60.0, 2: 180.0}
TRACE_COLLECTION_INTERVAL_SECONDS = 0.1
MOTION_STATUS_POLL_INTERVAL_SECONDS = 0.02
HEALTH_MONITOR_INTERVAL_SECONDS = 0.5
CAN_DISABLE_RETRY_TIMEOUT_SECONDS = 5.0
CAN_DISABLE_RETRY_INTERVAL_SECONDS = 0.1
STOP_FEEDBACK_MAX_AGE_SECONDS = 0.5
STOP_FEEDBACK_REQUIRED_SAMPLES = 3
STOPPED_RESIDUAL_REQUIRED_SAMPLES = 8
ENDPOINT_SETTLE_FEEDBACK_GRACE_SECONDS = 1.0
# A large endpoint error can be normal catch-up while the drive is still moving
# at its cap. Treat it as a fault only if fresh encoder samples show the error
# growing or failing to make measurable progress; this still bounds stalled
# endpoints far below the general motion-settle timeout.
ENDPOINT_TRACKING_HARD_FAULT_THRESHOLD_DEGREES = 10.0
ENDPOINT_TRACKING_NO_PROGRESS_SECONDS = 0.5
ENDPOINT_TRACKING_MIN_PROGRESS_DEGREES = 0.25
ENDPOINT_TRACKING_REGRESSION_DEGREES = 1.0
# Leave a small margin inside the experiment's already-bounded soft range.
CAP_CANARY_EDGE_MARGIN_DEGREES = 2.0
CAP_CANARY_PROFILE = "bounded-full-range-sweep-v2"
WAYPOINT_ORDERING_POLICY = "minimum_travel_order_v1"
# Drive speed readback is quantized; count a cap as attained only within 1 degree/second.
VELOCITY_CAP_READBACK_TOLERANCE_DPS = 1.0


def _encoder_velocity_quantization_margin_dps(sample_interval_seconds: Any, gear_ratio: Any) -> float:
    """Bound one encoder count of velocity uncertainty for a finite difference."""

    if (
        isinstance(sample_interval_seconds, bool)
        or not isinstance(sample_interval_seconds, (int, float))
        or not math.isfinite(float(sample_interval_seconds))
        or float(sample_interval_seconds) <= 0.0
        or isinstance(gear_ratio, bool)
        or not isinstance(gear_ratio, (int, float))
        or not math.isfinite(float(gear_ratio))
        or float(gear_ratio) <= 0.0
    ):
        return 0.0
    counts_per_platform_revolution = DEFAULT_ENCODER_COUNTS_PER_REVOLUTION * float(gear_ratio)
    return 360.0 / (counts_per_platform_revolution * float(sample_interval_seconds))


class MotionSpeedLadderRuntime:
    """Run fixed-seed rate qualification and the equal-cap research ladder."""

    def __init__(
        self,
        *,
        experiment_root: Path,
        preflight: Callable[[], dict[str, Any]],
        monitor: Callable[[str], dict[str, Any]],
        set_active: Callable[[str | None], None],
        capture_reference: Callable[[str, int], dict[str, Any]],
        set_can_enabled: Callable[[str, int, bool], dict[str, Any]],
        set_velocity_caps: Callable[..., dict[str, Any]],
        set_update_rate: Callable[[str, int], dict[str, Any]],
        move_target: Callable[[str, int, float], dict[str, Any]],
        move_waypoints: Callable[[str, list[dict[int, float]]], dict[str, Any]],
        stop_motion: Callable[[str], dict[str, Any]],
        emergency_stop: Callable[[str], dict[str, Any]],
        release_references: Callable[[str], dict[str, Any]],
        motion_snapshot: Callable[[], dict[str, Any]],
        command_trace: Callable[[int, int, int], dict[str, Any]],
        speed_trace: Callable[[int, int, int], dict[str, Any]],
        encoder_trace: Callable[[int, int, int], dict[str, Any]],
        imu_capture: Callable[[str, str, str, dict[str, Any]], dict[str, Any]],
    ) -> None:
        self.experiment_root = Path(experiment_root)
        self.preflight = preflight
        self.monitor = monitor
        self.set_active = set_active
        self.capture_reference = capture_reference
        self.set_can_enabled = set_can_enabled
        self.set_velocity_caps = set_velocity_caps
        self.set_update_rate = set_update_rate
        self.move_target = move_target
        self.move_waypoints = move_waypoints
        self.stop_motion = stop_motion
        self.emergency_stop = emergency_stop
        self.release_references = release_references
        self.motion_snapshot = motion_snapshot
        self.command_trace = command_trace
        self.speed_trace = speed_trace
        self.encoder_trace = encoder_trace
        self.imu_capture = imu_capture

        self._lock = threading.RLock()
        self._events_lock = threading.RLock()
        self._state = "idle"
        self._session_id: str | None = None
        self._session_dir: Path | None = None
        self._seed: int | None = None
        self._started_utc: str | None = None
        self._current: dict[str, Any] | None = None
        self._groups_finished = 0
        self._groups_planned = 0
        self._last_group_result: dict[str, Any] | None = None
        self._error: str | None = None
        self._selected_update_rate_hz: int | None = None
        self._qualification_session_id: str | None = None
        self._reused_qualification: dict[str, Any] | None = None
        self._resume_context: dict[str, Any] | None = None
        self._screening_plan: dict[str, Any] | None = None
        self._reused_group_ids: list[str] = []
        self._control_owner_retained = False
        self._cancel = threading.Event()
        self._thread: threading.Thread | None = None
        self._events: Any | None = None
        self._trace_cursors: dict[tuple[int, str], int] = {}
        self._trace_drops: dict[tuple[int, str], int] = {}
        self._active_capture: tuple[str, dict[str, Any], Path, dict[str, Any]] | None = None
        self._current_move_index: int | None = None

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "state": self._state,
                "session_id": self._session_id,
                "seed": self._seed,
                "planned_groups": self._groups_planned,
                "finished_groups": self._groups_finished,
                "current_group": None if self._current is None else dict(self._current),
                "last_group_result": None if self._last_group_result is None else dict(self._last_group_result),
                "selected_update_rate_hz": self._selected_update_rate_hz,
                "qualification_session_id": self._qualification_session_id,
                "mode": "cap_screening" if self._screening_plan is not None else "full_ladder",
                "screening_plan": (
                    None if self._screening_plan is None else dict(self._screening_plan)
                ),
                "resumed_from_session_id": (
                    None if self._resume_context is None else self._resume_context["source_session_id"]
                ),
                "reused_group_ids": list(self._reused_group_ids),
                "reused_group_source_session_ids": (
                    {}
                    if self._resume_context is None
                    else dict(self._resume_context["reused_group_source_session_ids"])
                ),
                "error": self._error,
                "session_path": str(self._session_dir) if self._session_dir else None,
                "control_owner_retained": self._control_owner_retained,
                "physical_power_controlled_by_experiment": False,
                "video_recording": False,
            }

    def start(
        self,
        seed: int | None = None,
        *,
        qualification_session_id: str | None = None,
        resume_session_id: str | None = None,
        screening: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        screening_plan = self._validate_screening_request(screening)
        if screening_plan is not None and (
            qualification_session_id is not None or resume_session_id is not None
        ):
            raise ValueError("cap screening cannot reuse or resume a speed-ladder session")
        resume_context = (
            None if resume_session_id is None else self._load_resumable_prefix(resume_session_id)
        )
        if resume_context is not None:
            source_seed = resume_context["seed"]
            if seed is not None and seed != source_seed:
                raise ValueError("seed must match the source session when resuming")
            seed = source_seed
            source_qualification_id = resume_context.get("qualification_session_id")
            if qualification_session_id is not None and qualification_session_id != source_qualification_id:
                raise ValueError("qualification_session_id must match the source session when resuming")
            qualification_session_id = source_qualification_id
        elif seed is None:
            seed = 20260930
        if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed <= 2**31 - 1:
            raise ValueError("seed must be an integer from 0 to 2^31-1")
        with self._lock:
            if self._state in {
                "preflight",
                "qualifying_update_rate",
                "running",
                "cancelling",
                "finalizing",
            }:
                raise SweepRuntimeError("a motion speed-ladder session is already active")
            if self._control_owner_retained:
                raise SweepRuntimeError(
                    "a previous session retained the motion owner after an unconfirmed stop; recover it before restarting"
                )
            qualification = (
                None
                if qualification_session_id is None
                else self._load_reusable_qualification(qualification_session_id)
            )
            if (
                resume_context is not None
                and qualification is not None
                and qualification["selected_rate_hz"] != resume_context["selected_update_rate_hz"]
            ):
                raise SweepRuntimeError("resume source update rate does not match its reusable qualification")
            self.experiment_root.mkdir(parents=True, exist_ok=True)
            if shutil.disk_usage(self.experiment_root).free < MIN_FREE_BYTES:
                raise SweepRuntimeError("less than 1 GiB is free in the experiment data volume")
            session_id = str(uuid.uuid4())
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            session_dir = self.experiment_root / f"motion-speed-ladder-{stamp}-{session_id}"
            session_dir.mkdir(mode=0o700, parents=False, exist_ok=False)
            self._session_id = session_id
            self._session_dir = session_dir
            self._seed = seed
            self._started_utc = _utc_now()
            self._current = None
            self._groups_finished = 0
            self._last_group_result = None
            self._groups_planned = 1 if screening_plan is not None else (
                (0 if qualification is not None else len(UPDATE_RATE_CANDIDATES_HZ))
                + 2 * len(SPEED_CAP_LADDER_DPS)
                + 1
            )
            self._qualification_session_id = qualification_session_id
            self._reused_qualification = qualification
            self._resume_context = resume_context
            self._screening_plan = screening_plan
            self._reused_group_ids = (
                [] if resume_context is None else list(resume_context["reused_group_ids"])
            )
            self._selected_update_rate_hz = (
                None if qualification is None else int(qualification["selected_rate_hz"])
            )
            self._control_owner_retained = False
            self._error = None
            self._cancel = threading.Event()
            self._trace_cursors.clear()
            self._trace_drops.clear()
            _write_new_json(session_dir / "session.json", {
                "schema": "pan-tilt-gimbal.motion-speed-ladder.session.v1",
                "session_id": session_id,
                "seed": seed,
                "created_at_utc": self._started_utc,
                "experiment_mode": "cap_screening" if screening_plan is not None else "full_ladder",
                "screening_plan": screening_plan,
                "state": "preflight",
                "speed_caps_degrees_per_second": list(SPEED_CAP_LADDER_DPS),
                "waypoint_ordering_policy": WAYPOINT_ORDERING_POLICY,
                "group_execution_order": (
                    [f"screen-axis-{screening_plan['axis']}-{int(screening_plan['velocity_cap_dps'])}dps"]
                    if screening_plan is not None
                    else [group_id for _, _, group_id in SPEED_CAP_GROUP_ORDER]
                    + ["dual-axis-960dps"]
                ),
                "update_rate_candidates_hz": list(UPDATE_RATE_CANDIDATES_HZ),
                "qualification_session_id": qualification_session_id,
                "reused_qualification": qualification,
                "resumed_from_session_id": (
                    None if resume_context is None else resume_context["source_session_id"]
                ),
                "reused_group_ids": self._reused_group_ids,
                "reused_group_source_session_ids": (
                    {}
                    if resume_context is None
                    else resume_context["reused_group_source_session_ids"]
                ),
                "resume_source_manifest_sha256": (
                    None if resume_context is None else resume_context["source_manifest_sha256"]
                ),
                "selected_update_rate_hz": self._selected_update_rate_hz,
                "holding_torque_policy": "release-between-completed-groups-and-after-session",
                "single_point_targets_per_axis_and_cap": (
                    None if screening_plan is not None else SINGLE_POINT_TARGET_COUNT
                ),
                "continuous_waypoint_count": (
                    None if screening_plan is not None else CONTINUOUS_WAYPOINT_COUNT
                ),
                "dual_axis_sync_cap_degrees_per_second": (
                    None if screening_plan is not None else SPEED_CAP_LADDER_DPS[-1]
                ),
                "video_recording": False,
            })
            self._events = (session_dir / "events.jsonl").open("x", encoding="utf-8", buffering=1)
            self._append_event("session_created", {"seed": seed, "planned_groups": self._groups_planned})
            self._state = "preflight"
            owner_acquired = False
            try:
                self.set_active(session_id)
                owner_acquired = True
                self._thread = threading.Thread(
                    target=self._run_session,
                    name="gimbal-motion-speed-ladder",
                    daemon=True,
                )
                self._thread.start()
            except BaseException as exc:
                failure = f"{type(exc).__name__}: {exc}"
                safe_to_release_owner = True
                if owner_acquired:
                    try:
                        self.set_active(None)
                    except Exception as cleanup_exc:  # noqa: BLE001
                        safe_to_release_owner = False
                        failure = self._append_failure(
                            failure,
                            f"motion owner release failed: {type(cleanup_exc).__name__}: {cleanup_exc}",
                        )
                try:
                    self._append_event("session_start_failed", {"error": failure})
                except OSError as cleanup_exc:
                    failure = self._append_failure(failure, f"failure event could not be written: {cleanup_exc}")
                try:
                    self._close_events()
                except (OSError, ValueError) as cleanup_exc:
                    failure = self._append_failure(failure, f"event archive close failed: {cleanup_exc}")
                try:
                    self._finalize_archive(session_dir, "failed", time.monotonic(), failure)
                except Exception as cleanup_exc:  # noqa: BLE001
                    failure = self._append_failure(
                        failure,
                        f"archive finalization failed: {type(cleanup_exc).__name__}: {cleanup_exc}",
                    )
                self._state = "failed"
                self._error = failure
                self._current = None
                self._control_owner_retained = not safe_to_release_owner
                raise
            return self.snapshot()

    @staticmethod
    def _validate_screening_request(value: Any) -> dict[str, Any] | None:
        if value is None:
            return None
        if not isinstance(value, dict):
            raise ValueError("screening must be an object")
        allowed = {
            "axis",
            "velocity_cap_dps",
            "start_degrees",
            "end_degrees",
            "repetitions",
            "update_rate_hz",
            "minimum_plateau_seconds",
            "f5_speed_command_policy",
            "f5_speed_command_scale",
        }
        if set(value) - allowed:
            raise ValueError("screening contains unsupported fields")
        axis = value.get("axis")
        if isinstance(axis, bool) or not isinstance(axis, int) or axis not in (1, 2):
            raise ValueError("screening.axis must be 1 (Pan) or 2 (Tilt)")
        cap = value.get("velocity_cap_dps")
        if (
            isinstance(cap, bool)
            or not isinstance(cap, (int, float))
            or not math.isfinite(float(cap))
            or float(cap) not in SPEED_CAP_LADDER_DPS
        ):
            raise ValueError("screening.velocity_cap_dps must be a supported ladder cap")
        endpoints = []
        for key in ("start_degrees", "end_degrees"):
            endpoint = value.get(key)
            if (
                isinstance(endpoint, bool)
                or not isinstance(endpoint, (int, float))
                or not math.isfinite(float(endpoint))
            ):
                raise ValueError(f"screening.{key} must be a finite number")
            endpoints.append(float(endpoint))
        if abs(endpoints[1] - endpoints[0]) <= 1e-6:
            raise ValueError("screening start and end must differ")
        repetitions = value.get("repetitions", 2)
        if isinstance(repetitions, bool) or not isinstance(repetitions, int) or not 1 <= repetitions <= 10:
            raise ValueError("screening.repetitions must be an integer from 1 to 10")
        update_rate_hz = value.get("update_rate_hz", UPDATE_RATE_CANDIDATES_HZ[0])
        if (
            isinstance(update_rate_hz, bool)
            or not isinstance(update_rate_hz, int)
            or update_rate_hz not in UPDATE_RATE_CANDIDATES_HZ
        ):
            raise ValueError("screening.update_rate_hz must be 100, 200, or 500")
        minimum_plateau_seconds = value.get("minimum_plateau_seconds", 0.5)
        if (
            isinstance(minimum_plateau_seconds, bool)
            or not isinstance(minimum_plateau_seconds, (int, float))
            or not math.isfinite(float(minimum_plateau_seconds))
            or not 0.25 <= float(minimum_plateau_seconds) <= 5.0
        ):
            raise ValueError("screening.minimum_plateau_seconds must be from 0.25 to 5 seconds")
        f5_speed_command_policy = value.get("f5_speed_command_policy", "nominal")
        if (
            not isinstance(f5_speed_command_policy, str)
            or f5_speed_command_policy not in {"nominal", "conservative"}
        ):
            raise ValueError("screening.f5_speed_command_policy must be nominal or conservative")
        if "f5_speed_command_scale" in value and "f5_speed_command_policy" in value:
            raise ValueError(
                "screening.f5_speed_command_scale cannot be combined with f5_speed_command_policy"
            )
        f5_speed_command_scale = value.get("f5_speed_command_scale")
        if f5_speed_command_scale is not None and (
            isinstance(f5_speed_command_scale, bool)
            or not isinstance(f5_speed_command_scale, (int, float))
            or not math.isfinite(float(f5_speed_command_scale))
            or not 0.0 < float(f5_speed_command_scale) <= 1.0
        ):
            raise ValueError("screening.f5_speed_command_scale must be greater than 0 and at most 1")
        if f5_speed_command_scale is not None:
            f5_speed_command_policy = "explicit_scale"
        return {
            "axis": int(axis),
            "velocity_cap_dps": float(cap),
            "start_degrees": endpoints[0],
            "end_degrees": endpoints[1],
            "repetitions": repetitions,
            "update_rate_hz": update_rate_hz,
            "minimum_plateau_seconds": float(minimum_plateau_seconds),
            "f5_speed_command_policy": f5_speed_command_policy,
            "f5_speed_command_scale": (
                None if f5_speed_command_scale is None else float(f5_speed_command_scale)
            ),
        }

    def _screening_f5_policy_label(self, axis: int) -> str:
        if self._screening_plan is None:
            return (
                "nominal_cap"
                if axis == 1
                else "nominal_cap_minus_empirical_one_motor_rpm_bias"
            )
        if self._screening_plan["axis"] != axis:
            return "historical_conservative_scale"
        policy = self._screening_plan["f5_speed_command_policy"]
        if policy == "explicit_scale":
            return f"explicit_scale_{self._screening_plan['f5_speed_command_scale']:.6f}"
        if policy == "conservative" and axis == 1:
            return "nominal_equivalent_for_pan"
        return "nominal_cap" if policy == "nominal" else "historical_conservative_scale"

    def _screening_f5_command_scale(self, axis: int, cap_dps: float, subdivision: int) -> float:
        screening_plan = self._screening_plan
        if screening_plan is None or screening_plan["axis"] != axis:
            policy = "conservative"
        else:
            policy = str(screening_plan["f5_speed_command_policy"])
            if policy == "explicit_scale":
                if math.isclose(
                    float(screening_plan["velocity_cap_dps"]),
                    float(cap_dps),
                    rel_tol=0.0,
                    abs_tol=1e-9,
                ):
                    return float(screening_plan["f5_speed_command_scale"])
                policy = "nominal"
        return motion_speed_ladder_f5_command_scale(
            axis,
            cap_dps,
            subdivision,
            policy=policy,
        )

    @staticmethod
    def _encoder_endpoint_metrics(
        axis_commands: list[dict[str, Any]],
        axis_encoders: list[dict[str, Any]],
    ) -> dict[str, Any]:
        expected_move_indexes = {
            row.get("move_index")
            for row in axis_commands
            if isinstance(row.get("move_index"), int)
            and not isinstance(row.get("move_index"), bool)
        }
        endpoint_samples: dict[int, dict[str, Any]] = {}
        for row in axis_encoders:
            if row.get("sample_kind") == "motion_encoder":
                continue
            move_index = row.get("move_index")
            monotonic = row.get("monotonic")
            tracking_error = row.get("tracking_error_degrees")
            if (
                not isinstance(move_index, int)
                or isinstance(move_index, bool)
                or not isinstance(monotonic, (int, float))
                or not math.isfinite(float(monotonic))
                or not isinstance(tracking_error, (int, float))
                or not math.isfinite(float(tracking_error))
            ):
                continue
            previous = endpoint_samples.get(move_index)
            if previous is None or float(monotonic) > float(previous["monotonic"]):
                endpoint_samples[move_index] = row

        endpoint_errors = [
            abs(float(row["tracking_error_degrees"]))
            for move_index, row in endpoint_samples.items()
            if move_index in expected_move_indexes
        ]
        tracking_errors = [
            abs(float(row["tracking_error_degrees"]))
            for row in axis_encoders
            if isinstance(row.get("tracking_error_degrees"), (int, float))
            and math.isfinite(float(row["tracking_error_degrees"]))
        ]
        return {
            "encoder_endpoint_error_degrees": max(endpoint_errors, default=None),
            "encoder_peak_tracking_error_degrees": max(tracking_errors, default=None),
            "encoder_endpoint_move_count": len(endpoint_errors),
            "encoder_expected_move_count": len(expected_move_indexes),
            "encoder_endpoint_coverage_complete": (
                bool(expected_move_indexes)
                and expected_move_indexes.issubset(endpoint_samples)
            ),
        }

    def _load_reusable_qualification(self, session_id: str) -> dict[str, Any]:
        try:
            canonical_id = str(uuid.UUID(session_id))
        except (ValueError, TypeError, AttributeError) as exc:
            raise ValueError("qualification_session_id must be a canonical UUID") from exc
        if canonical_id != session_id:
            raise ValueError("qualification_session_id must be a canonical UUID")

        directory = self.find_session_dir(canonical_id)
        manifest_path = directory / "manifest.json"
        checksum_path = directory / "manifest.sha256"
        if any(path.is_symlink() or not path.is_file() for path in (manifest_path, checksum_path)):
            raise SweepRuntimeError("qualification archive manifest is unavailable or unsafe")
        manifest_bytes = manifest_path.read_bytes()
        manifest_digest = hashlib.sha256(manifest_bytes).hexdigest()
        expected_sidecar = f"{manifest_digest}  manifest.json\n"
        if checksum_path.read_text(encoding="ascii") != expected_sidecar:
            raise SweepRuntimeError("qualification archive manifest checksum does not match")
        try:
            manifest = json.loads(manifest_bytes.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise SweepRuntimeError("qualification archive manifest is invalid") from exc
        if (
            not isinstance(manifest, dict)
            or manifest.get("schema") != "pan-tilt-gimbal.motion-speed-ladder.archive.v1"
            or manifest.get("session_id") != canonical_id
            or manifest.get("state") not in {"completed", "failed", "cancelled"}
            or manifest.get("control_owner_retained") is not False
        ):
            raise SweepRuntimeError("qualification archive is not a finalized motion speed-ladder session")

        files = manifest.get("files")
        if not isinstance(files, list):
            raise SweepRuntimeError("qualification archive has no file manifest")
        file_entries: dict[str, list[dict[str, Any]]] = {}
        for item in files:
            if isinstance(item, dict) and isinstance(item.get("path"), str):
                file_entries.setdefault(item["path"], []).append(item)

        qualified_rates: list[int] = []
        summary_digests: dict[str, str] = {}
        for rate in UPDATE_RATE_CANDIDATES_HZ:
            relative_path = f"groups/update-rate-{rate}hz/summary.json"
            entries = file_entries.get(relative_path, [])
            if not entries:
                continue
            if len(entries) != 1:
                raise SweepRuntimeError(f"qualification archive has duplicate entries for {relative_path}")
            group_prefix = f"groups/update-rate-{rate}hz/"
            group_files: dict[str, Path] = {}
            for group_path, group_entries in file_entries.items():
                if not group_path.startswith(group_prefix):
                    continue
                if len(group_entries) != 1:
                    raise SweepRuntimeError(f"qualification archive has duplicate entries for {group_path}")
                group_entry = group_entries[0]
                artifact = self.artifact_path(canonical_id, group_path)
                if (
                    not isinstance(group_entry.get("sha256"), str)
                    or sha256_file(artifact) != group_entry.get("sha256")
                    or group_entry.get("bytes") != artifact.stat().st_size
                ):
                    raise SweepRuntimeError(f"qualification artifact checksum does not match: {group_path}")
                group_files[group_path.removeprefix(group_prefix)] = artifact
            if not {
                "summary.json",
                "commands.jsonl",
                "drive-speed-readbacks.jsonl",
                "encoder-readbacks.jsonl",
                "imu.jsonl",
            }.issubset(group_files):
                continue
            entry = entries[0]
            expected_digest = entry.get("sha256")
            summary_path = group_files["summary.json"]
            actual_digest = sha256_file(summary_path)
            if (
                not isinstance(expected_digest, str)
                or actual_digest != expected_digest
                or entry.get("bytes") != summary_path.stat().st_size
            ):
                raise SweepRuntimeError(f"qualification summary checksum does not match: {relative_path}")
            try:
                summary = json.loads(summary_path.read_text(encoding="utf-8"))
            except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
                raise SweepRuntimeError(f"qualification summary is invalid: {relative_path}") from exc
            if not isinstance(summary, dict):
                raise SweepRuntimeError(f"qualification summary is invalid: {relative_path}")
            metrics = summary.get("metrics")
            axis_metrics = metrics.get("axes") if isinstance(metrics, dict) else None
            if isinstance(axis_metrics, dict):
                command_rows = _read_jsonl_objects(group_files["commands.jsonl"])
                speed_rows = _read_jsonl_objects(group_files["drive-speed-readbacks.jsonl"])
                encoder_rows = _read_jsonl_objects(group_files["encoder-readbacks.jsonl"])
                for axis in (1, 2):
                    data = axis_metrics.get(str(axis))
                    if not isinstance(data, dict):
                        continue
                    axis_speed_rows = [row for row in speed_rows if row.get("axis") == axis]
                    valid_speeds = [
                        abs(float(row["velocity_degrees_per_second"]))
                        for row in axis_speed_rows
                        if row.get("status") == "ok"
                        and isinstance(row.get("velocity_degrees_per_second"), (int, float))
                        and not isinstance(row.get("velocity_degrees_per_second"), bool)
                        and math.isfinite(float(row["velocity_degrees_per_second"]))
                    ]
                    data["drive_speed_readback_count"] = len(valid_speeds)
                    data["drive_speed_readback_error_count"] = (
                        len(axis_speed_rows) - len(valid_speeds)
                    )
                    data["drive_readback_peak_velocity_dps"] = max(valid_speeds, default=0.0)
                    data.update(self._encoder_endpoint_metrics(
                        [
                            row for row in command_rows
                            if row.get("axis") == axis
                            and row.get("sequence") is not None
                            and row.get("hold") is not True
                        ],
                        [row for row in encoder_rows if row.get("axis") == axis],
                    ))
            metric_rate = (
                metrics.get("requested_update_rate_hz")
                if isinstance(metrics, dict)
                else None
            )
            summary_rate = summary.get("requested_update_rate_hz")
            if summary_rate is not None and metric_rate is not None and summary_rate != metric_rate:
                raise SweepRuntimeError(f"qualification rate evidence conflicts: {relative_path}")
            requested_rate = summary_rate if summary_rate is not None else metric_rate
            verdict = summary.get("rate_verdict") if isinstance(summary, dict) else None
            if (
                summary.get("group_id") != f"update-rate-{rate}hz"
                or summary.get("stage") != "update_rate_qualification"
                or requested_rate != rate
                or summary.get("error") is not None
            ):
                continue
            try:
                recomputed_verdict = self._rate_verdict(summary, rate)
            except (KeyError, TypeError, ValueError):
                continue
            checks = recomputed_verdict.get("checks_by_axis")
            axes_are_valid = (
                isinstance(checks, list)
                and len(checks) == 2
                and {check.get("axis") for check in checks if isinstance(check, dict)} == {1, 2}
            )
            if (
                isinstance(verdict, dict)
                and axes_are_valid
                and recomputed_verdict.get("safety_data_passed") is True
                and self._rate_has_error_free_drive_readbacks(recomputed_verdict)
            ):
                qualified_rates.append(rate)
                summary_digests[str(rate)] = actual_digest

        if not qualified_rates:
            raise SweepRuntimeError(
                "qualification archive contains no checksummed rate with safe, complete motion evidence"
            )
        return {
            "source_session_id": canonical_id,
            "source_manifest_sha256": manifest_digest,
            "qualified_rates_hz": qualified_rates,
            "selected_rate_hz": max(qualified_rates),
            "summary_sha256_by_rate": summary_digests,
        }

    def _load_resumable_prefix(self, session_id: str) -> dict[str, Any]:
        try:
            canonical_id = str(uuid.UUID(session_id))
        except (ValueError, TypeError, AttributeError) as exc:
            raise ValueError("resume_session_id must be a canonical UUID") from exc
        if canonical_id != session_id:
            raise ValueError("resume_session_id must be a canonical UUID")

        directory = self.find_session_dir(canonical_id)
        manifest_path = directory / "manifest.json"
        checksum_path = directory / "manifest.sha256"
        if any(path.is_symlink() or not path.is_file() for path in (manifest_path, checksum_path)):
            raise SweepRuntimeError("resume archive manifest is unavailable or unsafe")
        manifest_bytes = manifest_path.read_bytes()
        manifest_digest = hashlib.sha256(manifest_bytes).hexdigest()
        if checksum_path.read_text(encoding="ascii") != f"{manifest_digest}  manifest.json\n":
            raise SweepRuntimeError("resume archive manifest checksum does not match")
        try:
            manifest = json.loads(manifest_bytes.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise SweepRuntimeError("resume archive manifest is invalid") from exc
        if (
            not isinstance(manifest, dict)
            or manifest.get("schema") != "pan-tilt-gimbal.motion-speed-ladder.archive.v1"
            or manifest.get("session_id") != canonical_id
            or manifest.get("state") not in {"failed", "cancelled"}
            or manifest.get("control_owner_retained") is not False
        ):
            raise SweepRuntimeError("resume source must be a finalized, safely released failed or cancelled session")

        seed = manifest.get("seed")
        rate_hz = manifest.get("selected_update_rate_hz")
        qualification_id = manifest.get("qualification_session_id")
        if (
            isinstance(seed, bool)
            or not isinstance(seed, int)
            or not 0 <= seed <= 2**31 - 1
            or rate_hz not in UPDATE_RATE_CANDIDATES_HZ
            or not isinstance(qualification_id, str)
        ):
            raise SweepRuntimeError("resume source is missing its seed, qualified rate, or qualification session")

        files = manifest.get("files")
        if not isinstance(files, list):
            raise SweepRuntimeError("resume source has no file manifest")
        def index_files(items: list[Any]) -> dict[str, list[dict[str, Any]]]:
            indexed: dict[str, list[dict[str, Any]]] = {}
            for item in items:
                if isinstance(item, dict) and isinstance(item.get("path"), str):
                    indexed.setdefault(item["path"], []).append(item)
            return indexed

        archive_sources: list[tuple[str, dict[str, list[dict[str, Any]]]]] = [
            (canonical_id, index_files(files))
        ]
        verified: dict[tuple[str, str], Path] = {}
        verified_source: dict[str, str] = {}

        def verified_in_archive(
            archive_id: str,
            indexed_files: dict[str, list[dict[str, Any]]],
            relative_path: str,
        ) -> Path | None:
            cache_key = (archive_id, relative_path)
            if cache_key in verified:
                return verified[cache_key]
            matches = indexed_files.get(relative_path, [])
            if len(matches) != 1:
                return None
            item = matches[0]
            try:
                artifact = self.artifact_path(archive_id, relative_path)
                valid = (
                    not artifact.is_symlink()
                    and artifact.is_file()
                    and item.get("bytes") == artifact.stat().st_size
                    and isinstance(item.get("sha256"), str)
                    and sha256_file(artifact) == item["sha256"]
                )
            except (FileNotFoundError, OSError, ValueError):
                return None
            if not valid:
                return None
            verified[cache_key] = artifact
            return artifact

        def verified_file(relative_path: str) -> Path | None:
            for archive_id, indexed_files in archive_sources:
                artifact = verified_in_archive(archive_id, indexed_files, relative_path)
                if artifact is not None:
                    verified_source[relative_path] = archive_id
                    return artifact
            return None

        plan_path = verified_file("plan.json")
        events_path = verified_file("events.jsonl")
        session_path = verified_file("session.json")
        if plan_path is None or events_path is None or session_path is None:
            raise SweepRuntimeError("resume source session, plan, or event evidence is missing or has a checksum mismatch")
        try:
            source_session = json.loads(session_path.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise SweepRuntimeError("resume source session metadata is invalid") from exc
        if (
            not isinstance(source_session, dict)
            or source_session.get("session_id") != canonical_id
            or source_session.get("seed") != seed
            or source_session.get("qualification_session_id") != qualification_id
            or source_session.get("video_recording") is not False
        ):
            raise SweepRuntimeError("resume source session must identify itself and confirm recording was disabled")
        try:
            source_plan = json.loads(plan_path.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise SweepRuntimeError("resume source plan is invalid") from exc
        if (
            not isinstance(source_plan, dict)
            or source_plan.get("schema") != "pan-tilt-gimbal.motion-speed-ladder.plan.v1"
            or source_plan.get("session_id") != canonical_id
            or source_plan.get("seed") != seed
        ):
            raise SweepRuntimeError("resume source plan identity does not match its archive")
        if (
            source_plan.get("experiment_mode", "full_ladder") != "full_ladder"
            or source_plan.get("screening_plan") is not None
        ):
            raise SweepRuntimeError("cap-screening sessions cannot be resumed as a full speed ladder")

        # Resumed archives intentionally reference earlier immutable evidence
        # instead of duplicating large JSONL files. Follow the checksummed
        # session lineage so a later resume can still reuse the full safe
        # prefix without rerunning already-completed groups.
        lineage_session = source_session
        visited_ids = {canonical_id}
        for _ in range(16):
            parent_id = lineage_session.get("resumed_from_session_id")
            if parent_id is None:
                break
            try:
                canonical_parent_id = str(uuid.UUID(parent_id))
            except (ValueError, TypeError, AttributeError):
                break
            if canonical_parent_id != parent_id or canonical_parent_id in visited_ids:
                break
            try:
                parent_dir = self.find_session_dir(canonical_parent_id)
                parent_manifest_path = parent_dir / "manifest.json"
                parent_checksum_path = parent_dir / "manifest.sha256"
                if any(
                    path.is_symlink() or not path.is_file()
                    for path in (parent_manifest_path, parent_checksum_path)
                ):
                    break
                parent_manifest_bytes = parent_manifest_path.read_bytes()
                parent_manifest_digest = hashlib.sha256(parent_manifest_bytes).hexdigest()
                if parent_checksum_path.read_text(encoding="ascii") != (
                    f"{parent_manifest_digest}  manifest.json\n"
                ):
                    break
                parent_manifest = json.loads(parent_manifest_bytes.decode("utf-8"))
                if (
                    not isinstance(parent_manifest, dict)
                    or parent_manifest.get("schema") != "pan-tilt-gimbal.motion-speed-ladder.archive.v1"
                    or parent_manifest.get("session_id") != canonical_parent_id
                    or parent_manifest.get("state") not in {"failed", "cancelled"}
                    or parent_manifest.get("control_owner_retained") is not False
                    or parent_manifest.get("seed") != seed
                    or parent_manifest.get("selected_update_rate_hz") != rate_hz
                    or parent_manifest.get("qualification_session_id") != qualification_id
                    or not isinstance(parent_manifest.get("files"), list)
                ):
                    break
                parent_index = index_files(parent_manifest["files"])
                parent_session_path = verified_in_archive(
                    canonical_parent_id,
                    parent_index,
                    "session.json",
                )
                if parent_session_path is None:
                    break
                parent_session = json.loads(parent_session_path.read_text(encoding="utf-8"))
                if (
                    not isinstance(parent_session, dict)
                    or parent_session.get("session_id") != canonical_parent_id
                    or parent_session.get("seed") != seed
                    or parent_session.get("qualification_session_id") != qualification_id
                    or parent_session.get("video_recording") is not False
                ):
                    break
            except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValueError):
                break
            archive_sources.append((canonical_parent_id, parent_index))
            visited_ids.add(canonical_parent_id)
            lineage_session = parent_session

        source_references: dict[int, int] | None = None
        for event in _read_jsonl_objects(events_path):
            if event.get("event") != "holding_torque_restored_for_group":
                continue
            details = event.get("details")
            references = details.get("references") if isinstance(details, dict) else None
            if not isinstance(references, dict):
                continue
            candidate: dict[int, int] = {}
            for axis in (1, 2):
                raw = references.get(str(axis), {}).get("reference_coordinate_counts")
                if isinstance(raw, int) and not isinstance(raw, bool):
                    candidate[axis] = raw
            if set(candidate) == {1, 2}:
                source_references = candidate
                break
        if source_references is None:
            raise SweepRuntimeError("resume source has no complete initial position-reference evidence")

        recorded_group_order = source_plan.get("group_execution_order")
        legacy_group_order = [
            f"axis-{axis}-{cap}dps"
            for cap in SPEED_CAP_LADDER_DPS
            for axis in (1, 2)
        ] + ["dual-axis-960dps"]
        expected_group_order = [
            group_id for _, _, group_id in SPEED_CAP_GROUP_ORDER
        ] + ["dual-axis-960dps"]
        if recorded_group_order is None:
            # Archives created before the axis-major schedule used cap-major
            # order; keep their existing safe prefix resumable.
            ordered_groups = legacy_group_order
        elif recorded_group_order == expected_group_order:
            ordered_groups = expected_group_order
        else:
            raise SweepRuntimeError("resume source contains an unsupported group execution order")

        reused_group_ids: list[str] = []
        reused_group_source_session_ids: dict[str, str] = {}
        last_group_result: dict[str, Any] | None = None
        configured_axes = self.motion_snapshot().get("axes", {})
        for group_id in ordered_groups:
            prefix = f"groups/{group_id}/"
            required = (
                "summary.json",
                "commands.jsonl",
                "drive-speed-readbacks.jsonl",
                "encoder-readbacks.jsonl",
                "imu.jsonl",
            )
            artifact_paths = {name: verified_file(prefix + name) for name in required}
            if any(path is None for path in artifact_paths.values()):
                break
            group_source_ids = {
                verified_source[prefix + name]
                for name in required
                if prefix + name in verified_source
            }
            if len(group_source_ids) != 1:
                break
            assert all(path is not None for path in artifact_paths.values())
            group_files = {name: path for name, path in artifact_paths.items() if path is not None}
            try:
                summary = json.loads(group_files["summary.json"].read_text(encoding="utf-8"))
                command_rows = _read_jsonl_objects(group_files["commands.jsonl"])
                speed_rows = _read_jsonl_objects(group_files["drive-speed-readbacks.jsonl"])
                encoder_rows = _read_jsonl_objects(group_files["encoder-readbacks.jsonl"])
                _read_jsonl_objects(group_files["imu.jsonl"])
            except (OSError, UnicodeDecodeError, json.JSONDecodeError, SweepRuntimeError):
                break
            if not isinstance(summary, dict) or summary.get("error") is not None:
                break
            expected_axis = int(group_id.split("-")[1]) if group_id.startswith("axis-") else 0
            expected_cap = (
                int(group_id.split("-")[2].removesuffix("dps"))
                if expected_axis
                else SPEED_CAP_LADDER_DPS[-1]
            )
            if (
                summary.get("schema") != "pan-tilt-gimbal.motion-speed-ladder.group.v1"
                or summary.get("group_id") != group_id
                or summary.get("stage") != ("speed_cap_ladder" if expected_axis else "dual_axis_sync")
                or summary.get("axis", 0) != expected_axis
                or summary.get("velocity_cap_dps") != expected_cap
            ):
                break
            if expected_axis and expected_cap >= 30:
                bounds_by_axis = source_plan.get("bounds_degrees")
                raw_bounds = (
                    bounds_by_axis.get(str(expected_axis))
                    if isinstance(bounds_by_axis, dict)
                    else None
                )
                if (
                    not isinstance(raw_bounds, list)
                    or len(raw_bounds) != 2
                    or any(
                        isinstance(value, bool)
                        or not isinstance(value, (int, float))
                        or not math.isfinite(float(value))
                        for value in raw_bounds
                    )
                ):
                    break
                if not self._archived_canary_matches_current(
                    expected_axis,
                    expected_cap,
                    (float(raw_bounds[0]), float(raw_bounds[1])),
                    summary.get("preflight_canary"),
                ):
                    break
            metrics = summary.get("metrics")
            axis_metrics = metrics.get("axes") if isinstance(metrics, dict) else None
            if not isinstance(axis_metrics, dict):
                break
            checked_axes = (expected_axis,) if expected_axis else (1, 2)
            safe = True
            for axis in checked_axes:
                data = axis_metrics.get(str(axis))
                if not isinstance(data, dict):
                    safe = False
                    break
                configured = configured_axes.get(str(axis), {})
                motor_subdivision = data.get("motor_subdivision")
                try:
                    configured_scale = motion_speed_ladder_f5_command_scale(
                        axis,
                        expected_cap,
                        motor_subdivision,
                    )
                except ValueError:
                    safe = False
                    break
                recorded_scale = data.get("f5_speed_command_scale")
                scale_is_valid = (
                    isinstance(configured_scale, (int, float))
                    and not isinstance(configured_scale, bool)
                    and math.isfinite(float(configured_scale))
                )
                if not scale_is_valid:
                    safe = False
                    break
                if isinstance(recorded_scale, (int, float)) and not isinstance(recorded_scale, bool):
                    same_f5_profile = (
                        math.isfinite(float(recorded_scale))
                        and abs(float(configured_scale) - float(recorded_scale)) <= 1e-9
                    )
                else:
                    # Early archives omitted the scale from group metrics. In
                    # those, require the recorded integer F5 limit to exactly
                    # match what today's profile would have commanded.
                    recorded_field = data.get("f5_speed_limit_rpm")
                    gear_ratio = configured.get("gear_reduction_ratio_motor_rev_per_platform_rev")
                    same_f5_profile = (
                        isinstance(recorded_field, int)
                        and not isinstance(recorded_field, bool)
                        and isinstance(motor_subdivision, int)
                        and not isinstance(motor_subdivision, bool)
                        and isinstance(gear_ratio, (int, float))
                        and not isinstance(gear_ratio, bool)
                        and math.isfinite(float(gear_ratio))
                        and recorded_field == math.floor(
                            expected_cap
                            * float(gear_ratio)
                            * motor_subdivision
                            / (6.0 * F5_SPEED_PARAMETER_BASE_SUBDIVISION)
                            * float(configured_scale)
                            + 1e-9
                        )
                    )
                if not same_f5_profile:
                    safe = False
                    break
                axis_speed_rows = [row for row in speed_rows if row.get("axis") == axis]
                valid_speeds = [
                    abs(float(row["velocity_degrees_per_second"]))
                    for row in axis_speed_rows
                    if row.get("status") != "read_error"
                    and isinstance(row.get("velocity_degrees_per_second"), (int, float))
                    and not isinstance(row.get("velocity_degrees_per_second"), bool)
                    and math.isfinite(float(row["velocity_degrees_per_second"]))
                ]
                if (
                    not valid_speeds
                    or max(valid_speeds) > expected_cap + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                    or not isinstance(data.get("drive_readback_peak_velocity_dps"), (int, float))
                    or isinstance(data.get("drive_readback_peak_velocity_dps"), bool)
                    or not math.isfinite(float(data["drive_readback_peak_velocity_dps"]))
                    or abs(float(data["drive_readback_peak_velocity_dps"]) - max(valid_speeds)) > 1e-9
                ):
                    safe = False
                    break
                axis_commands = [
                    row for row in command_rows
                    if row.get("axis") == axis and row.get("sequence") is not None and row.get("hold") is not True
                ]
                endpoint_metrics = self._encoder_endpoint_metrics(
                    axis_commands,
                    [row for row in encoder_rows if row.get("axis") == axis],
                )
                if (
                    data.get("f5_command_count") != len(axis_commands)
                    or not endpoint_metrics["encoder_endpoint_coverage_complete"]
                    or endpoint_metrics["encoder_endpoint_error_degrees"] is None
                    or endpoint_metrics["encoder_endpoint_error_degrees"] > 0.20
                ):
                    safe = False
                    break
                data.update(endpoint_metrics)
                data["drive_speed_readback_count"] = len(valid_speeds)
            if not safe:
                break
            verdict = self._rate_verdict(summary, int(rate_hz))
            if verdict.get("safety_data_passed") is not True:
                break
            reused_group_ids.append(group_id)
            reused_group_source_session_ids[group_id] = next(iter(group_source_ids))
            last_group_result = {
                "group_id": group_id,
                "label": summary.get("label"),
                "passed": verdict["passed"],
                "timing_quality_passed": verdict["timing_quality_passed"],
                "safety_data_passed": verdict["safety_data_passed"],
                "rate_verdict": verdict,
                "metrics": metrics,
                "velocity_cap_dps": expected_cap,
                "axis": expected_axis or None,
            }

        if not reused_group_ids:
            raise SweepRuntimeError("resume source contains no contiguous checksummed group with safe motion data")
        return {
            "source_session_id": canonical_id,
            "source_manifest_sha256": manifest_digest,
            "source_plan": source_plan,
            "source_references": source_references,
            "seed": seed,
            "qualification_session_id": qualification_id,
            "selected_update_rate_hz": int(rate_hz),
            "reused_group_ids": reused_group_ids,
            "reused_group_source_session_ids": reused_group_source_session_ids,
            "last_group_result": last_group_result,
        }

    def cancel(self) -> dict[str, Any]:
        with self._lock:
            if self._state not in {"preflight", "qualifying_update_rate", "running"}:
                return self.snapshot()
            self._cancel.set()
            self._state = "cancelling"
            try:
                self._append_event("cancel_requested", {})
            except (OSError, ValueError):
                # Cancellation must still reach the motion loop if the event
                # volume has a write failure.
                pass
            return self.snapshot()

    def close(self, timeout: float = 5.0) -> None:
        self.cancel()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout)

    def find_session_dir(self, session_id: str) -> Path:
        try:
            canonical_id = str(uuid.UUID(session_id))
        except (ValueError, TypeError, AttributeError) as exc:
            raise ValueError("session_id must be a UUID") from exc
        if canonical_id != session_id:
            raise ValueError("session_id must be a canonical UUID")
        matches = list(self.experiment_root.glob(f"motion-speed-ladder-*-{canonical_id}"))
        if len(matches) != 1 or matches[0].is_symlink():
            raise FileNotFoundError("motion speed-ladder session was not found")
        resolved_root = self.experiment_root.resolve(strict=True)
        resolved = matches[0].resolve(strict=True)
        if resolved.parent != resolved_root or not resolved.is_dir():
            raise FileNotFoundError("motion speed-ladder session path is unsafe")
        return resolved

    def read_manifest(self, session_id: str | None = None) -> dict[str, Any]:
        selected_id = session_id or self.snapshot().get("session_id")
        if not isinstance(selected_id, str):
            raise FileNotFoundError("no motion speed-ladder session is available")
        directory = self.find_session_dir(selected_id)
        manifest_path = directory / "manifest.json"
        if not manifest_path.is_file() or manifest_path.is_symlink():
            raise FileNotFoundError("session manifest is not finalized yet")
        return json.loads(manifest_path.read_text(encoding="utf-8"))

    def artifact_path(self, session_id: str, relative_path: str) -> Path:
        if not isinstance(relative_path, str) or not relative_path or "\\" in relative_path:
            raise ValueError("artifact path must be a non-empty relative POSIX path")
        rel = PurePosixPath(relative_path)
        if rel.is_absolute() or any(part in {"", ".", ".."} for part in rel.parts):
            raise ValueError("artifact path must stay within its session")
        directory = self.find_session_dir(session_id)
        manifest_path = directory / "manifest.json"
        if not manifest_path.is_file() or manifest_path.is_symlink():
            raise FileNotFoundError("session manifest is not finalized yet")
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        allowed = {
            item.get("path")
            for item in manifest.get("files", [])
            if isinstance(item, dict)
        }
        if relative_path not in allowed and relative_path not in {
            "manifest.json",
            "manifest.sha256",
            "SHA256SUMS",
        }:
            raise FileNotFoundError("artifact is not listed in the session manifest")
        candidate = directory.joinpath(*rel.parts)
        try:
            info = candidate.lstat()
        except OSError as exc:
            raise FileNotFoundError("session artifact is not a regular file") from exc
        if candidate.is_symlink() or not stat.S_ISREG(info.st_mode):
            raise FileNotFoundError("session artifact is not a regular file")
        if info.st_nlink != 1:
            raise FileNotFoundError("hard-linked session artifacts are not allowed")
        resolved = candidate.resolve(strict=True)
        if resolved.parent != directory and directory not in resolved.parents:
            raise FileNotFoundError("artifact path escaped its session")
        return resolved

    def _append_event(self, event: str, details: dict[str, Any]) -> None:
        with self._events_lock:
            if self._events is None:
                return
            self._events.write(json.dumps({
                "timestamp_utc": _utc_now(),
                "monotonic": round(time.monotonic(), 6),
                "event": event,
                "details": details,
            }, ensure_ascii=False, sort_keys=True, allow_nan=False) + "\n")
            self._events.flush()

    def _run_session(self) -> None:
        session_id = self._session_id
        session_dir = self._session_dir
        seed = self._seed
        assert session_id and session_dir is not None and seed is not None
        start_monotonic = time.monotonic()
        final_state = "failed"
        failure: str | None = None
        initial_rate = 100
        initial_velocity_caps: dict[int, float] | None = None
        initial_command_scales: dict[int, float] | None = None
        references_captured = False
        hardware_preflight_passed = False
        safe_to_release_owner = True
        try:
            state = self.preflight()
            self._validate_preflight(state)
            hardware_preflight_passed = True
            before_motion = self.motion_snapshot()
            initial_rate = int(before_motion["requested_update_rate_hz"])
            before_axes = before_motion.get("axes")
            if not isinstance(before_axes, dict):
                raise SweepRuntimeError("position-control axis state is unavailable before the experiment")
            initial_velocity_caps = {}
            initial_command_scales = {}
            for axis in (1, 2):
                axis_state = before_axes.get(str(axis))
                if not isinstance(axis_state, dict):
                    raise SweepRuntimeError(f"axis {axis} state is unavailable before the experiment")
                velocity_cap = axis_state.get("max_velocity_degrees_per_second")
                command_scale = axis_state.get("f5_speed_command_scale")
                if (
                    isinstance(velocity_cap, bool)
                    or not isinstance(velocity_cap, (int, float))
                    or not math.isfinite(float(velocity_cap))
                    or float(velocity_cap) <= 0.0
                    or isinstance(command_scale, bool)
                    or not isinstance(command_scale, (int, float))
                    or not math.isfinite(float(command_scale))
                    or float(command_scale) <= 0.0
                ):
                    raise SweepRuntimeError(f"axis {axis} initial speed-cap profile cannot be restored")
                initial_velocity_caps[axis] = float(velocity_cap)
                initial_command_scales[axis] = float(command_scale)
            if self._screening_plan is not None:
                screen_axis = int(self._screening_plan["axis"])
                self._screening_travel_requirements(
                    self._screening_plan,
                    before_axes.get(str(screen_axis)),
                )
            if self._cancel.is_set():
                raise SweepRuntimeError("cancelled before position references were captured")
            remaining_group_ids = [
                group_id for _, _, group_id in SPEED_CAP_GROUP_ORDER
            ] + ["dual-axis-960dps"]
            first_pending_group = next(
                (group_id for group_id in remaining_group_ids if group_id not in self._reused_group_ids),
                "dual-axis-960dps",
            )
            first_group_id = (
                f"screen-axis-{self._screening_plan['axis']}-{int(self._screening_plan['velocity_cap_dps'])}dps"
                if self._screening_plan is not None
                else (
                    f"update-rate-{UPDATE_RATE_CANDIDATES_HZ[0]}hz"
                    if self._reused_qualification is None
                    else first_pending_group
                )
            )
            captured = self._restore_drive_torque_for_group(session_id, first_group_id)
            references_captured = True
            bounds = self._motion_bounds(captured)
            if self._screening_plan is not None:
                screening_axis = int(self._screening_plan["axis"])
                bounds[screening_axis] = self._screening_axis_bounds(
                    screening_axis,
                    captured[screening_axis],
                )
            resume_offsets: dict[int, float] = {}
            if self._screening_plan is not None:
                plans = {
                    1: {"targets": [], "waypoints": []},
                    2: {"targets": [], "waypoints": []},
                    "synchronized_waypoints": [],
                }
            elif self._resume_context is None:
                plans = self._build_targets(seed, bounds)
            else:
                plans, resume_offsets = self._resume_plans(captured, bounds)
                with self._lock:
                    self._groups_finished = len(self._reused_group_ids)
                    self._last_group_result = self._resume_context["last_group_result"]
                self._append_event("resume_safe_prefix_reused", {
                    "source_session_id": self._resume_context["source_session_id"],
                    "source_manifest_sha256": self._resume_context["source_manifest_sha256"],
                    "reused_group_ids": self._reused_group_ids,
                    "reused_group_source_session_ids": self._resume_context[
                        "reused_group_source_session_ids"
                    ],
                    "reference_adjustments_degrees": {
                        str(axis): value for axis, value in resume_offsets.items()
                    },
                })
            plan_payload = {
                "schema": "pan-tilt-gimbal.motion-speed-ladder.plan.v1",
                "session_id": session_id,
                "seed": seed,
                "created_at_utc": _utc_now(),
                "experiment_mode": "cap_screening" if self._screening_plan is not None else "full_ladder",
                "screening_plan": self._screening_plan,
                "qualification_session_id": self._qualification_session_id,
                "reused_qualification": self._reused_qualification,
                "resumed_from_session_id": (
                    None if self._resume_context is None else self._resume_context["source_session_id"]
                ),
                "resume_source_manifest_sha256": (
                    None if self._resume_context is None else self._resume_context["source_manifest_sha256"]
                ),
                "reused_group_ids": self._reused_group_ids,
                "reused_group_source_session_ids": (
                    {}
                    if self._resume_context is None
                    else self._resume_context["reused_group_source_session_ids"]
                ),
                "reference_adjustments_degrees": {
                    str(axis): value for axis, value in resume_offsets.items()
                },
                "holding_torque_policy": "release-between-completed-groups-and-after-session",
                "group_execution_order": (
                    [f"screen-axis-{self._screening_plan['axis']}-{int(self._screening_plan['velocity_cap_dps'])}dps"]
                    if self._screening_plan is not None
                    else remaining_group_ids
                ),
                "waypoint_ordering_policy": WAYPOINT_ORDERING_POLICY,
                "bounds_degrees": {str(axis): list(bounds[axis]) for axis in (1, 2)},
                "cap_canary_profile": None if self._screening_plan is not None else CAP_CANARY_PROFILE,
                "f5_speed_command_policy_by_axis": {
                    str(axis): self._screening_f5_policy_label(axis)
                    for axis in (1, 2)
                },
                "f5_speed_command_scale_by_cap_dps_by_axis": {
                    str(axis): {
                        str(cap): self._screening_f5_command_scale(
                            axis,
                            float(cap),
                            int(
                                captured[axis].get("motor_subdivision")
                                or F5_SPEED_PARAMETER_BASE_SUBDIVISION
                            ),
                        )
                        for cap in SPEED_CAP_LADDER_DPS
                    }
                    for axis in (1, 2)
                },
                "panel_default_f5_speed_command_scale_by_axis": {
                    str(axis): captured[axis].get("f5_speed_command_scale")
                    for axis in (1, 2)
                },
                "targets_by_axis": {str(axis): plans[axis]["targets"] for axis in (1, 2)},
                "continuous_waypoints_by_axis": {
                    str(axis): plans[axis]["waypoints"] for axis in (1, 2)
                },
                "synchronized_waypoints": plans["synchronized_waypoints"],
            }
            _write_new_json(session_dir / "plan.json", plan_payload)
            if self._screening_plan is not None:
                self._set_state("running")
                self._run_cap_screening(
                    session_id,
                    captured,
                    rate_hz=int(self._screening_plan["update_rate_hz"]),
                )
                final_state = "completed"
                return
            self.set_velocity_caps(session_id, {1: 15.0, 2: 15.0})
            rate_results = []
            safe_data_rates = []
            qualification = self._reused_qualification
            if qualification is None:
                self._set_state("qualifying_update_rate")
                for rate in UPDATE_RATE_CANDIDATES_HZ:
                    if self._cancel.is_set():
                        raise SweepRuntimeError("cancelled during update-rate qualification")
                    group_id = f"update-rate-{rate}hz"
                    if not references_captured:
                        self._restore_drive_torque_for_group(session_id, group_id)
                        references_captured = True
                    self._check_runtime_interlocks()
                    self.set_update_rate(session_id, rate)
                    group = self._run_group(
                        group_id=group_id,
                        label=f"{rate} Hz update-rate qualification",
                        run_dir=session_dir / "groups" / group_id,
                        moves=[
                            ("target", 1, UPDATE_RATE_BENCHMARK_EXCURSION_DEGREES),
                            ("target", 1, 0.0),
                            ("target", 2, UPDATE_RATE_BENCHMARK_EXCURSION_DEGREES),
                            ("target", 2, 0.0),
                        ],
                        rate_hz=rate,
                        extra={
                            "stage": "update_rate_qualification",
                            "live_safety_cap_dps": (
                                MINIMUM_LIVE_SAFETY_CAP_DPS
                                + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                            ),
                        },
                    )
                    verdict = self._rate_verdict(group, rate)
                    group["rate_verdict"] = verdict
                    _write_new_json(group["run_dir"] / "summary.json", self._summary_for_archive(group))
                    rate_results.append({"requested_rate_hz": rate, **verdict})
                    self._group_finished(group)
                    self._record_group_gate_outcome(
                        group,
                        phase="update_rate_qualification",
                        has_following_group=rate != UPDATE_RATE_CANDIDATES_HZ[-1],
                    )
                    # Timing misses are measured output, not an abort gate.
                    # Keep moving toward the highest requested refresh rate
                    # while safety and CAN speed readbacks remain verifiable.
                    if (
                        verdict.get("safety_data_passed") is True
                        and self._rate_has_error_free_drive_readbacks(verdict)
                    ):
                        safe_data_rates.append(rate)
                    if rate != UPDATE_RATE_CANDIDATES_HZ[-1]:
                        next_rate = UPDATE_RATE_CANDIDATES_HZ[UPDATE_RATE_CANDIDATES_HZ.index(rate) + 1]
                        next_group_id = f"update-rate-{next_rate}hz"
                    else:
                        next_group_id = f"axis-1-{SPEED_CAP_LADDER_DPS[0]}dps"
                    self._release_drive_torque_between_groups(
                        session_id,
                        completed_group_id=group_id,
                        next_group_id=next_group_id,
                    )
                    references_captured = False
                if not safe_data_rates:
                    raise SweepRuntimeError(
                        "none of the "
                        + "/".join(str(rate) for rate in UPDATE_RATE_CANDIDATES_HZ)
                        + " Hz rates produced error-free safety/data-complete motion evidence"
                    )
                selected_rate = max(safe_data_rates)
                selection_evidence = {
                    "results": rate_results,
                    "selection_policy": "highest_rate_with_error_free_safe_complete_motion_evidence",
                    "timing_quality_is_reported_not_used_as_selection_gate": True,
                }
            else:
                selected_rate = int(qualification["selected_rate_hz"])
                selection_evidence = {
                    "qualification_session_id": qualification["source_session_id"],
                    "qualification_manifest_sha256": qualification["source_manifest_sha256"],
                    "qualified_rates_hz": qualification["qualified_rates_hz"],
                    "summary_sha256_by_rate": qualification["summary_sha256_by_rate"],
                    "reused_qualification": True,
                }
            with self._lock:
                self._selected_update_rate_hz = selected_rate
            self.set_update_rate(session_id, selected_rate)
            self._append_event("update_rate_selected", {
                "selected_rate_hz": selected_rate,
                **selection_evidence,
            })

            self._set_state("running")
            if not references_captured:
                self._restore_drive_torque_for_group(
                    session_id,
                    f"axis-1-{SPEED_CAP_LADDER_DPS[0]}dps",
                )
                references_captured = True
            self._check_runtime_interlocks()
            self.set_velocity_caps(session_id, {1: 15.0, 2: 15.0})
            for group_index, (axis, cap, group_id) in enumerate(SPEED_CAP_GROUP_ORDER):
                if self._cancel.is_set():
                    raise SweepRuntimeError("cancelled before the next speed-cap rung")
                if group_id in self._reused_group_ids:
                    continue
                if not references_captured:
                    self._restore_drive_torque_for_group(session_id, group_id)
                    references_captured = True
                self._check_runtime_interlocks()
                planner_cap = self._planner_velocity_cap_dps(axis, cap)
                caps_by_axis = {1: float(cap), 2: float(cap)}
                caps_by_axis[axis] = planner_cap
                self.set_velocity_caps(session_id, caps_by_axis)
                values = plans[axis]["targets"]
                canary_moves = self._cap_canary_moves(axis, cap, bounds[axis])
                moves: list[tuple[str, int, Any]] = list(canary_moves)
                for target in values:
                    moves.extend((("target", axis, target), ("target", axis, 0.0)))
                moves.append(("waypoints", axis, plans[axis]["waypoints"]))
                move_stages = (
                    ["preflight_canary"] * len(canary_moves)
                    + ["random_target"] * (2 * len(values))
                    + ["continuous_waypoints"]
                )
                group = self._run_group(
                    group_id=group_id,
                    label=f"{'Pan' if axis == 1 else 'Tilt'} at {cap} degrees/second cap",
                    run_dir=session_dir / "groups" / group_id,
                    moves=moves,
                    move_stages=move_stages,
                    rate_hz=selected_rate,
                    extra={
                        "stage": "speed_cap_ladder",
                        "axis": axis,
                        "velocity_cap_dps": cap,
                        "planner_velocity_cap_dps": planner_cap,
                        # Each rung is also the live speed ceiling. Do not
                        # borrow headroom from a later, faster ladder rung:
                        # e.g. 16.5 dps is an overspeed at the 15 dps rung.
                        "live_safety_cap_dps": (
                            float(cap) + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                        ),
                        "preflight_canary": {
                            "enabled": bool(canary_moves),
                            "profile": CAP_CANARY_PROFILE if canary_moves else None,
                            "targets_degrees": [target for _, _, target in canary_moves],
                            "purpose": "check both directions before the full group" if canary_moves else None,
                        },
                        "random_target_count": len(values),
                        "continuous_waypoint_count": CONTINUOUS_WAYPOINT_COUNT,
                    },
                )
                group["rate_verdict"] = self._rate_verdict(group, selected_rate)
                _write_new_json(group["run_dir"] / "summary.json", self._summary_for_archive(group))
                self._group_finished(group)
                self._record_group_gate_outcome(
                    group,
                    phase="speed_cap_ladder",
                    has_following_group=True,
                )
                next_group_id = (
                    SPEED_CAP_GROUP_ORDER[group_index + 1][2]
                    if group_index + 1 < len(SPEED_CAP_GROUP_ORDER)
                    else "dual-axis-960dps"
                )
                self._release_drive_torque_between_groups(
                    session_id,
                    completed_group_id=group_id,
                    next_group_id=next_group_id,
                )
                references_captured = False

            cap = SPEED_CAP_LADDER_DPS[-1]
            if "dual-axis-960dps" in self._reused_group_ids:
                final_state = "completed"
                return
            if not references_captured:
                self._restore_drive_torque_for_group(session_id, "dual-axis-960dps")
                references_captured = True
            self._check_runtime_interlocks()
            self.set_velocity_caps(session_id, {1: float(cap), 2: float(cap)})
            sync_group = self._run_group(
                group_id="dual-axis-960dps",
                label="dual-axis synchronized route at 960 degrees/second cap",
                run_dir=session_dir / "groups" / "dual-axis-960dps",
                moves=[("waypoints", 0, plans["synchronized_waypoints"])],
                rate_hz=selected_rate,
                extra={
                    "stage": "dual_axis_sync",
                    "velocity_cap_dps": cap,
                    "waypoint_count": CONTINUOUS_WAYPOINT_COUNT,
                },
            )
            sync_group["rate_verdict"] = self._rate_verdict(sync_group, selected_rate)
            _write_new_json(sync_group["run_dir"] / "summary.json", self._summary_for_archive(sync_group))
            self._group_finished(sync_group)
            self._record_group_gate_outcome(
                sync_group,
                phase="dual_axis_sync",
                has_following_group=False,
            )
            final_state = "completed"
        except _Cancelled:
            final_state = "cancelled"
        except Exception as exc:  # noqa: BLE001
            failure = f"{type(exc).__name__}: {exc}"
            final_state = "cancelled" if self._cancel.is_set() else "failed"
            self._append_event("session_failed_or_cancelled", {"state": final_state, "error": failure})
        finally:
            with self._lock:
                self._state = "finalizing"
            try:
                self._append_event("state_changed", {"state": "finalizing"})
            except (OSError, ValueError) as exc:
                failure = self._append_failure(
                    failure,
                    f"finalizing event could not be written: {type(exc).__name__}: {exc}",
                )
                final_state = "failed"
            try:
                faulted_axes = self._faulted_axes()
                if faulted_axes:
                    emergency = self.emergency_stop(session_id)
                    self._append_event("emergency_stop_after_motion_fault", {
                        "faulted_axes": faulted_axes,
                        "result": emergency,
                    })
                    safe_to_release_owner = emergency.get("all_axes_stopped") is True
                elif self._any_motion_active():
                    stopped = self._stop_and_wait(session_id)
                    if not stopped:
                        emergency = self.emergency_stop(session_id)
                        self._append_event("emergency_stop_after_motion_timeout", emergency)
                        safe_to_release_owner = emergency.get("all_axes_stopped") is True
                if safe_to_release_owner:
                    references_by_axis: dict[int, bool] = {}
                    all_references_captured = references_captured
                    if hardware_preflight_passed:
                        try:
                            previous_reference_flag = references_captured
                            motion = self.motion_snapshot()
                            axes = motion.get("axes", {})
                            references_by_axis = {
                                axis: axes.get(str(axis), {}).get("reference_captured") is True
                                for axis in (1, 2)
                            }
                            references_captured = any(references_by_axis.values())
                            all_references_captured = all(references_by_axis.values())
                            self._append_event("position_reference_state_refreshed_during_cleanup", {
                                "captured_by_axis": {
                                    str(axis): captured
                                    for axis, captured in references_by_axis.items()
                                },
                                "previous_runtime_flag": previous_reference_flag,
                            })
                            if not references_captured:
                                actual_caps = {
                                    str(axis): axes.get(str(axis), {}).get(
                                        "max_velocity_degrees_per_second"
                                    )
                                    for axis in (1, 2)
                                }
                                actual_scales = {
                                    str(axis): axes.get(str(axis), {}).get("f5_speed_command_scale")
                                    for axis in (1, 2)
                                }
                                mismatches = []
                                profile_baseline_available = (
                                    initial_velocity_caps is not None
                                    and initial_command_scales is not None
                                )
                                if profile_baseline_available:
                                    assert initial_velocity_caps is not None
                                    assert initial_command_scales is not None
                                    for axis in (1, 2):
                                        actual_cap = actual_caps[str(axis)]
                                        actual_scale = actual_scales[str(axis)]
                                        if (
                                            isinstance(actual_cap, bool)
                                            or not isinstance(actual_cap, (int, float))
                                            or not math.isfinite(float(actual_cap))
                                            or abs(float(actual_cap) - initial_velocity_caps[axis]) > 1e-6
                                        ):
                                            mismatches.append(f"axis {axis} velocity cap")
                                        if (
                                            isinstance(actual_scale, bool)
                                            or not isinstance(actual_scale, (int, float))
                                            or not math.isfinite(float(actual_scale))
                                            or abs(float(actual_scale) - initial_command_scales[axis]) > 1e-9
                                        ):
                                            mismatches.append(f"axis {axis} F5 command scale")
                                profile_restored = (
                                    not mismatches if profile_baseline_available else None
                                )
                                self._append_event("speed_cap_profile_verified_after_reference_release", {
                                    "verified": profile_restored,
                                    "baseline_available": profile_baseline_available,
                                    "caps_by_axis": actual_caps,
                                    "f5_command_scales_by_axis": actual_scales,
                                    "mismatches": mismatches,
                                    "restore_mechanism": "position reference release restores the configured axis profile",
                                })
                                if profile_restored is False:
                                    failure = self._append_failure(
                                        failure,
                                        "initial speed-cap profile did not match the configured profile after position references were released",
                                    )
                                    final_state = "failed"
                            if references_captured and not all_references_captured:
                                failure = self._append_failure(
                                    failure,
                                    "only some planned-position references remained during cleanup",
                                )
                                final_state = "failed"
                        except Exception as exc:  # noqa: BLE001
                            safe_to_release_owner = False
                            failure = self._append_failure(
                                failure,
                                f"planned-position reference state could not be read during cleanup: {type(exc).__name__}: {exc}",
                            )
                    if (
                        safe_to_release_owner
                        and all_references_captured
                        and not faulted_axes
                        and initial_velocity_caps is not None
                        and initial_command_scales is not None
                    ):
                        try:
                            restored_caps = self.set_velocity_caps(
                                session_id,
                                initial_velocity_caps,
                                None,
                                initial_command_scales,
                            )
                            if restored_caps.get("status") != "ok":
                                raise SweepRuntimeError(f"initial speed-cap profile restore failed: {restored_caps}")
                            self._append_event("speed_cap_profile_restored_after_session", {
                                "caps_by_axis": {str(axis): value for axis, value in initial_velocity_caps.items()},
                                "f5_command_scales_by_axis": {
                                    str(axis): value for axis, value in initial_command_scales.items()
                                },
                                "result": restored_caps,
                            })
                        except Exception as exc:  # noqa: BLE001
                            failure = self._append_failure(
                                failure,
                                f"initial speed-cap profile could not be restored: {type(exc).__name__}: {exc}",
                            )
                            final_state = "failed"
                    if safe_to_release_owner and references_captured:
                        try:
                            release_result = self.release_references(session_id)
                        except Exception as exc:  # noqa: BLE001
                            release_result = {"released": False, "error": f"{type(exc).__name__}: {exc}"}
                        if release_result.get("released") is not True:
                            safe_to_release_owner = False
                            failure = self._append_failure(
                                failure,
                                f"planned-position references could not be released: {release_result}",
                            )
                        else:
                            references_captured = False
                    if hardware_preflight_passed:
                        try:
                            self.set_update_rate(session_id, initial_rate)
                        except Exception as exc:  # noqa: BLE001
                            failure = self._append_failure(
                                failure,
                                f"position update rate could not be restored to {initial_rate} Hz: {type(exc).__name__}: {exc}",
                            )
                elif references_captured:
                    failure = self._append_failure(failure, "control owner retained because stop could not be confirmed")
                    with self._lock:
                        self._control_owner_retained = True
                if hardware_preflight_passed and safe_to_release_owner and not references_captured:
                    relax_results: dict[str, Any] = {}
                    for node_id in (1, 2):
                        relax_results[str(node_id)] = self._set_can_disabled_with_retry(
                            session_id,
                            node_id,
                        )
                    all_relaxed = all(self._can_disable_confirmed(result) for result in relax_results.values())
                    self._append_event("holding_torque_released_after_session", {
                        "axes": relax_results,
                        "confirmed": all_relaxed,
                    })
                    if not all_relaxed:
                        safe_to_release_owner = False
                        failure = self._append_failure(
                            failure,
                            f"holding torque could not be confirmed released after session: {relax_results}",
                        )
                        with self._lock:
                            self._control_owner_retained = True
                if safe_to_release_owner:
                    self.set_active(None)
                    with self._lock:
                        self._control_owner_retained = False
            except Exception as exc:  # noqa: BLE001
                safe_to_release_owner = False
                failure = self._append_failure(failure, f"safe cleanup failed: {type(exc).__name__}: {exc}")
                with self._lock:
                    self._control_owner_retained = True
                self._append_event("session_cleanup_failed", {"error": failure})
            self._close_active_capture()
            try:
                self._close_events()
            except (OSError, ValueError) as exc:
                failure = self._append_failure(
                    failure,
                    f"event archive could not be flushed: {type(exc).__name__}: {exc}",
                )
                final_state = "failed"
            if failure and final_state == "completed":
                final_state = "failed"
            if not safe_to_release_owner:
                final_state = "failed"
            try:
                self._finalize_archive(session_dir, final_state, start_monotonic, failure)
            except Exception as exc:  # noqa: BLE001
                failure = self._append_failure(failure, f"archive finalization failed: {type(exc).__name__}: {exc}")
                final_state = "failed"
            with self._lock:
                self._state = final_state
                self._error = failure if final_state == "failed" else None
                self._current = None

    @staticmethod
    def _validate_preflight(state: dict[str, Any]) -> None:
        if state.get("ready") is not True:
            raise SweepRuntimeError(f"motion speed-ladder preflight failed: {state}")

    @staticmethod
    def _can_disable_confirmed(result: Any) -> bool:
        if not isinstance(result, dict):
            return False
        rpm = result.get("stop_readback_rpm")
        return (
            result.get("status") == "ok"
            and result.get("enabled") is False
            and isinstance(rpm, (int, float))
            and not isinstance(rpm, bool)
            and math.isfinite(rpm)
            and abs(rpm) <= 1
        )

    @staticmethod
    def _planner_velocity_cap_dps(axis: int, requested_cap_dps: float) -> float:
        """Plan to the requested speed cap; measure drive tracking separately."""

        del axis
        return float(requested_cap_dps)

    @staticmethod
    def _cap_canary_moves(
        axis: int,
        requested_cap_dps: float,
        bounds: tuple[float, float],
    ) -> list[tuple[str, int, float]]:
        """Add a long safe-range sweep so drive readback can observe a cap plateau.

        A minimum-distance rest-to-rest move can touch its planned cap for less
        time than the 10 Hz 0x32 speed readback interval. Sweep between both
        sides of the bounded research range to leave useful cruise time; the
        planner and drive readback still decide whether the requested cap is
        physically reachable under the configured acceleration and jerk.
        """
        if requested_cap_dps < 30:
            return []
        if axis not in (1, 2):
            return []
        low, high = bounds
        margin = min(CAP_CANARY_EDGE_MARGIN_DEGREES, max(0.0, (high - low) / 20.0))
        negative_target = min(0.0, low + margin)
        positive_target = max(0.0, high - margin)
        if negative_target < 0.0 < positive_target:
            return [
                ("target", axis, negative_target),
                ("target", axis, positive_target),
                ("target", axis, 0.0),
            ]
        target = negative_target if abs(negative_target) >= abs(positive_target) else positive_target
        if target == 0.0:
            return []
        return [("target", axis, target), ("target", axis, 0.0)]

    @classmethod
    def _archived_canary_matches_current(
        cls,
        axis: int,
        requested_cap_dps: float,
        bounds: tuple[float, float],
        archived_canary: Any,
    ) -> bool:
        if requested_cap_dps < 30:
            return True
        if not isinstance(archived_canary, dict):
            return False
        expected_targets = [
            target
            for _, _, target in cls._cap_canary_moves(axis, requested_cap_dps, bounds)
        ]
        return (
            archived_canary.get("profile") == CAP_CANARY_PROFILE
            and archived_canary.get("targets_degrees") == expected_targets
        )

    def _set_can_disabled_with_retry(self, session_id: str, node_id: int) -> dict[str, Any]:
        """Retry only the drive's verified-moving response while it decelerates.

        SERVO42D rejects CAN disable when its speed readback is still above
        1 RPM. Keep torque enabled and retry that specific response for a
        bounded interval; unrelated transport or acknowledgement errors are
        returned immediately for the caller to handle as a safety failure.
        """

        started = time.monotonic()
        attempts = 0
        result: Any = None
        while True:
            attempts += 1
            try:
                result = self.set_can_enabled(session_id, node_id, False)
            except Exception as exc:  # noqa: BLE001
                result = {"status": "error", "error": f"{type(exc).__name__}: {exc}"}
            if self._can_disable_confirmed(result):
                break
            if not isinstance(result, dict) or result.get("reason") != "motor_is_still_moving":
                break
            remaining = CAN_DISABLE_RETRY_TIMEOUT_SECONDS - (time.monotonic() - started)
            if remaining <= 0:
                break
            time.sleep(min(CAN_DISABLE_RETRY_INTERVAL_SECONDS, remaining))

        enriched = dict(result) if isinstance(result, dict) else {"status": "error", "result": repr(result)}
        enriched["disable_attempts"] = attempts
        enriched["disable_retry_elapsed_seconds"] = round(time.monotonic() - started, 3)
        return enriched

    def _release_drive_torque_between_groups(
        self,
        session_id: str,
        *,
        completed_group_id: str,
        next_group_id: str,
    ) -> None:
        motion = self.motion_snapshot()
        axes = motion.get("axes", {})
        if any(
            axes.get(str(axis), {}).get("state") not in {"ready", "settled"}
            or axes.get(str(axis), {}).get("reference_captured") is not True
            for axis in (1, 2)
        ):
            raise SweepRuntimeError("cannot release holding torque until both axes are settled with references")
        references = {
            str(axis): {
                "state": axes.get(str(axis), {}).get("state"),
                "reference_coordinate_counts": axes.get(str(axis), {}).get("reference_coordinate_counts"),
            }
            for axis in (1, 2)
        }
        release = self.release_references(session_id)
        if release.get("released") is not True:
            raise SweepRuntimeError(f"position references could not be released before idle: {release}")

        results: dict[str, Any] = {}
        for node_id in (1, 2):
            results[str(node_id)] = self._set_can_disabled_with_retry(session_id, node_id)
        confirmed = all(self._can_disable_confirmed(result) for result in results.values())
        self._append_event("holding_torque_released_between_groups", {
            "completed_group_id": completed_group_id,
            "next_group_id": next_group_id,
            "references_before_release": references,
            "axes": results,
            "confirmed": confirmed,
        })
        if not confirmed:
            raise SweepRuntimeError(f"holding torque release failed between groups: {results}")

    def _restore_drive_torque_for_group(
        self,
        session_id: str,
        group_id: str,
    ) -> dict[int, dict[str, Any]]:
        if self._cancel.is_set():
            raise _Cancelled()
        enable_results: dict[str, Any] = {}
        for node_id in (1, 2):
            try:
                result = self.set_can_enabled(session_id, node_id, True)
            except Exception as exc:  # noqa: BLE001
                result = {"status": "error", "error": f"{type(exc).__name__}: {exc}"}
            enable_results[str(node_id)] = result
        axes_enabled = all(
            result.get("status") == "ok" and result.get("enabled") is True
            for result in enable_results.values()
        )

        capture_results: dict[str, Any] = {}
        captured_motion: dict[int, dict[str, Any]] = {}
        if axes_enabled:
            for node_id in (1, 2):
                if self._cancel.is_set():
                    raise _Cancelled()
                try:
                    result = self.capture_reference(session_id, node_id)
                except Exception as exc:  # noqa: BLE001
                    result = {"status": "error", "error": f"{type(exc).__name__}: {exc}"}
                motion = result.get("motion", {}) if isinstance(result, dict) else {}
                capture_results[str(node_id)] = {
                    "status": result.get("status") if isinstance(result, dict) else None,
                    "reference_captured": motion.get("reference_captured"),
                    "reference_coordinate_counts": motion.get("reference_coordinate_counts"),
                    "position_range_degrees": motion.get("position_range_degrees"),
                    "state": motion.get("state"),
                    "measured_speed_rpm": motion.get("measured_speed_rpm"),
                    "tracking_speed_degrees_per_second": motion.get("tracking_speed_degrees_per_second"),
                }
                if isinstance(result, dict) and result.get("error"):
                    capture_results[str(node_id)]["error"] = result["error"]
                if not isinstance(result, dict) or result.get("status") != "ok":
                    break
                captured_motion[node_id] = motion
        references_captured = len(captured_motion) == 2 and len(capture_results) == 2
        self._append_event("holding_torque_restore_started_for_group", {
            "group_id": group_id,
            "axes_enabled": enable_results,
            "references": capture_results,
            "confirmed": axes_enabled and references_captured,
        })
        if not axes_enabled:
            raise SweepRuntimeError(f"motor CAN enable was not confirmed before {group_id}: {enable_results}")
        if not references_captured:
            raise SweepRuntimeError(f"position references were not recaptured before {group_id}: {capture_results}")
        settled_axes = self._wait_for_group_references_ready(
            session_id,
            group_id=group_id,
            initial_states={
                axis: {
                    "state": result.get("state"),
                    "measured_speed_rpm": result.get("measured_speed_rpm"),
                    "tracking_speed_degrees_per_second": result.get(
                        "tracking_speed_degrees_per_second"
                    ),
                }
                for axis, result in capture_results.items()
            },
        )
        for node_id in (1, 2):
            captured_motion[node_id]["state"] = settled_axes[str(node_id)]["state"]
        self._append_event("holding_torque_restored_for_group", {
            "group_id": group_id,
            "axes_enabled": enable_results,
            "references": capture_results,
            "settled_axes": {
                str(node_id): {
                    "state": settled_axes[str(node_id)].get("state"),
                    "tracking_speed_degrees_per_second": settled_axes[str(node_id)].get(
                        "tracking_speed_degrees_per_second"
                    ),
                    "tracking_error_degrees": settled_axes[str(node_id)].get(
                        "tracking_error_degrees"
                    ),
                }
                for node_id in (1, 2)
            },
            "confirmed": True,
        })
        self._initialize_trace_cursors()
        return captured_motion

    def _wait_for_group_references_ready(
        self,
        session_id: str,
        *,
        group_id: str,
        initial_states: dict[str, dict[str, Any]],
    ) -> dict[str, dict[str, Any]]:
        """Wait for low-speed capture handoffs to finish their planner stop."""

        started = time.monotonic()
        deadline = started + REFERENCE_HANDOFF_SETTLE_TIMEOUT_SECONDS
        next_health_check = started
        latest_axes: dict[str, dict[str, Any]] = {}
        while True:
            if self._cancel.is_set():
                raise _Cancelled()
            now = time.monotonic()
            if now >= next_health_check:
                health = self.monitor(session_id)
                if not isinstance(health, dict) or health.get("ready") is not True:
                    self._append_event("group_reference_wait_interlock_failed", {
                        "group_id": group_id,
                        "health": health,
                    })
                    raise SweepRuntimeError(
                        f"environmental interlock failed while settling references for {group_id}: {health}"
                    )
                next_health_check = now + HEALTH_MONITOR_INTERVAL_SECONDS

            snapshot = self.motion_snapshot()
            axes = snapshot.get("axes") if isinstance(snapshot, dict) else None
            if not isinstance(axes, dict):
                raise SweepRuntimeError(
                    f"motion snapshot is unavailable while settling references for {group_id}"
                )
            latest_axes = {
                str(node_id): axes.get(str(node_id), {})
                for node_id in (1, 2)
            }
            for node_id, state in latest_axes.items():
                if not isinstance(state, dict) or state.get("reference_captured") is not True:
                    raise SweepRuntimeError(
                        f"axis {node_id} lost its position reference while preparing {group_id}: {state}"
                    )
                if state.get("state") == "fault":
                    raise SweepRuntimeError(
                        f"axis {node_id} faulted while preparing {group_id}: {state}"
                    )
            if all(state.get("state") in {"ready", "settled"} for state in latest_axes.values()):
                final_states = {
                    axis: {
                        "state": state.get("state"),
                        "tracking_speed_degrees_per_second": state.get(
                            "tracking_speed_degrees_per_second"
                        ),
                        "tracking_error_degrees": state.get("tracking_error_degrees"),
                        "reference_coordinate_counts": state.get("reference_coordinate_counts"),
                    }
                    for axis, state in latest_axes.items()
                }
                self._append_event("group_references_ready", {
                    "group_id": group_id,
                    "initial_axes": initial_states,
                    "final_axes": final_states,
                    "settle_wait_seconds": round(time.monotonic() - started, 6),
                })
                return latest_axes
            if now >= deadline:
                self._append_event("group_reference_wait_timed_out", {
                    "group_id": group_id,
                    "initial_axes": initial_states,
                    "latest_axes": latest_axes,
                    "timeout_seconds": REFERENCE_HANDOFF_SETTLE_TIMEOUT_SECONDS,
                })
                raise SweepRuntimeError(
                    f"position references did not settle before {group_id}: {latest_axes}"
                )
            self._cancel.wait(min(MOTION_STATUS_POLL_INTERVAL_SECONDS, max(0.0, deadline - now)))

    def _check_runtime_interlocks(self) -> None:
        session_id = self._session_id
        if not session_id:
            raise SweepRuntimeError("motion speed-ladder session identity is unavailable")
        state = self.monitor(session_id)
        if not isinstance(state, dict) or state.get("ready") is not True:
            raise SweepRuntimeError(f"motion speed-ladder runtime interlock failed: {state}")
        self._append_event("runtime_interlock_check", state)

    @staticmethod
    def _motion_bounds(captured: dict[int, dict[str, Any]]) -> dict[int, tuple[float, float]]:
        bounds = {}
        for axis, radius in RESEARCH_EXCURSION_DEGREES.items():
            motion = captured[axis]
            range_info = motion.get("position_range_degrees")
            if not isinstance(range_info, dict):
                raise SweepRuntimeError(f"axis {axis} has no captured soft range")
            minimum = max(-radius, float(range_info.get("minimum", -radius)))
            maximum = min(radius, float(range_info.get("maximum", radius)))
            if not minimum < 0 < maximum:
                raise SweepRuntimeError(f"axis {axis} safe range does not include the captured reference: {minimum}..{maximum}")
            bounds[axis] = (minimum, maximum)
        return bounds

    @staticmethod
    def _screening_distance_to_cap(cap_dps: float, acceleration_dps2: float, jerk_dps3: float) -> float:
        """Minimum rest-to-rest distance to reach a cap with a seven-phase S-curve."""
        if cap_dps <= 0.0 or acceleration_dps2 <= 0.0 or jerk_dps3 <= 0.0:
            raise SweepRuntimeError("screening cap, acceleration, and jerk must be positive")
        if cap_dps <= acceleration_dps2 * acceleration_dps2 / jerk_dps3:
            acceleration_time = 2.0 * math.sqrt(cap_dps / jerk_dps3)
        else:
            acceleration_time = cap_dps / acceleration_dps2 + acceleration_dps2 / jerk_dps3
        return cap_dps * acceleration_time

    @staticmethod
    def _screening_axis_bounds(axis: int, axis_state: dict[str, Any]) -> tuple[float, float]:
        position_range = axis_state.get("position_range_degrees")
        if not isinstance(position_range, dict):
            raise SweepRuntimeError(f"screening axis {axis} has no configured soft position range")
        low = position_range.get("minimum")
        high = position_range.get("maximum")
        if (
            isinstance(low, bool)
            or not isinstance(low, (int, float))
            or not math.isfinite(float(low))
            or isinstance(high, bool)
            or not isinstance(high, (int, float))
            or not math.isfinite(float(high))
            or float(low) >= float(high)
        ):
            raise SweepRuntimeError(f"screening axis {axis} has invalid soft position bounds")
        low, high = float(low), float(high)
        if axis == 1:
            low, high = max(low, -RESEARCH_EXCURSION_DEGREES[1]), min(high, RESEARCH_EXCURSION_DEGREES[1])
        if low >= high:
            raise SweepRuntimeError(f"screening axis {axis} has no range inside its research envelope")
        return low, high

    @staticmethod
    def _screening_travel_requirements(
        plan: dict[str, Any],
        axis_state: Any,
    ) -> dict[str, float]:
        if not isinstance(axis_state, dict):
            raise SweepRuntimeError("screening axis dynamics are unavailable")
        axis = int(plan["axis"])
        cap = float(plan["velocity_cap_dps"])
        try:
            acceleration = float(axis_state.get("max_acceleration_degrees_per_second_squared", 0.0))
            jerk = float(axis_state.get("max_jerk_degrees_per_second_cubed", 0.0))
        except (TypeError, ValueError) as exc:
            raise SweepRuntimeError(f"screening axis {axis} has invalid acceleration/jerk limits") from exc
        if not all(math.isfinite(value) and value > 0.0 for value in (acceleration, jerk)):
            raise SweepRuntimeError(f"screening axis {axis} has no valid acceleration/jerk limits")
        distance = abs(float(plan["end_degrees"]) - float(plan["start_degrees"]))
        minimum_distance = MotionSpeedLadderRuntime._screening_distance_to_cap(
            cap,
            acceleration,
            jerk,
        )
        minimum_plateau = float(plan["minimum_plateau_seconds"])
        required_distance = minimum_distance + cap * minimum_plateau
        if distance + 1e-6 < required_distance:
            raise SweepRuntimeError(
                f"screening path is too short to reach {cap:g} degrees/second and hold "
                f"{minimum_plateau:g} seconds: requires {required_distance:.3f} degrees, "
                f"got {distance:.3f}"
            )
        return {
            "configured_acceleration_dps2": acceleration,
            "configured_jerk_dps3": jerk,
            "path_distance_degrees": distance,
            "minimum_distance_to_cap_degrees": minimum_distance,
            "minimum_required_distance_degrees": required_distance,
            "predicted_cap_plateau_seconds": max(0.0, (distance - minimum_distance) / cap),
        }

    @staticmethod
    def _screening_geometry(
        plan: dict[str, Any],
        axis_state: Any,
    ) -> dict[str, float]:
        if not isinstance(axis_state, dict):
            raise SweepRuntimeError("screening axis state is unavailable")
        axis = int(plan["axis"])
        start = float(plan["start_degrees"])
        end = float(plan["end_degrees"])
        travel = MotionSpeedLadderRuntime._screening_travel_requirements(plan, axis_state)
        low, high = MotionSpeedLadderRuntime._screening_axis_bounds(axis, axis_state)
        margin = min(CAP_CANARY_EDGE_MARGIN_DEGREES, max(0.0, (high - low) / 20.0))
        if not low + margin <= start <= high - margin or not low + margin <= end <= high - margin:
            raise SweepRuntimeError(
                f"screening endpoints {start:g}/{end:g} degrees exceed axis {axis} soft bounds "
                f"with {margin:g} degree safety margin ({low:g}..{high:g})"
            )
        return {
            **travel,
            "configured_soft_minimum_degrees": low,
            "configured_soft_maximum_degrees": high,
            "position_margin_degrees": margin,
        }

    def _run_cap_screening(
        self,
        session_id: str,
        captured: dict[int, dict[str, Any]],
        *,
        rate_hz: int,
    ) -> None:
        plan = self._screening_plan
        if plan is None:
            raise SweepRuntimeError("cap screening plan is unavailable")
        axis = int(plan["axis"])
        cap = float(plan["velocity_cap_dps"])
        axis_state = self.motion_snapshot().get("axes", {}).get(str(axis), {})
        geometry = self._screening_geometry(plan, axis_state)
        gear_ratio = axis_state.get("gear_reduction_ratio_motor_rev_per_platform_rev")
        if (
            isinstance(gear_ratio, bool)
            or not isinstance(gear_ratio, (int, float))
            or not math.isfinite(float(gear_ratio))
            or float(gear_ratio) <= 0.0
        ):
            raise SweepRuntimeError(f"screening axis {axis} gear ratio is unavailable")
        # The captured encoder state and preflight snapshot must agree on the
        # configured range before the first target can be sent.
        captured_low, captured_high = self._screening_axis_bounds(axis, captured[axis])
        if (
            abs(captured_low - geometry["configured_soft_minimum_degrees"]) > 1e-6
            or abs(captured_high - geometry["configured_soft_maximum_degrees"]) > 1e-6
        ):
            raise SweepRuntimeError(f"screening axis {axis} range changed after reference capture")

        baseline_caps = {1: 15.0, 2: 15.0}
        baseline_result = self.set_velocity_caps(session_id, baseline_caps)
        if baseline_result.get("status") != "ok":
            raise SweepRuntimeError(f"baseline speed caps were not accepted: {baseline_result}")
        rate_result = self.set_update_rate(session_id, rate_hz)
        if rate_result.get("status") != "ok":
            raise SweepRuntimeError(f"screening update rate was not accepted: {rate_result}")
        with self._lock:
            self._selected_update_rate_hz = rate_hz

        moves: list[tuple[str, int, Any]] = [("target", axis, float(plan["start_degrees"]))]
        stages = ["screening_positioning"]
        for _ in range(int(plan["repetitions"])):
            moves.extend((
                ("target", axis, float(plan["end_degrees"])),
                ("target", axis, float(plan["start_degrees"])),
            ))
            stages.extend(("screening_forward", "screening_reverse"))

        extra = {
            "stage": "cap_screening",
            "axis": axis,
            "velocity_cap_dps": cap,
            "planner_velocity_cap_dps": cap,
            "live_safety_cap_dps": 15.0 + VELOCITY_CAP_READBACK_TOLERANCE_DPS,
            "positioning_velocity_cap_dps": 15.0,
            "start_degrees": float(plan["start_degrees"]),
            "end_degrees": float(plan["end_degrees"]),
            "repetitions": int(plan["repetitions"]),
            "minimum_plateau_seconds": float(plan["minimum_plateau_seconds"]),
            "geometry": geometry,
            "f5_speed_command_policy": self._screening_f5_policy_label(axis),
            "f5_speed_command_scale": self._screening_f5_command_scale(
                axis,
                cap,
                int(
                    axis_state.get("motor_subdivision")
                    or F5_SPEED_PARAMETER_BASE_SUBDIVISION
                ),
            ),
            "encoder_velocity_evidence_required": True,
            "encoder_velocity_cap_tolerance_dps": VELOCITY_CAP_READBACK_TOLERANCE_DPS,
            "drive_speed_readback_resolution_margin_dps_by_axis": {
                axis: 6.0 / float(gear_ratio),
            },
            "requested_update_rate_was_prequalified": False,
            "video_recording": False,
        }

        def apply_screening_cap(move_index: int) -> None:
            if move_index != 2:
                return
            self._check_runtime_interlocks()
            test_caps = dict(baseline_caps)
            test_caps[axis] = cap
            command_scale_by_axis = (
                {axis: float(plan["f5_speed_command_scale"])}
                if plan["f5_speed_command_policy"] == "explicit_scale"
                else None
            )
            command_policy_by_axis = (
                None
                if command_scale_by_axis is not None
                else {axis: plan["f5_speed_command_policy"]}
            )
            result = self.set_velocity_caps(
                session_id,
                test_caps,
                command_policy_by_axis,
                command_scale_by_axis,
            )
            if result.get("status") != "ok":
                raise SweepRuntimeError(f"screening cap was not accepted: {result}")
            extra["live_safety_cap_dps"] = cap + VELOCITY_CAP_READBACK_TOLERANCE_DPS
            with self._lock:
                if self._current is not None:
                    self._current["live_safety_cap_dps"] = extra["live_safety_cap_dps"]
                    self._current["f5_speed_command_policy"] = extra["f5_speed_command_policy"]
            self._append_event("screening_cap_applied", {
                "axis": axis,
                "velocity_cap_dps": cap,
                "f5_speed_command_policy": extra["f5_speed_command_policy"],
                "result": result,
            })

        group_id = f"screen-axis-{axis}-{int(cap)}dps"
        group = self._run_group(
            group_id=group_id,
            label=f"{('Pan' if axis == 1 else 'Tilt')} selected cap screening at {cap:g} degrees/second",
            run_dir=(self._session_dir or self.experiment_root) / "groups" / group_id,
            moves=moves,
            move_stages=stages,
            before_move=apply_screening_cap,
            rate_hz=rate_hz,
            extra=extra,
        )
        group["rate_verdict"] = self._rate_verdict(group, rate_hz)
        _write_new_json(group["run_dir"] / "summary.json", self._summary_for_archive(group))
        self._group_finished(group)
        self._record_group_gate_outcome(
            group,
            phase="cap_screening",
            has_following_group=False,
        )

    @classmethod
    def _build_targets(cls, seed: int, bounds: dict[int, tuple[float, float]]) -> dict[Any, Any]:
        plans: dict[Any, Any] = {}
        for axis in (1, 2):
            rng = random.Random(seed + axis * 104729)
            low, high = bounds[axis]
            targets = [round(rng.uniform(low, high), 3) for _ in range(SINGLE_POINT_TARGET_COUNT)]
            random_waypoints = [
                {1: value if axis == 1 else 0.0, 2: value if axis == 2 else 0.0}
                for value in (round(rng.uniform(low, high), 3) for _ in range(CONTINUOUS_WAYPOINT_COUNT))
            ]
            waypoints = cls._order_axis_waypoints(
                [*random_waypoints, {1: 0.0, 2: 0.0}],
                axis,
            )
            plans[axis] = {"targets": targets, "waypoints": waypoints}
        rng = random.Random(seed ^ 0x5A17C0DE)
        random_synchronized = [
            {
                1: round(rng.uniform(*bounds[1]), 3),
                2: round(rng.uniform(*bounds[2]), 3),
            }
            for _ in range(CONTINUOUS_WAYPOINT_COUNT)
        ]
        plans["synchronized_waypoints"] = cls._order_synchronized_waypoints(
            [*random_synchronized, {1: 0.0, 2: 0.0}]
        )
        return plans

    @staticmethod
    def _order_axis_waypoints(
        waypoints: list[dict[int, float]],
        axis: int,
        *,
        start_position: float = 0.0,
    ) -> list[dict[int, float]]:
        """Order one-axis samples with the shortest monotone sweep and return."""

        if axis not in (1, 2):
            raise ValueError("axis must be 1 (Pan) or 2 (Tilt)")
        if not waypoints:
            return []
        samples = [dict(point) for point in waypoints[:-1]]
        endpoint = dict(waypoints[-1])

        def route_cost(route: list[dict[int, float]]) -> float:
            previous = start_position
            distance = 0.0
            for point in route:
                position = float(point[axis])
                distance += abs(position - previous)
                previous = position
            return distance + abs(float(endpoint[axis]) - previous)

        ascending = sorted(samples, key=lambda point: float(point[axis]))
        descending = list(reversed(ascending))
        selected = min(
            (ascending, descending),
            key=lambda route: (
                route_cost(route),
                tuple(float(point[axis]) for point in route),
            ),
        )
        return [*selected, endpoint]

    @staticmethod
    def _synchronized_route_distance(
        first: dict[int, float],
        second: dict[int, float],
    ) -> float:
        """Lower-bound coordinated travel time using the slower axis distance."""

        return max(abs(float(first[axis]) - float(second[axis])) for axis in (1, 2))

    @classmethod
    def _order_synchronized_waypoints(
        cls,
        waypoints: list[dict[int, float]],
        *,
        start_position: dict[int, float] | None = None,
    ) -> list[dict[int, float]]:
        """Find the shortest deterministic visit order for the 2-axis samples."""

        if not waypoints:
            return []
        start = {axis: 0.0 for axis in (1, 2)} if start_position is None else dict(start_position)
        samples = [dict(point) for point in waypoints[:-1]]
        endpoint = dict(waypoints[-1])
        count = len(samples)
        if count == 0:
            return [endpoint]

        # Held-Karp is small here (12 points) and gives the exact route under
        # the coordinated max-axis-distance lower-bound metric.
        routes: dict[tuple[int, int], tuple[float, tuple[int, ...]]] = {}
        for index, point in enumerate(samples):
            mask = 1 << index
            routes[(mask, index)] = (
                cls._synchronized_route_distance(start, point),
                (index,),
            )

        for visited_count in range(1, count):
            current = [
                (key, value)
                for key, value in routes.items()
                if key[0].bit_count() == visited_count
            ]
            for (mask, last), (cost, order) in current:
                for following in range(count):
                    if mask & (1 << following):
                        continue
                    next_mask = mask | (1 << following)
                    candidate = (
                        cost
                        + cls._synchronized_route_distance(
                            samples[last], samples[following]
                        ),
                        (*order, following),
                    )
                    key = (next_mask, following)
                    previous = routes.get(key)
                    if (
                        previous is None
                        or candidate[0] < previous[0] - 1e-9
                        or (
                            abs(candidate[0] - previous[0]) <= 1e-9
                            and candidate[1] < previous[1]
                        )
                    ):
                        routes[key] = candidate

        full_mask = (1 << count) - 1
        best = min(
            (
                cost + cls._synchronized_route_distance(samples[last], endpoint),
                order,
            )
            for (mask, last), (cost, order) in routes.items()
            if mask == full_mask
        )
        return [*(samples[index] for index in best[1]), endpoint]

    def _resume_plans(
        self,
        captured: dict[int, dict[str, Any]],
        bounds: dict[int, tuple[float, float]],
    ) -> tuple[dict[Any, Any], dict[int, float]]:
        context = self._resume_context
        if context is None:
            raise SweepRuntimeError("resume plan requested without a verified resume source")
        ratios = {1: PAN_GEAR_REDUCTION_RATIO, 2: TILT_GEAR_REDUCTION_RATIO}
        offsets: dict[int, float] = {}
        for axis in (1, 2):
            current_reference = captured[axis].get("reference_coordinate_counts")
            source_reference = context["source_references"].get(axis)
            if (
                not isinstance(current_reference, int)
                or isinstance(current_reference, bool)
                or not isinstance(source_reference, int)
            ):
                raise SweepRuntimeError(f"axis {axis} position reference is unavailable for experiment resume")
            counts_per_degree = DEFAULT_ENCODER_COUNTS_PER_REVOLUTION * ratios[axis] / 360.0
            offsets[axis] = (source_reference - current_reference) / counts_per_degree

        source_plan = context["source_plan"]
        source_targets = source_plan.get("targets_by_axis")
        source_waypoints = source_plan.get("continuous_waypoints_by_axis")
        source_sync = source_plan.get("synchronized_waypoints")
        if not all(isinstance(value, dict) for value in (source_targets, source_waypoints)) or not isinstance(source_sync, list):
            raise SweepRuntimeError("resume source does not contain a complete position plan")
        plans: dict[Any, Any] = {}

        def finite_number(value: Any, label: str) -> float:
            if (
                not isinstance(value, (int, float))
                or isinstance(value, bool)
                or not math.isfinite(float(value))
            ):
                raise SweepRuntimeError(f"resume source contains a non-finite {label}")
            return float(value)

        for axis in (1, 2):
            targets = source_targets.get(str(axis))
            waypoints = source_waypoints.get(str(axis))
            if not isinstance(targets, list) or len(targets) != SINGLE_POINT_TARGET_COUNT:
                raise SweepRuntimeError(f"resume source has an invalid target list for axis {axis}")
            if not isinstance(waypoints, list) or len(waypoints) != CONTINUOUS_WAYPOINT_COUNT + 1:
                raise SweepRuntimeError(f"resume source has an invalid waypoint list for axis {axis}")
            shifted_targets = [
                finite_number(value, f"target for axis {axis}") + offsets[axis]
                for value in targets
            ]
            shifted_waypoints: list[dict[int, float]] = []
            for point in waypoints:
                if not isinstance(point, dict) or str(axis) not in point:
                    raise SweepRuntimeError(f"resume source has an invalid waypoint for axis {axis}")
                shifted_waypoints.append({
                    1: finite_number(point.get("1", 0.0), f"Pan waypoint for axis {axis}")
                    + (offsets[1] if axis == 1 else 0.0),
                    2: finite_number(point.get("2", 0.0), f"Tilt waypoint for axis {axis}")
                    + (offsets[2] if axis == 2 else 0.0),
                })
                shifted_waypoints[-1][axis] = finite_number(
                    point[str(axis)], f"waypoint for axis {axis}"
                ) + offsets[axis]
            low, high = bounds[axis]
            if any(value < low or value > high for value in shifted_targets):
                raise SweepRuntimeError(f"resumed target list for axis {axis} exceeds the current safe range")
            if any(point[axis] < low or point[axis] > high for point in shifted_waypoints):
                raise SweepRuntimeError(f"resumed waypoint list for axis {axis} exceeds the current safe range")
            plans[axis] = {
                "targets": shifted_targets,
                "waypoints": self._order_axis_waypoints(shifted_waypoints, axis),
            }

        synchronized: list[dict[int, float]] = []
        if len(source_sync) != CONTINUOUS_WAYPOINT_COUNT + 1:
            raise SweepRuntimeError("resume source has an invalid synchronized waypoint list")
        for point in source_sync:
            if not isinstance(point, dict):
                raise SweepRuntimeError("resume source has an invalid synchronized waypoint")
            if not all(str(axis) in point for axis in (1, 2)):
                raise SweepRuntimeError("resume source has an incomplete synchronized waypoint")
            shifted = {
                axis: finite_number(point[str(axis)], f"synchronized waypoint for axis {axis}")
                + offsets[axis]
                for axis in (1, 2)
            }
            if any(not bounds[axis][0] <= shifted[axis] <= bounds[axis][1] for axis in (1, 2)):
                raise SweepRuntimeError("resumed synchronized waypoint exceeds the current safe range")
            synchronized.append(shifted)
        plans["synchronized_waypoints"] = self._order_synchronized_waypoints(synchronized)
        return plans, offsets

    def _initialize_trace_cursors(self) -> None:
        for axis in (1, 2):
            state = self.motion_snapshot()["axes"][str(axis)]
            for kind, key in (
                ("command", "trace_sequence"),
                ("speed", "observed_speed_sequence"),
                ("encoder", "encoder_feedback_sequence"),
            ):
                token = (axis, kind)
                self._trace_cursors[token] = int(state.get(key, 0))
                self._trace_drops[token] = 0

    def _run_group(
        self,
        *,
        group_id: str,
        label: str,
        run_dir: Path,
        moves: list[tuple[str, int, Any]],
        move_stages: list[str] | None = None,
        before_move: Callable[[int], None] | None = None,
        rate_hz: int,
        extra: dict[str, Any],
    ) -> dict[str, Any]:
        if self._cancel.is_set():
            raise _Cancelled()
        if move_stages is not None and len(move_stages) != len(moves):
            raise ValueError("move stage count must match the move count")
        run_dir.mkdir(mode=0o700, parents=True, exist_ok=False)
        with self._lock:
            self._current = {"group_id": group_id, "label": label, "state": "running", **extra}
        group_started_utc = datetime.now(timezone.utc)
        group_started_monotonic = time.monotonic()
        capture_run_id = str(uuid.uuid4())
        capture_metadata = {
            "kind": "planned-position-motion-speed-ladder",
            "session_id": self._session_id,
            "group_id": group_id,
            "label": label,
            "requested_update_rate_hz": rate_hz,
            **extra,
        }
        capture_started = False
        capture_start: dict[str, Any] | None = None
        command_sink = _JsonlSink(run_dir / "commands.jsonl")
        speed_sink = _JsonlSink(run_dir / "drive-speed-readbacks.jsonl")
        encoder_sink = _JsonlSink(run_dir / "encoder-readbacks.jsonl")
        move_results: list[dict[str, Any]] = []
        run_error: str | None = None
        counter_baseline = self.motion_snapshot()["axes"]
        try:
            capture_start = self.imu_capture("start", capture_run_id, self._session_id or "", capture_metadata)
            capture_started = capture_start.get("state") == "capturing"
            if capture_started:
                with self._lock:
                    self._active_capture = (capture_run_id, capture_metadata, run_dir, capture_start)
            if (
                not capture_started
                or capture_start.get("run_id") != capture_run_id
                or not isinstance(capture_start.get("path"), str)
                or not capture_start["path"]
            ):
                raise SweepRuntimeError(f"IMU capture start was not confirmed: {capture_start}")
            self._append_event("group_started", {"group_id": group_id, "run_dir": str(run_dir), **extra})
            for index, (kind, axis, target) in enumerate(moves, start=1):
                if self._cancel.is_set():
                    raise _Cancelled()
                self._check_runtime_interlocks()
                self._current_move_index = index
                if before_move is not None:
                    before_move(index)
                before = time.monotonic()
                if kind == "target":
                    result = self.move_target(self._session_id or "", axis, float(target))
                    moving_axes = (axis,)
                    move_data = {"axis": axis, "target_degrees": float(target)}
                elif kind == "waypoints":
                    points = target
                    result = self.move_waypoints(self._session_id or "", points)
                    moving_axes = (1, 2)
                    move_data = {"waypoints": points}
                else:
                    raise SweepRuntimeError(f"unknown experiment move kind: {kind}")
                if result.get("status") not in {"accepted", "ok"}:
                    raise SweepRuntimeError(f"move {index} was rejected: {result}")
                path = result.get("path") or result.get("motion", {}).get("coordinated_path")
                if path is None and isinstance(result.get("motion"), dict):
                    path = result["motion"].get("planned_profile")
                planned_duration_seconds = self._planned_duration_seconds(path)
                settle_timeout_seconds = self._settle_timeout_seconds(planned_duration_seconds)
                move_row = {
                    "move_index": index,
                    "kind": kind,
                    "started_at_utc": self._monotonic_to_utc(before, group_started_utc, group_started_monotonic),
                    "started_monotonic": round(before, 6),
                    **move_data,
                    "planner": path,
                    "planned_duration_seconds": planned_duration_seconds,
                    "settle_timeout_seconds": settle_timeout_seconds,
                }
                if move_stages is not None:
                    move_row["move_stage"] = move_stages[index - 1]
                command_sink.write({"record_type": "move_started", "group_id": group_id, **move_row})
                move_stage = move_stages[index - 1] if move_stages is not None else None
                readback_guard_base_cap_dps = self._readback_guard_base_cap_dps(
                    extra,
                    move_stage=move_stage,
                )
                self._wait_for_settled(
                    moving_axes,
                    command_sink,
                    speed_sink,
                    encoder_sink,
                    group_started_utc,
                    group_started_monotonic,
                    safety_velocity_caps_by_axis=(
                        {
                            moving_axis: readback_guard_base_cap_dps
                            for moving_axis in moving_axes
                        }
                        if readback_guard_base_cap_dps is not None
                        else None
                    ),
                    drive_readback_quantization_margin_by_axis=(
                        extra.get("drive_speed_readback_resolution_margin_dps_by_axis")
                        if isinstance(
                            extra.get("drive_speed_readback_resolution_margin_dps_by_axis"),
                            dict,
                        )
                        else None
                    ),
                    enforce_encoder_velocity_cap=(
                        extra.get("encoder_velocity_evidence_required") is True
                    ),
                    timeout_seconds=settle_timeout_seconds,
                )
                move_row["ended_at_utc"] = _utc_now()
                move_row["ended_monotonic"] = round(time.monotonic(), 6)
                move_row["elapsed_seconds"] = round(time.monotonic() - before, 6)
                move_results.append(move_row)
                command_sink.write({"record_type": "move_complete", "group_id": group_id, **move_row})
            self._collect_traces(command_sink, speed_sink, encoder_sink, group_id, group_started_utc, group_started_monotonic)
        except BaseException as exc:
            run_error = f"{type(exc).__name__}: {exc}"
            self._append_event("group_failed_or_cancelled", {
                "group_id": group_id,
                "error": run_error,
                "cancelled": isinstance(exc, _Cancelled),
                "completed_moves": len(move_results),
            })
            if self._any_motion_active():
                self._stop_and_wait(self._session_id or "")
            self._collect_traces(command_sink, speed_sink, encoder_sink, group_id, group_started_utc, group_started_monotonic)
            for sink in (command_sink, speed_sink, encoder_sink):
                sink.close()
            _write_new_json(run_dir / "summary.json", {
                "schema": "pan-tilt-gimbal.motion-speed-ladder.group.v1",
                "group_id": group_id,
                "label": label,
                "state": "cancelled" if isinstance(exc, _Cancelled) else "failed",
                "error": run_error,
                "completed_moves": move_results,
                "started_at_utc": group_started_utc.isoformat(timespec="milliseconds"),
                "started_monotonic": round(group_started_monotonic, 6),
                "partial_artifacts": ["commands.jsonl", "drive-speed-readbacks.jsonl", "encoder-readbacks.jsonl"],
                **extra,
            })
            if isinstance(exc, _Cancelled):
                raise
            raise
        finally:
            for sink in (command_sink, speed_sink, encoder_sink):
                sink.close()
            if capture_started:
                try:
                    capture_end = self.imu_capture("stop", capture_run_id, self._session_id or "", capture_metadata)
                    if (
                        capture_end.get("state") != "complete"
                        or capture_end.get("run_id") != capture_run_id
                    ):
                        raise SweepRuntimeError(f"IMU capture stop was not confirmed: {capture_end}")
                    capture_path = Path(str(capture_start.get("path", ""))) if capture_start else Path()
                    if not capture_path.is_file():
                        raise SweepRuntimeError("IMU capture path is unavailable after the observer closed it")
                    archive = _archive_capture(capture_path, run_dir / "imu.jsonl", capture_end)
                    self._append_event("imu_capture_archived", {"group_id": group_id, **archive})
                except Exception as exc:  # noqa: BLE001
                    self._append_event("imu_capture_archive_failed", {
                        "group_id": group_id,
                        "error": f"{type(exc).__name__}: {exc}",
                        "partial_group_error": run_error,
                    })
                    if run_error is None and not self._cancel.is_set():
                        raise
                finally:
                    with self._lock:
                        self._active_capture = None
        metrics = self._group_metrics(
            run_dir,
            rate_hz,
            extra,
            counter_baseline,
            move_results=move_results,
        )
        return {
            "group_id": group_id,
            "label": label,
            "run_dir": run_dir,
            "started_at_utc": group_started_utc.isoformat(timespec="milliseconds"),
            "started_monotonic": round(group_started_monotonic, 6),
            "ended_at_utc": _utc_now(),
            "ended_monotonic": round(time.monotonic(), 6),
            "elapsed_seconds": round(time.monotonic() - group_started_monotonic, 6),
            "moves": move_results,
            "metrics": metrics,
            "error": run_error,
            **extra,
        }

    @staticmethod
    def _planned_duration_seconds(planner: Any) -> float | None:
        if not isinstance(planner, dict):
            return None
        duration = planner.get("duration_seconds")
        if (
            isinstance(duration, bool)
            or not isinstance(duration, (int, float))
            or not math.isfinite(duration)
            or duration <= 0.0
        ):
            return None
        return float(duration)

    @staticmethod
    def _settle_timeout_seconds(planned_duration_seconds: float | None) -> float:
        if planned_duration_seconds is None:
            return MOTION_SETTLE_TIMEOUT_SECONDS
        return max(
            MOTION_SETTLE_TIMEOUT_SECONDS,
            planned_duration_seconds + MOTION_SETTLE_TIMEOUT_MARGIN_SECONDS,
        )

    def _wait_for_settled(
        self,
        axes: Iterable[int],
        command_sink: "_JsonlSink",
        speed_sink: "_JsonlSink",
        encoder_sink: "_JsonlSink",
        wall_origin: datetime,
        monotonic_origin: float,
        *,
        safety_velocity_caps_by_axis: dict[int, float] | None = None,
        drive_readback_quantization_margin_by_axis: dict[int, float] | None = None,
        enforce_encoder_velocity_cap: bool = False,
        timeout_seconds: float = MOTION_SETTLE_TIMEOUT_SECONDS,
    ) -> None:
        deadline = time.monotonic() + timeout_seconds
        next_health_check = 0.0
        next_trace_collection = 0.0
        expected_axes = tuple(axes)
        drive_speed_readback_error_streaks = {axis: 0 for axis in expected_axes}
        stationary_residual_counts = {axis: 0 for axis in expected_axes}
        last_feedback_sequence: dict[int, int] = {}
        settling_since: dict[int, float] = {}
        endpoint_error_progress: dict[int, tuple[int, float, float, float]] = {}
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_health_check:
                self._check_runtime_interlocks()
                next_health_check = now + HEALTH_MONITOR_INTERVAL_SECONDS
            if now >= next_trace_collection:
                # At the maximum 1,000 Hz command rate this fetches at most 100
                # samples per axis, well below the 2,048-row RPC limit and
                # 8,192-row ring buffer, while avoiding hundreds of local RPCs
                # per second in the same process as the CAN control loop.
                collected = self._collect_traces(
                    command_sink,
                    speed_sink,
                    encoder_sink,
                    "",
                    wall_origin,
                    monotonic_origin,
                )
                # Keep compatibility with callers and tests that replace the
                # legacy trace collector with a flat speed-sample list.
                if isinstance(collected, list):
                    collected = {"speed": collected, "motion_encoder": []}
                self._enforce_drive_speed_readback_health(
                    collected["speed"],
                    expected_axes,
                    drive_speed_readback_error_streaks,
                )
                self._enforce_measured_speed_caps(
                    collected["speed"],
                    expected_axes,
                    safety_velocity_caps_by_axis=safety_velocity_caps_by_axis,
                    readback_quantization_margin_by_axis=drive_readback_quantization_margin_by_axis,
                )
                if enforce_encoder_velocity_cap:
                    self._enforce_measured_encoder_speed_caps(
                        collected["motion_encoder"],
                        expected_axes,
                        safety_velocity_caps_by_axis=safety_velocity_caps_by_axis,
                    )
                next_trace_collection = now + TRACE_COLLECTION_INTERVAL_SECONDS
            if self._cancel.is_set():
                raise _Cancelled()
            snapshot = self.motion_snapshot()
            axis_snapshots = {
                axis: snapshot["axes"][str(axis)] for axis in expected_axes
            }
            states = {
                axis: state["state"] for axis, state in axis_snapshots.items()
            }
            for axis, state in axis_snapshots.items():
                if state.get("state") == "settling":
                    settling_since.setdefault(axis, now)
                else:
                    settling_since.pop(axis, None)
            if any(state == "fault" for state in states.values()):
                faults = {
                    axis: {
                        "state": axis_snapshots[axis].get("state"),
                        "write_error": axis_snapshots[axis].get("write_error"),
                    }
                    for axis in expected_axes
                    if snapshot["axes"][str(axis)].get("state") == "fault"
                }
                raise SweepRuntimeError(f"planned move ended with a motion fault: {faults}")
            endpoint_feedback_faults: dict[int, dict[str, Any]] = {}
            for axis, state in axis_snapshots.items():
                age = state.get("feedback_age_seconds")
                age_is_fresh = (
                    isinstance(age, (int, float))
                    and not isinstance(age, bool)
                    and math.isfinite(float(age))
                    and 0.0 <= float(age) <= STOP_FEEDBACK_MAX_AGE_SECONDS
                )
                error = state.get("tracking_error_degrees")
                gross_error_is_fresh = (
                    state.get("state") == "settling"
                    and isinstance(state.get("encoder_feedback_sequence"), int)
                    and not isinstance(state.get("encoder_feedback_sequence"), bool)
                    and isinstance(error, (int, float))
                    and not isinstance(error, bool)
                    and math.isfinite(float(error))
                    and abs(float(error)) > ENDPOINT_TRACKING_HARD_FAULT_THRESHOLD_DEGREES
                    and age_is_fresh
                )
                if not gross_error_is_fresh:
                    endpoint_error_progress.pop(axis, None)
                else:
                    sequence = int(state["encoder_feedback_sequence"])
                    absolute_error = abs(float(error))
                    previous = endpoint_error_progress.get(axis)
                    if previous is None or sequence <= previous[0]:
                        if previous is None:
                            endpoint_error_progress[axis] = (
                                sequence,
                                absolute_error,
                                absolute_error,
                                now,
                            )
                    else:
                        previous_sequence, previous_error, best_error, last_progress_at = previous
                        trigger = None
                        if absolute_error > previous_error + ENDPOINT_TRACKING_REGRESSION_DEGREES:
                            trigger = "tracking_error_increased"
                        elif (
                            absolute_error
                            <= best_error - ENDPOINT_TRACKING_MIN_PROGRESS_DEGREES
                        ):
                            best_error = absolute_error
                            last_progress_at = now
                        elif now - last_progress_at >= ENDPOINT_TRACKING_NO_PROGRESS_SECONDS:
                            trigger = "tracking_error_stalled"
                        endpoint_error_progress[axis] = (
                            sequence,
                            absolute_error,
                            best_error,
                            last_progress_at,
                        )
                        if trigger is not None:
                            endpoint_feedback_faults[axis] = {
                                "reason": "gross_tracking_error",
                                "fault_trigger": trigger,
                                "tracking_error_degrees": float(error),
                                "previous_tracking_error_degrees": previous_error,
                                "best_tracking_error_degrees": best_error,
                                "seconds_without_progress": round(now - last_progress_at, 3),
                                "tracking_speed_degrees_per_second": state.get(
                                    "tracking_speed_degrees_per_second"
                                ),
                                "feedback_age_seconds": float(age),
                                "encoder_feedback_sequence": sequence,
                                "previous_encoder_feedback_sequence": previous_sequence,
                                "target_degrees": state.get("target_degrees"),
                            }
                            continue
                if (
                    state.get("state") == "settling"
                    and now - settling_since.get(axis, now)
                    >= ENDPOINT_SETTLE_FEEDBACK_GRACE_SECONDS
                    and not age_is_fresh
                ):
                    endpoint_feedback_faults[axis] = {
                        "reason": "stale_encoder_feedback",
                        "tracking_error_degrees": error,
                        "feedback_age_seconds": age,
                        "feedback_grace_seconds": ENDPOINT_SETTLE_FEEDBACK_GRACE_SECONDS,
                        "encoder_feedback_sequence": state.get("encoder_feedback_sequence"),
                        "target_degrees": state.get("target_degrees"),
                    }
            if endpoint_feedback_faults:
                try:
                    emergency = self.emergency_stop(self._session_id or "")
                except Exception as exc:  # noqa: BLE001
                    emergency = {
                        "all_axes_stopped": False,
                        "error": f"{type(exc).__name__}: {exc}",
                    }
                stop_confirmed = emergency.get("all_axes_stopped") is True
                details = {
                    "threshold_degrees": ENDPOINT_TRACKING_HARD_FAULT_THRESHOLD_DEGREES,
                    "axes": endpoint_feedback_faults,
                    "emergency_stop": emergency,
                    "stop_confirmed": stop_confirmed,
                }
                self._append_event("endpoint_feedback_safety_stop", details)
                if not stop_confirmed:
                    with self._lock:
                        self._control_owner_retained = True
                gross_errors = {
                    axis: fault
                    for axis, fault in endpoint_feedback_faults.items()
                    if fault["reason"] == "gross_tracking_error"
                }
                if gross_errors:
                    worst_axis, worst_error = max(
                        gross_errors.items(),
                        key=lambda item: abs(item[1]["tracking_error_degrees"]),
                    )
                    failure = (
                        f"fresh encoder endpoint error on axis {worst_axis} exceeded "
                        f"{ENDPOINT_TRACKING_HARD_FAULT_THRESHOLD_DEGREES:g} degrees "
                        f"({worst_error['tracking_error_degrees']:.3f})"
                    )
                else:
                    stale_axis, stale_error = next(iter(endpoint_feedback_faults.items()))
                    failure = (
                        f"encoder feedback on axis {stale_axis} remained stale for "
                        f"{stale_error['feedback_grace_seconds']:g} seconds after "
                        "planned motion ended"
                    )
                raise SweepRuntimeError(
                    f"{failure}; emergency stop confirmed={stop_confirmed}"
                )
            stopped_residuals: dict[int, float] = {}
            for axis, state in axis_snapshots.items():
                sequence = state.get("encoder_feedback_sequence")
                error = state.get("tracking_error_degrees")
                speed = state.get("tracking_speed_degrees_per_second")
                age = state.get("feedback_age_seconds")
                stationary_feedback_samples = state.get("stationary_feedback_samples")
                stationary_with_large_error = (
                    state.get("state") == "settling"
                    and isinstance(sequence, int)
                    and not isinstance(sequence, bool)
                    and isinstance(error, (int, float))
                    and not isinstance(error, bool)
                    and math.isfinite(float(error))
                    and abs(float(error)) > POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES
                    and isinstance(speed, (int, float))
                    and not isinstance(speed, bool)
                    and math.isfinite(float(speed))
                    and abs(float(speed)) <= 0.01
                    and isinstance(stationary_feedback_samples, int)
                    and not isinstance(stationary_feedback_samples, bool)
                    and stationary_feedback_samples > 0
                    and isinstance(age, (int, float))
                    and not isinstance(age, bool)
                    and math.isfinite(float(age))
                    and 0.0 <= float(age) <= STOP_FEEDBACK_MAX_AGE_SECONDS
                )
                if stationary_with_large_error:
                    previous_sequence = last_feedback_sequence.get(axis)
                    if previous_sequence is None:
                        last_feedback_sequence[axis] = sequence
                    elif sequence > previous_sequence:
                        stationary_residual_counts[axis] += 1
                        last_feedback_sequence[axis] = sequence
                    stopped_residuals[axis] = float(error)
                else:
                    stationary_residual_counts[axis] = 0
                    if isinstance(sequence, int) and not isinstance(sequence, bool):
                        last_feedback_sequence[axis] = sequence
            blocked_axes = {
                axis: {
                    "tracking_error_degrees": stopped_residuals[axis],
                    "stationary_samples": stationary_residual_counts[axis],
                }
                for axis in expected_axes
                if stationary_residual_counts[axis] >= STOPPED_RESIDUAL_REQUIRED_SAMPLES
            }
            if blocked_axes:
                raise SweepRuntimeError(
                    f"encoder stopped outside the {POSITION_TRACKING_SETTLE_TOLERANCE_DEGREES:g}-degree operating tolerance: "
                    f"{blocked_axes}"
                )
            if all(state in {"ready", "settled"} for state in states.values()):
                final_samples = self._collect_traces(
                    command_sink,
                    speed_sink,
                    encoder_sink,
                    "",
                    wall_origin,
                    monotonic_origin,
                )
                if isinstance(final_samples, list):
                    final_samples = {"speed": final_samples, "motion_encoder": []}
                self._enforce_drive_speed_readback_health(
                    final_samples["speed"],
                    expected_axes,
                    drive_speed_readback_error_streaks,
                )
                self._enforce_measured_speed_caps(
                    final_samples["speed"],
                    expected_axes,
                    safety_velocity_caps_by_axis=safety_velocity_caps_by_axis,
                    readback_quantization_margin_by_axis=drive_readback_quantization_margin_by_axis,
                )
                if enforce_encoder_velocity_cap:
                    self._enforce_measured_encoder_speed_caps(
                        final_samples["motion_encoder"],
                        expected_axes,
                        safety_velocity_caps_by_axis=safety_velocity_caps_by_axis,
                    )
                return
            if self._cancel.wait(MOTION_STATUS_POLL_INTERVAL_SECONDS):
                raise _Cancelled()
        raise SweepRuntimeError(f"axis motion did not reach encoder-settled state within {timeout_seconds:g}s")

    def _collect_traces(
        self,
        command_sink: "_JsonlSink",
        speed_sink: "_JsonlSink",
        encoder_sink: "_JsonlSink",
        group_id: str,
        wall_origin: datetime,
        monotonic_origin: float,
    ) -> dict[str, list[dict[str, Any]]]:
        collected_speed_samples: list[dict[str, Any]] = []
        collected_encoder_samples: list[dict[str, Any]] = []
        readers = (
            ("command", self.command_trace, command_sink),
            ("speed", self.speed_trace, speed_sink),
            ("encoder", self.encoder_trace, encoder_sink),
        )
        for axis in (1, 2):
            for kind, reader, sink in readers:
                token = (axis, kind)
                cursor = self._trace_cursors.get(token, 0)
                while True:
                    result = reader(axis, cursor, 2048)
                    oldest = result.get("first_available_sequence")
                    if oldest is not None and cursor + 1 < int(oldest):
                        raise SweepRuntimeError(
                            f"{kind} evidence gap on axis {axis}: cursor {cursor}, oldest retained {oldest}"
                        )
                    dropped = int(result.get("dropped_samples", 0))
                    samples = result.get("samples")
                    if not isinstance(samples, list):
                        raise SweepRuntimeError(f"{kind} trace endpoint returned invalid samples for axis {axis}")
                    expected = cursor + 1
                    for sample in samples:
                        sequence = int(sample["sequence"])
                        if sequence != expected:
                            raise SweepRuntimeError(
                                f"{kind} evidence sequence gap on axis {axis}: expected {expected}, got {sequence}"
                            )
                        monotonic = float(sample["monotonic"])
                        row = {
                            "group_id": group_id or None,
                            "axis": axis,
                            "move_index": self._current_move_index,
                            "sequence": sequence,
                            "timestamp_utc": self._monotonic_to_utc(monotonic, wall_origin, monotonic_origin),
                            **sample,
                        }
                        sink.write(row)
                        if kind == "speed":
                            collected_speed_samples.append(row)
                        elif kind == "encoder" and sample.get("sample_kind") == "motion_encoder":
                            collected_encoder_samples.append(row)
                        cursor = sequence
                        expected += 1
                    self._trace_cursors[token] = cursor
                    self._trace_drops[token] = dropped
                    if cursor >= int(result.get("latest_sequence", cursor)) or not samples:
                        break
        return {
            "speed": collected_speed_samples,
            "motion_encoder": collected_encoder_samples,
        }

    @staticmethod
    def _advance_drive_speed_readback_error_streaks(
        samples: list[dict[str, Any]],
        expected_axes: Iterable[int],
        streaks: dict[int, int],
    ) -> dict[str, Any] | None:
        expected = set(expected_axes)
        for sample in samples:
            axis = sample.get("axis")
            if axis not in expected:
                continue
            status = sample.get("status")
            if status == "read_error":
                streaks[axis] = streaks.get(axis, 0) + 1
            elif status == "ok":
                streaks[axis] = 0
            else:
                continue
            if streaks[axis] >= MAX_CONSECUTIVE_DRIVE_SPEED_READBACK_ERRORS:
                return {
                    "axis": axis,
                    "consecutive_errors": streaks[axis],
                    "threshold": MAX_CONSECUTIVE_DRIVE_SPEED_READBACK_ERRORS,
                    "sequence": sample.get("sequence"),
                    "timestamp_utc": sample.get("timestamp_utc"),
                    "error": sample.get("error"),
                }
        return None

    def _enforce_drive_speed_readback_health(
        self,
        samples: list[dict[str, Any]],
        expected_axes: Iterable[int],
        streaks: dict[int, int],
    ) -> None:
        failure = self._advance_drive_speed_readback_error_streaks(
            samples,
            expected_axes,
            streaks,
        )
        if failure is None:
            return
        try:
            emergency = self.emergency_stop(self._session_id or "")
        except Exception as exc:  # noqa: BLE001
            emergency = {
                "all_axes_stopped": False,
                "error": f"{type(exc).__name__}: {exc}",
            }
        stop_confirmed = emergency.get("all_axes_stopped") is True
        if not stop_confirmed:
            with self._lock:
                self._control_owner_retained = True
        event_details = {
            **failure,
            "emergency_stop": emergency,
            "stop_confirmed": stop_confirmed,
        }
        event_logging_errors: list[str] = []
        for event, details in (
            ("drive_speed_readback_loss_detected", failure),
            ("drive_speed_readback_loss_emergency_stop", event_details),
        ):
            try:
                self._append_event(event, details)
            except Exception as exc:  # noqa: BLE001
                event_logging_errors.append(f"{event}: {type(exc).__name__}: {exc}")
        journal_error = (
            "; safety event logging failed: " + "; ".join(event_logging_errors)
            if event_logging_errors
            else ""
        )
        raise SweepRuntimeError(
            "drive speed readback failed "
            f"{failure['consecutive_errors']} consecutive times on axis {failure['axis']}; "
            f"immediate emergency stop confirmed={stop_confirmed}{journal_error}"
        )

    def _enforce_measured_speed_caps(
        self,
        samples: list[dict[str, Any]],
        moving_axes: Iterable[int],
        *,
        safety_velocity_caps_by_axis: dict[int, float] | None = None,
        readback_quantization_margin_by_axis: dict[int, float] | None = None,
    ) -> None:
        expected_axes = set(moving_axes)
        if not expected_axes:
            return
        axes = self.motion_snapshot().get("axes", {})
        for sample in samples:
            axis = sample.get("axis")
            velocity = sample.get("velocity_degrees_per_second")
            if (
                axis not in expected_axes
                or sample.get("status") == "read_error"
                or not isinstance(velocity, (int, float))
                or isinstance(velocity, bool)
                or not math.isfinite(float(velocity))
            ):
                continue
            axis_state = axes.get(str(axis), {})
            cap = (
                safety_velocity_caps_by_axis.get(axis)
                if safety_velocity_caps_by_axis is not None and axis in safety_velocity_caps_by_axis
                else axis_state.get("max_velocity_degrees_per_second")
            )
            quantization_margin = (
                0.0
                if readback_quantization_margin_by_axis is None
                else float(readback_quantization_margin_by_axis.get(axis, 0.0))
            )
            if (
                not isinstance(cap, (int, float))
                or isinstance(cap, bool)
                or not math.isfinite(float(cap))
                or abs(float(velocity))
                <= float(cap) + VELOCITY_CAP_READBACK_TOLERANCE_DPS + quantization_margin
            ):
                continue

            details = {
                "axis": axis,
                "move_index": sample.get("move_index"),
                "sequence": sample.get("sequence"),
                "timestamp_utc": sample.get("timestamp_utc"),
                "measured_velocity_degrees_per_second": float(velocity),
                "configured_velocity_cap_degrees_per_second": float(cap),
                "readback_tolerance_degrees_per_second": VELOCITY_CAP_READBACK_TOLERANCE_DPS,
                "readback_quantization_margin_degrees_per_second": quantization_margin,
                "planner_velocity_cap_degrees_per_second": axis_state.get("max_velocity_degrees_per_second"),
                "speed_rpm": sample.get("speed_rpm"),
            }
            self._append_event("live_speed_cap_exceeded", details)
            stop_confirmed = self._stop_and_wait(self._session_id or "")
            emergency: dict[str, Any] | None = None
            if not stop_confirmed:
                try:
                    emergency = self.emergency_stop(self._session_id or "")
                    stop_confirmed = emergency.get("all_axes_stopped") is True
                except Exception as exc:  # noqa: BLE001
                    emergency = {"all_axes_stopped": False, "error": f"{type(exc).__name__}: {exc}"}
                if not stop_confirmed:
                    with self._lock:
                        self._control_owner_retained = True
            self._append_event("live_speed_cap_stop", {
                **details,
                "stop_confirmed": stop_confirmed,
                "emergency_stop": emergency,
            })
            raise SweepRuntimeError(
                f"live drive-speed safety cap exceeded on axis {axis}: "
                f"{abs(float(velocity)):.3f} > "
                f"{float(cap) + VELOCITY_CAP_READBACK_TOLERANCE_DPS + quantization_margin:.3f} degrees/second "
                f"(requested cap {float(cap):.3f}, readback tolerance "
                f"{VELOCITY_CAP_READBACK_TOLERANCE_DPS:.3f}, quantization margin "
                f"{quantization_margin:.3f})"
            )

    def _enforce_measured_encoder_speed_caps(
        self,
        samples: list[dict[str, Any]],
        moving_axes: Iterable[int],
        *,
        safety_velocity_caps_by_axis: dict[int, float] | None = None,
    ) -> None:
        """Use encoder displacement to enforce the cap at sub-RPM resolution."""

        expected_axes = set(moving_axes)
        if not expected_axes:
            return
        axes = self.motion_snapshot().get("axes", {})
        for sample in samples:
            axis = sample.get("axis")
            velocity = sample.get("encoder_velocity_degrees_per_second")
            if (
                axis not in expected_axes
                or sample.get("status") != "ok"
                or not isinstance(velocity, (int, float))
                or isinstance(velocity, bool)
                or not math.isfinite(float(velocity))
            ):
                continue
            axis_state = axes.get(str(axis), {})
            cap = (
                safety_velocity_caps_by_axis.get(axis)
                if safety_velocity_caps_by_axis is not None and axis in safety_velocity_caps_by_axis
                else axis_state.get("max_velocity_degrees_per_second")
            )
            quantization_margin = _encoder_velocity_quantization_margin_dps(
                sample.get("sample_interval_seconds"),
                axis_state.get("gear_reduction_ratio_motor_rev_per_platform_rev"),
            )
            if (
                not isinstance(cap, (int, float))
                or isinstance(cap, bool)
                or not math.isfinite(float(cap))
                or abs(float(velocity))
                <= float(cap) + VELOCITY_CAP_READBACK_TOLERANCE_DPS + quantization_margin
            ):
                continue

            details = {
                "axis": axis,
                "move_index": sample.get("move_index"),
                "sequence": sample.get("sequence"),
                "timestamp_utc": sample.get("timestamp_utc"),
                "measured_encoder_velocity_degrees_per_second": float(velocity),
                "configured_velocity_cap_degrees_per_second": float(cap),
                "readback_tolerance_degrees_per_second": VELOCITY_CAP_READBACK_TOLERANCE_DPS,
                "sample_quantization_margin_degrees_per_second": quantization_margin,
                "live_guard_threshold_degrees_per_second": (
                    float(cap) + VELOCITY_CAP_READBACK_TOLERANCE_DPS + quantization_margin
                ),
                "sample_interval_seconds": sample.get("sample_interval_seconds"),
                "tracking_error_degrees": sample.get("tracking_error_degrees"),
            }
            self._append_event("live_encoder_speed_cap_exceeded", details)
            stop_confirmed = self._stop_and_wait(self._session_id or "")
            emergency: dict[str, Any] | None = None
            if not stop_confirmed:
                try:
                    emergency = self.emergency_stop(self._session_id or "")
                    stop_confirmed = emergency.get("all_axes_stopped") is True
                except Exception as exc:  # noqa: BLE001
                    emergency = {"all_axes_stopped": False, "error": f"{type(exc).__name__}: {exc}"}
                if not stop_confirmed:
                    with self._lock:
                        self._control_owner_retained = True
            self._append_event("live_encoder_speed_cap_stop", {
                **details,
                "stop_confirmed": stop_confirmed,
                "emergency_stop": emergency,
            })
            raise SweepRuntimeError(
                f"live encoder-derived speed safety cap exceeded on axis {axis}: "
                f"{abs(float(velocity)):.3f} > "
                f"{float(cap) + VELOCITY_CAP_READBACK_TOLERANCE_DPS + quantization_margin:.3f} degrees/second "
                f"(requested cap {float(cap):.3f}, readback tolerance "
                f"{VELOCITY_CAP_READBACK_TOLERANCE_DPS:.3f}, count quantization margin "
                f"{quantization_margin:.3f})"
            )

    @staticmethod
    def _readback_guard_base_cap_dps(
        extra: dict[str, Any],
        *,
        move_stage: str | None = None,
    ) -> float | None:
        """Return the base cap before the readback guard applies its one-count margin."""
        if move_stage == "screening_positioning":
            positioning_cap = extra.get("positioning_velocity_cap_dps")
            if (
                isinstance(positioning_cap, (int, float))
                and not isinstance(positioning_cap, bool)
                and math.isfinite(float(positioning_cap))
            ):
                return float(positioning_cap)
        live_safety_cap = extra.get("live_safety_cap_dps")
        if (
            isinstance(live_safety_cap, (int, float))
            and not isinstance(live_safety_cap, bool)
            and math.isfinite(float(live_safety_cap))
        ):
            # Group metadata already includes the allowed readback margin; the
            # live guard adds that margin itself, so pass the base boundary.
            return max(
                0.0,
                float(live_safety_cap) - VELOCITY_CAP_READBACK_TOLERANCE_DPS,
            )

        velocity_cap = extra.get("velocity_cap_dps")
        if (
            isinstance(velocity_cap, (int, float))
            and not isinstance(velocity_cap, bool)
            and math.isfinite(float(velocity_cap))
        ):
            return float(velocity_cap)
        return None

    @staticmethod
    def _monotonic_to_utc(value: float, wall_origin: datetime, monotonic_origin: float) -> str:
        return datetime.fromtimestamp(
            wall_origin.timestamp() + value - monotonic_origin,
            tz=timezone.utc,
        ).isoformat(timespec="milliseconds")

    def _group_metrics(
        self,
        run_dir: Path,
        requested_rate_hz: int,
        extra: dict[str, Any],
        counter_baseline: dict[str, dict[str, Any]],
        *,
        move_results: list[dict[str, Any]] | None = None,
    ) -> dict[str, Any]:
        command_rows = _read_jsonl_objects(run_dir / "commands.jsonl")
        speed_rows = _read_jsonl_objects(run_dir / "drive-speed-readbacks.jsonl")
        encoder_rows = _read_jsonl_objects(run_dir / "encoder-readbacks.jsonl")
        intervals = []
        for axis in (1, 2):
            intervals.extend(_command_intervals([
                row for row in command_rows
                if row.get("axis") == axis and row.get("sequence") is not None and row.get("hold") is not True
            ]))
        requested_period_ms = 1000.0 / requested_rate_hz
        write_ms = [
            float(row["can_write_duration_ms"])
            for row in command_rows
            if row.get("sequence") is not None and row.get("can_write_duration_ms") is not None
        ]
        axis_metrics = {}
        all_speed_round_trip_ms: list[float] = []
        motion = self.motion_snapshot()
        for axis in (1, 2):
            state = motion["axes"][str(axis)]
            axis_commands = [
                row for row in command_rows
                if row.get("axis") == axis and row.get("sequence") is not None and row.get("hold") is not True
            ]
            axis_speed_samples = [row for row in speed_rows if row.get("axis") == axis]
            axis_speeds = [
                row
                for row in axis_speed_samples
                if row.get("status") != "read_error"
                and isinstance(row.get("velocity_degrees_per_second"), (int, float))
                and math.isfinite(float(row["velocity_degrees_per_second"]))
            ]
            axis_speed_errors = [
                row for row in axis_speed_samples if row.get("status") == "read_error"
            ]
            axis_encoders = [row for row in encoder_rows if row.get("axis") == axis]
            velocity_cap = extra.get("velocity_cap_dps")
            axis_motion_encoder_samples = [
                row for row in axis_encoders
                if row.get("sample_kind") == "motion_encoder"
            ]
            axis_motion_encoder_errors = [
                row for row in axis_motion_encoder_samples if row.get("status") == "read_error"
            ]
            axis_motion_encoder_valid = [
                row
                for row in axis_motion_encoder_samples
                if row.get("status") == "ok"
                and isinstance(row.get("encoder_velocity_degrees_per_second"), (int, float))
                and not isinstance(row.get("encoder_velocity_degrees_per_second"), bool)
                and math.isfinite(float(row["encoder_velocity_degrees_per_second"]))
            ]
            encoder_velocities = [
                float(row["encoder_velocity_degrees_per_second"])
                for row in axis_motion_encoder_valid
            ]
            encoder_velocity_errors = [
                float(row["velocity_error_degrees_per_second"])
                for row in axis_motion_encoder_valid
                if isinstance(row.get("velocity_error_degrees_per_second"), (int, float))
                and not isinstance(row.get("velocity_error_degrees_per_second"), bool)
                and math.isfinite(float(row["velocity_error_degrees_per_second"]))
            ]
            speed_round_trip_ms = [
                1000.0 * float(row["request_round_trip_seconds"])
                for row in axis_speed_samples
                if isinstance(row.get("request_round_trip_seconds"), (int, float))
                and math.isfinite(float(row["request_round_trip_seconds"]))
                and row.get("status") != "read_error"
            ]
            speed_error_round_trip_ms = [
                1000.0 * float(row["request_round_trip_seconds"])
                for row in axis_speed_errors
                if isinstance(row.get("request_round_trip_seconds"), (int, float))
                and math.isfinite(float(row["request_round_trip_seconds"]))
            ]
            all_speed_round_trip_ms.extend(speed_round_trip_ms)
            encoder_metrics = self._encoder_endpoint_metrics(axis_commands, axis_encoders)
            velocities = [abs(float(row["velocity_degrees_per_second"])) for row in axis_speeds]
            axis_intervals = _command_intervals(axis_commands)
            planned_peaks = [
                abs(float(row["velocity_degrees_per_second"]))
                for row in axis_commands
                if row.get("velocity_degrees_per_second") is not None
            ]
            planned_accelerations = [
                abs(float(row["planned_acceleration_degrees_per_second_squared"]))
                for row in axis_commands
                if row.get("planned_acceleration_degrees_per_second_squared") is not None
            ]
            planned_jerks = [
                abs(float(row["planned_jerk_degrees_per_second_cubed"]))
                for row in axis_commands
                if row.get("planned_jerk_degrees_per_second_cubed") is not None
            ]
            planned_peak_by_move: dict[int, float] = {}
            for row in axis_commands:
                move_index = row.get("move_index")
                velocity = row.get("velocity_degrees_per_second")
                if (
                    isinstance(move_index, int)
                    and not isinstance(move_index, bool)
                    and isinstance(velocity, (int, float))
                    and not isinstance(velocity, bool)
                    and math.isfinite(float(velocity))
                ):
                    planned_peak_by_move[move_index] = max(
                        planned_peak_by_move.get(move_index, 0.0),
                        abs(float(velocity)),
                    )
            drive_peak_by_move: dict[int, float] = {}
            for row in axis_speeds:
                move_index = row.get("move_index")
                velocity = row.get("velocity_degrees_per_second")
                if (
                    isinstance(move_index, int)
                    and not isinstance(move_index, bool)
                    and isinstance(velocity, (int, float))
                    and not isinstance(velocity, bool)
                    and math.isfinite(float(velocity))
                ):
                    drive_peak_by_move[move_index] = max(
                        drive_peak_by_move.get(move_index, 0.0),
                        abs(float(velocity)),
                    )
            encoder_peak_by_move: dict[int, float] = {}
            encoder_peak_quantization_margin_by_move: dict[int, float] = {}
            encoder_plateau_samples_by_move: dict[int, int] = {}
            for row in axis_motion_encoder_valid:
                move_index = row.get("move_index")
                velocity = row.get("encoder_velocity_degrees_per_second")
                planned_velocity = row.get("planned_velocity_degrees_per_second")
                if (
                    isinstance(move_index, int)
                    and not isinstance(move_index, bool)
                    and isinstance(velocity, (int, float))
                    and not isinstance(velocity, bool)
                    and math.isfinite(float(velocity))
                ):
                    measured_peak = abs(float(velocity))
                    previous_peak = encoder_peak_by_move.get(move_index, 0.0)
                    if measured_peak >= previous_peak:
                        encoder_peak_by_move[move_index] = measured_peak
                        encoder_peak_quantization_margin_by_move[move_index] = (
                            _encoder_velocity_quantization_margin_dps(
                                row.get("sample_interval_seconds"),
                                state.get("gear_reduction_ratio_motor_rev_per_platform_rev"),
                            )
                        )
                    if (
                        isinstance(velocity_cap, (int, float))
                        and isinstance(planned_velocity, (int, float))
                        and not isinstance(planned_velocity, bool)
                        and math.isfinite(float(planned_velocity))
                        and abs(float(planned_velocity)) >= 0.9 * float(velocity_cap)
                    ):
                        encoder_plateau_samples_by_move[move_index] = (
                            encoder_plateau_samples_by_move.get(move_index, 0) + 1
                        )
            move_stage_by_index = {
                move.get("move_index"): move.get("move_stage")
                for move in move_results or []
                if isinstance(move.get("move_index"), int)
                and not isinstance(move.get("move_index"), bool)
                and isinstance(move.get("move_stage"), str)
            }
            cap_move_checks = []
            if move_stage_by_index and isinstance(velocity_cap, (int, float)):
                for move_index in sorted(move_stage_by_index):
                    planned_peak = planned_peak_by_move.get(move_index)
                    drive_peak = drive_peak_by_move.get(move_index)
                    encoder_peak = encoder_peak_by_move.get(move_index)
                    encoder_plateau_sample_count = encoder_plateau_samples_by_move.get(move_index, 0)
                    encoder_peak_quantization_margin = encoder_peak_quantization_margin_by_move.get(
                        move_index,
                        0.0,
                    )
                    move_stage = move_stage_by_index[move_index]
                    planned_cap_reached = (
                        planned_peak is not None
                        and planned_peak >= float(velocity_cap) - 1e-3
                    )
                    attainment_required = (
                        planned_cap_reached and move_stage != "screening_positioning"
                    )
                    measured_cap_peak = (
                        encoder_peak
                        if extra.get("encoder_velocity_evidence_required") is True
                        else drive_peak
                    )
                    within_cap_band = (
                        isinstance(measured_cap_peak, (int, float))
                        and not isinstance(measured_cap_peak, bool)
                        and math.isfinite(float(measured_cap_peak))
                        and float(measured_cap_peak)
                        >= float(velocity_cap) - VELOCITY_CAP_READBACK_TOLERANCE_DPS
                        and float(measured_cap_peak)
                        <= float(velocity_cap)
                        + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                        + (
                            encoder_peak_quantization_margin
                            if extra.get("encoder_velocity_evidence_required") is True
                            else 0.0
                        )
                    )
                    encoder_evidence_complete = (
                        extra.get("encoder_velocity_evidence_required") is not True
                        or encoder_plateau_sample_count >= 2
                    )
                    move_check = {
                        "move_index": move_index,
                        "move_stage": move_stage,
                        "planned_peak_velocity_dps": planned_peak,
                        "planned_velocity_cap_reached": planned_cap_reached,
                        "drive_readback_peak_velocity_dps": drive_peak,
                        "attainment_required": attainment_required,
                        "attainment_passed": (
                            within_cap_band and encoder_evidence_complete
                            if attainment_required
                            else None
                        ),
                    }
                    if extra.get("encoder_velocity_evidence_required") is True:
                        move_check.update({
                            "encoder_velocity_peak_dps": encoder_peak,
                            "encoder_velocity_plateau_sample_count": encoder_plateau_sample_count,
                            "encoder_peak_quantization_margin_dps": encoder_peak_quantization_margin,
                            "encoder_cap_attainment_upper_bound_dps": (
                                None
                                if not isinstance(velocity_cap, (int, float))
                                else float(velocity_cap)
                                + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                                + encoder_peak_quantization_margin
                            ),
                        })
                    cap_move_checks.append(move_check)
            encoder_peak_sample = max(
                axis_motion_encoder_valid,
                key=lambda row: abs(float(row["encoder_velocity_degrees_per_second"])),
                default=None,
            )
            encoder_peak_quantization_margin = (
                0.0
                if encoder_peak_sample is None
                else _encoder_velocity_quantization_margin_dps(
                    encoder_peak_sample.get("sample_interval_seconds"),
                    state.get("gear_reduction_ratio_motor_rev_per_platform_rev"),
                )
            )
            baseline = counter_baseline[str(axis)]
            due_delta = max(0, int(state.get("due_tick_count", 0)) - int(baseline.get("due_tick_count", 0)))
            writes_delta = max(
                0,
                int(state.get("successful_f5_write_count", 0))
                - int(baseline.get("successful_f5_write_count", 0)),
            )
            missed_delta = max(
                0,
                int(state.get("missed_deadline_count", 0))
                - int(baseline.get("missed_deadline_count", 0)),
            )
            write_errors_delta = max(
                0,
                int(state.get("f5_write_error_count", 0))
                - int(baseline.get("f5_write_error_count", 0)),
            )
            axis_metrics[str(axis)] = {
                "f5_command_count": len(axis_commands),
                "drive_speed_readback_count": len(axis_speeds),
                "drive_speed_readback_error_count": len(axis_speed_errors),
                "drive_speed_readback_error_ratio": (
                    None
                    if not axis_speed_samples
                    else len(axis_speed_errors) / len(axis_speed_samples)
                ),
                "drive_speed_readback_round_trip_ms": _distribution(speed_round_trip_ms),
                "drive_speed_readback_error_round_trip_ms": _distribution(speed_error_round_trip_ms),
                "encoder_settling_readback_count": len(axis_encoders),
                "encoder_motion_readback_count": len(axis_motion_encoder_valid),
                "encoder_motion_readback_error_count": len(axis_motion_encoder_errors),
                "encoder_velocity_degrees_per_second": _distribution(encoder_velocities),
                "encoder_velocity_peak_degrees_per_second": max(
                    (abs(value) for value in encoder_velocities),
                    default=None,
                ),
                "encoder_velocity_peak_quantization_margin_dps": encoder_peak_quantization_margin,
                "encoder_velocity_error_degrees_per_second": _distribution(encoder_velocity_errors),
                "encoder_tracking_error_peak_degrees": encoder_metrics.get(
                    "encoder_peak_tracking_error_degrees"
                ),
                "encoder_velocity_evidence_required": (
                    extra.get("encoder_velocity_evidence_required") is True
                ),
                "encoder_velocity_evidence_complete": (
                    all(
                        check.get("encoder_velocity_plateau_sample_count", 0) >= 2
                        and check.get("encoder_velocity_peak_dps") is not None
                        for check in cap_move_checks
                        if check.get("attainment_required") is True
                    )
                    and any(check.get("attainment_required") is True for check in cap_move_checks)
                    if extra.get("encoder_velocity_evidence_required") is True
                    else None
                ),
                "measured_update_rate_hz": self._rate_hz(axis_commands),
                "update_interval_ms": _distribution(axis_intervals),
                "planned_peak_velocity_dps": max(planned_peaks, default=0.0),
                "velocity_cap_move_checks": cap_move_checks,
                "planned_peak_acceleration_dps2": max(planned_accelerations, default=0.0),
                "planned_peak_jerk_dps3": max(planned_jerks, default=0.0),
                "velocity_cap_dps": extra.get("velocity_cap_dps"),
                "velocity_cap_readback_tolerance_dps": (
                    None
                    if extra.get("velocity_cap_dps") is None
                    else VELOCITY_CAP_READBACK_TOLERANCE_DPS
                ),
                "velocity_cap_minimum_attainment_dps": (
                    None
                    if extra.get("velocity_cap_dps") is None
                    else max(
                        0.0,
                        float(extra["velocity_cap_dps"])
                        - VELOCITY_CAP_READBACK_TOLERANCE_DPS,
                    )
                ),
                "velocity_cap_maximum_accepted_readback_dps": (
                    None
                    if extra.get("velocity_cap_dps") is None
                    else float(extra["velocity_cap_dps"])
                    + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                ),
                "configured_max_velocity_dps": state.get("max_velocity_degrees_per_second"),
                "configured_max_acceleration_dps2": state.get("max_acceleration_degrees_per_second_squared"),
                "configured_max_jerk_dps3": state.get("max_jerk_degrees_per_second_cubed"),
                "motor_subdivision": state.get("motor_subdivision"),
                "f5_speed_command_scale": state.get("f5_speed_command_scale"),
                "f5_speed_limit_rpm": state.get("f5_speed_limit_rpm"),
                "f5_speed_command_value": state.get("f5_speed_command_value"),
                "f5_effective_speed_limit_motor_rpm": state.get("f5_effective_speed_limit_motor_rpm"),
                "f5_effective_speed_limit_degrees_per_second": state.get(
                    "f5_effective_speed_limit_degrees_per_second"
                ),
                "f5_acceleration_parameter": state.get("f5_acceleration_parameter"),
                "endpoint_correction_count": state.get("endpoint_correction_count", 0),
                "endpoint_correction_last_error_degrees": state.get(
                    "endpoint_correction_last_error_degrees"
                ),
                "planned_velocity_cap_reached": (
                    None
                    if extra.get("velocity_cap_dps") is None
                    else max(planned_peaks, default=0.0)
                    >= float(extra["velocity_cap_dps"])
                ),
                "velocity_cap_reached": (
                    None
                    if velocity_cap is None
                    else (
                        bool([check for check in cap_move_checks if check["attainment_required"]])
                        and all(
                            check["attainment_passed"] is True
                            for check in cap_move_checks
                            if check["attainment_required"]
                        )
                        if move_stage_by_index
                        else (
                            abs(max(velocities, default=0.0) - float(velocity_cap))
                            <= VELOCITY_CAP_READBACK_TOLERANCE_DPS
                            if velocities
                            else None
                        )
                    )
                ),
                "drive_readback_peak_velocity_dps": max(velocities, default=0.0),
                **encoder_metrics,
                "due_tick_count": due_delta,
                "successful_f5_write_count": writes_delta,
                "command_loss_ratio": None if due_delta == 0 else max(0.0, due_delta - writes_delta) / due_delta,
                "deadline_miss_ratio": None if due_delta == 0 else missed_delta / due_delta,
                "f5_write_error_count": write_errors_delta,
                "busy_tick_count": max(
                    0,
                    int(state.get("busy_tick_count", 0)) - int(baseline.get("busy_tick_count", 0)),
                ),
                "missed_deadline_count": missed_delta,
            }
        return {
            "requested_update_rate_hz": requested_rate_hz,
            "requested_period_ms": requested_period_ms,
            "f5_command_count": len(command_rows),
            "drive_speed_readback_count": sum(
                axis_metrics[str(axis)]["drive_speed_readback_count"] for axis in (1, 2)
            ),
            "drive_speed_readback_error_count": sum(
                axis_metrics[str(axis)]["drive_speed_readback_error_count"] for axis in (1, 2)
            ),
            "drive_speed_readback_round_trip_ms": _distribution(all_speed_round_trip_ms),
            "encoder_settling_readback_count": len(encoder_rows),
            "update_interval_ms": _distribution(intervals),
            "can_write_duration_ms": _distribution(write_ms),
            "measured_update_rate_hz": min(
                (
                    axis_metrics[str(axis)]["measured_update_rate_hz"]
                    for axis in (1, 2)
                    if axis_metrics[str(axis)]["measured_update_rate_hz"] is not None
                ),
                default=None,
            ),
            "axes": axis_metrics,
            "video_recording": False,
            **extra,
        }

    @staticmethod
    def _rate_hz(rows: list[dict[str, Any]]) -> float | None:
        rates = []
        grouped: dict[Any, list[float]] = {}
        for row in rows:
            if row.get("monotonic") is None or row.get("sequence") is None or row.get("hold") is True:
                continue
            grouped.setdefault(row.get("move_index"), []).append(float(row["monotonic"]))
        for times in grouped.values():
            ordered = sorted(times)
            if len(ordered) >= 2 and ordered[-1] > ordered[0]:
                rates.append((len(ordered) - 1) / (ordered[-1] - ordered[0]))
        return statistics.fmean(rates) if rates else None

    @staticmethod
    def _rate_verdict(group: dict[str, Any], rate_hz: int) -> dict[str, Any]:
        metrics = group["metrics"]
        period_ms = 1000.0 / rate_hz
        checked_axes = (int(group["axis"]),) if group.get("axis") in (1, 2) else (1, 2)
        checks = []
        for axis in checked_axes:
            data = metrics["axes"][str(axis)]
            distribution = data["update_interval_ms"] or {}
            measured = data["measured_update_rate_hz"]
            velocity_cap = group.get("velocity_cap_dps")
            drive_peak = data.get("drive_readback_peak_velocity_dps")
            move_cap_checks = data.get("velocity_cap_move_checks")
            required_move_checks = (
                [
                    move_check
                    for move_check in move_cap_checks
                    if isinstance(move_check, dict)
                    and move_check.get("attainment_required") is True
                ]
                if isinstance(move_cap_checks, list)
                else []
            )
            has_move_scoped_cap_evidence = isinstance(move_cap_checks, list)
            cap_attainment_for_axis = (
                True
                if velocity_cap is None
                else (
                    bool(required_move_checks)
                    and all(
                        move_check.get("attainment_passed") is True
                        for move_check in required_move_checks
                    )
                    if has_move_scoped_cap_evidence
                    else (
                        isinstance(drive_peak, (int, float))
                        and not isinstance(drive_peak, bool)
                        and math.isfinite(float(drive_peak))
                        and abs(float(drive_peak) - float(velocity_cap))
                        <= VELOCITY_CAP_READBACK_TOLERANCE_DPS
                    )
                )
            )
            endpoint_error = data.get("encoder_endpoint_error_degrees")
            endpoint_data_complete = (
                data.get("encoder_endpoint_coverage_complete") is True
                and data.get("encoder_endpoint_move_count", 0) >= 1
                and isinstance(endpoint_error, (int, float))
                and not isinstance(endpoint_error, bool)
                and math.isfinite(float(endpoint_error))
            )
            live_safety_cap = group.get("live_safety_cap_dps")
            if live_safety_cap is None and velocity_cap is not None:
                live_safety_cap = (
                    float(velocity_cap) + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                )
            quantization_margins = group.get(
                "drive_speed_readback_resolution_margin_dps_by_axis",
                {},
            )
            quantization_margin = (
                float(quantization_margins.get(axis, 0.0))
                if isinstance(quantization_margins, dict)
                else 0.0
            )
            drive_readback_guard = (
                None
                if live_safety_cap is None
                else float(live_safety_cap) + quantization_margin
            )
            encoder_peak = data.get("encoder_velocity_peak_degrees_per_second")
            encoder_evidence_required = data.get("encoder_velocity_evidence_required") is True
            encoder_quantization_margin = data.get(
                "encoder_velocity_peak_quantization_margin_dps",
                0.0,
            )
            if (
                isinstance(encoder_quantization_margin, bool)
                or not isinstance(encoder_quantization_margin, (int, float))
                or not math.isfinite(float(encoder_quantization_margin))
                or float(encoder_quantization_margin) < 0.0
            ):
                encoder_quantization_margin = 0.0
            encoder_live_safety_guard = (
                None
                if live_safety_cap is None
                else float(live_safety_cap) + float(encoder_quantization_margin)
            )
            encoder_evidence_complete = (
                data.get("encoder_velocity_evidence_complete") is True
                if encoder_evidence_required
                else True
            )
            encoder_within_live_envelope = (
                True
                if not encoder_evidence_required
                else (
                    isinstance(encoder_peak, (int, float))
                    and not isinstance(encoder_peak, bool)
                    and math.isfinite(float(encoder_peak))
                    and isinstance(live_safety_cap, (int, float))
                    and not isinstance(live_safety_cap, bool)
                    and math.isfinite(float(live_safety_cap))
                    and encoder_live_safety_guard is not None
                    and float(encoder_peak) <= encoder_live_safety_guard
                )
            )
            checks.append({
                "axis": axis,
                "drive_peak_within_1_dps_of_velocity_cap": cap_attainment_for_axis,
                "encoder_peak_within_1_dps_of_velocity_cap": (
                    cap_attainment_for_axis if encoder_evidence_required else None
                ),
                "cap_attainment_trials": required_move_checks,
                "cap_attainment_trial_count": len(required_move_checks),
                "rate_at_least_90_percent": measured is not None and measured >= 0.9 * rate_hz,
                "p95_interval_within_1_5_periods": distribution.get("p95") is not None and distribution["p95"] <= 1.5 * period_ms,
                "command_loss_at_most_5_percent": data["command_loss_ratio"] is not None and data["command_loss_ratio"] <= 0.05,
                "deadline_misses_at_most_1_percent": data["deadline_miss_ratio"] is not None and data["deadline_miss_ratio"] <= 0.01,
                "f5_position_commands_present": data["f5_command_count"] >= 1,
                "drive_speed_readback_present": data["drive_speed_readback_count"] >= 1,
                "drive_speed_readback_error_free": data.get("drive_speed_readback_error_count", 0) == 0,
                "drive_readback_within_cap_plus_1_dps": (
                    True
                    if velocity_cap is None
                    else (
                        isinstance(drive_peak, (int, float))
                        and not isinstance(drive_peak, bool)
                        and math.isfinite(float(drive_peak))
                        and float(drive_peak)
                        <= float(velocity_cap) + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                    )
                ),
                "drive_readback_within_live_safety_envelope": (
                    True
                    if live_safety_cap is None
                    else (
                        isinstance(drive_peak, (int, float))
                        and not isinstance(drive_peak, bool)
                        and math.isfinite(float(drive_peak))
                        and isinstance(live_safety_cap, (int, float))
                        and not isinstance(live_safety_cap, bool)
                        and math.isfinite(float(live_safety_cap))
                        and drive_readback_guard is not None
                        and float(drive_peak) <= drive_readback_guard
                    )
                ),
                "drive_readback_quantization_margin_dps": quantization_margin,
                "drive_readback_guard_dps": drive_readback_guard,
                "encoder_velocity_within_live_safety_envelope": encoder_within_live_envelope,
                "encoder_velocity_quantization_margin_dps": encoder_quantization_margin,
                "encoder_velocity_live_guard_dps": encoder_live_safety_guard,
                "encoder_velocity_evidence_complete": encoder_evidence_complete,
                "encoder_velocity_peak_dps": encoder_peak,
                "live_safety_cap_dps": live_safety_cap,
                "no_f5_write_errors": data["f5_write_error_count"] == 0,
                "encoder_endpoint_data_complete": endpoint_data_complete,
                "position_accuracy_within_0_20_degrees": (
                    endpoint_data_complete and float(endpoint_error) <= 0.20
                ),
            })
        quality_checks = (
            "rate_at_least_90_percent",
            "p95_interval_within_1_5_periods",
            "command_loss_at_most_5_percent",
            "deadline_misses_at_most_1_percent",
            "drive_speed_readback_error_free",
        )
        safety_data_checks = (
            "f5_position_commands_present",
            "drive_speed_readback_present",
            "no_f5_write_errors",
            "encoder_endpoint_data_complete",
            "encoder_motion_evidence_complete",
            "encoder_motion_readback_error_free",
        )
        for check in checks:
            data = metrics["axes"][str(check["axis"])]
            check["encoder_motion_evidence_complete"] = (
                check["encoder_velocity_evidence_complete"]
                if data.get("encoder_velocity_evidence_required") is True
                else True
            )
            check["encoder_motion_readback_error_free"] = (
                data.get("encoder_motion_readback_error_count", 0) == 0
                if data.get("encoder_velocity_evidence_required") is True
                else True
            )
        timing_quality_passed = all(
            check[key] for check in checks for key in quality_checks
        )
        safety_data_passed = all(
            check[key] for check in checks for key in safety_data_checks
        )
        operational_safety_passed = all(
            check["drive_readback_within_live_safety_envelope"]
            and check["encoder_velocity_within_live_safety_envelope"]
            for check in checks
        )
        cap_attainment_passed = all(
            check["drive_peak_within_1_dps_of_velocity_cap"] for check in checks
        )
        position_accuracy_passed = all(
            check["position_accuracy_within_0_20_degrees"] for check in checks
        )
        return {
            "passed": (
                timing_quality_passed
                and safety_data_passed
                and operational_safety_passed
                and cap_attainment_passed
                and position_accuracy_passed
            ),
            "timing_quality_passed": timing_quality_passed,
            "safety_data_passed": safety_data_passed,
            "operational_safety_passed": operational_safety_passed,
            "cap_attainment_passed": cap_attainment_passed,
            "position_accuracy_passed": position_accuracy_passed,
            "checks_by_axis": checks,
        }

    @staticmethod
    def _rate_has_error_free_drive_readbacks(verdict: dict[str, Any]) -> bool:
        checks = verdict.get("checks_by_axis")
        return (
            isinstance(checks, list)
            and bool(checks)
            and all(
                isinstance(check, dict)
                and check.get("drive_speed_readback_error_free") is True
                for check in checks
            )
        )

    def _record_group_gate_outcome(
        self,
        group: dict[str, Any],
        *,
        phase: str,
        has_following_group: bool,
    ) -> None:
        verdict = group.get("rate_verdict")
        if not isinstance(verdict, dict):
            raise SweepRuntimeError(f"group {group.get('group_id')} has no rate verdict")
        if (
            verdict.get("safety_data_passed") is not True
            or verdict.get("operational_safety_passed") is not True
        ):
            failed_checks = [
                f"axis {check.get('axis')}: {key}"
                for check in verdict.get("checks_by_axis", [])
                if isinstance(check, dict)
                for key in (
                    "f5_position_commands_present",
                    "drive_speed_readback_present",
                    "drive_readback_within_live_safety_envelope",
                    "no_f5_write_errors",
                    "encoder_endpoint_data_complete",
                    "encoder_motion_evidence_complete",
                    "encoder_motion_readback_error_free",
                )
                if check.get(key) is not True
            ]
            self._append_event("safety_data_gate_failed", {
                "group_id": group.get("group_id"),
                "phase": phase,
                "failed_checks": failed_checks,
                "rate_verdict": verdict,
            })
            raise SweepRuntimeError(
                f"safety/data-integrity gate failed for {group.get('group_id')}: "
                + (", ".join(failed_checks) or "incomplete safety verdict")
            )
        if verdict.get("cap_attainment_passed") is not True:
            misses = [
                {
                    "axis": check.get("axis"),
                    "velocity_cap_dps": group.get("velocity_cap_dps"),
                    "required_peak_dps": (
                        None
                        if group.get("velocity_cap_dps") is None
                        else max(
                            0.0,
                            float(group["velocity_cap_dps"])
                            - VELOCITY_CAP_READBACK_TOLERANCE_DPS,
                        )
                    ),
                    "measured_peak_dps": group.get("metrics", {}).get("axes", {}).get(
                        str(check.get("axis")), {}
                    ).get(
                        "encoder_velocity_peak_degrees_per_second"
                        if check.get("encoder_peak_within_1_dps_of_velocity_cap") is not None
                        else "drive_readback_peak_velocity_dps"
                    ),
                    "failed_trials": [
                        move_check
                        for move_check in check.get("cap_attainment_trials", [])
                        if isinstance(move_check, dict)
                        and move_check.get("attainment_passed") is not True
                    ],
                }
                for check in verdict.get("checks_by_axis", [])
                if isinstance(check, dict)
                and check.get("drive_peak_within_1_dps_of_velocity_cap") is not True
            ]
            over_cap_misses = [
                item for item in misses
                if (
                    any(
                        isinstance(move_check.get("drive_readback_peak_velocity_dps"), (int, float))
                        and isinstance(group.get("velocity_cap_dps"), (int, float))
                        and float(move_check["drive_readback_peak_velocity_dps"])
                        > float(group["velocity_cap_dps"])
                        + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                        for move_check in item.get("failed_trials", [])
                        if isinstance(move_check, dict)
                    )
                    or (
                        not item.get("failed_trials")
                        and isinstance(item.get("measured_peak_dps"), (int, float))
                        and isinstance(group.get("velocity_cap_dps"), (int, float))
                        and float(item["measured_peak_dps"])
                        > float(group["velocity_cap_dps"])
                        + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                    )
                )
            ]
            self._append_event(
                "velocity_cap_exceeded_within_safety_envelope"
                if over_cap_misses else "velocity_cap_not_reached",
                {
                    "group_id": group.get("group_id"),
                    "phase": phase,
                    "continued_to_next_group": has_following_group,
                    "minimum_peak_dps": (
                        None
                        if group.get("velocity_cap_dps") is None
                        else max(
                            0.0,
                            float(group["velocity_cap_dps"])
                            - VELOCITY_CAP_READBACK_TOLERANCE_DPS,
                        )
                    ),
                    "maximum_peak_dps": (
                        None
                        if group.get("velocity_cap_dps") is None
                        else float(group["velocity_cap_dps"])
                        + VELOCITY_CAP_READBACK_TOLERANCE_DPS
                    ),
                    "live_safety_cap_dps": group.get("live_safety_cap_dps"),
                    "misses": misses,
                    "rate_verdict": verdict,
                },
            )
        if verdict.get("position_accuracy_passed") is not True:
            accuracy_misses = [
                {
                    "axis": check.get("axis"),
                    "maximum_endpoint_error_degrees": group.get("metrics", {})
                    .get("axes", {})
                    .get(str(check.get("axis")), {})
                    .get("encoder_endpoint_error_degrees"),
                    "required_maximum_error_degrees": 0.20,
                }
                for check in verdict.get("checks_by_axis", [])
                if isinstance(check, dict)
                and check.get("position_accuracy_within_0_20_degrees") is not True
            ]
            self._append_event("position_accuracy_miss_recorded", {
                "group_id": group.get("group_id"),
                "phase": phase,
                "continued_to_next_group": has_following_group,
                "misses": accuracy_misses,
                "rate_verdict": verdict,
            })
        if verdict.get("timing_quality_passed") is not True:
            self._append_event("timing_quality_miss_recorded", {
                "group_id": group.get("group_id"),
                "phase": phase,
                "continued_to_next_group": has_following_group,
                "axis": group.get("axis"),
                "velocity_cap_dps": group.get("velocity_cap_dps"),
                "requested_update_rate_hz": group.get("metrics", {}).get("requested_update_rate_hz"),
                "rate_verdict": verdict,
            })

    @staticmethod
    def _summary_for_archive(group: dict[str, Any]) -> dict[str, Any]:
        return {
            "schema": "pan-tilt-gimbal.motion-speed-ladder.group.v1",
            "group_id": group["group_id"],
            "requested_update_rate_hz": group["metrics"].get("requested_update_rate_hz"),
            "label": group["label"],
            "started_at_utc": group["started_at_utc"],
            "started_monotonic": group["started_monotonic"],
            "ended_at_utc": group["ended_at_utc"],
            "ended_monotonic": group["ended_monotonic"],
            "elapsed_seconds": group["elapsed_seconds"],
            "moves": group["moves"],
            "metrics": group["metrics"],
            "rate_verdict": group.get("rate_verdict"),
            "error": group.get("error"),
            **{key: value for key, value in group.items() if key not in {
                "run_dir", "group_id", "label", "started_at_utc", "started_monotonic",
                "ended_at_utc", "ended_monotonic", "elapsed_seconds", "moves", "metrics",
                "rate_verdict", "error",
            }},
        }

    def _group_finished(self, group: dict[str, Any]) -> None:
        metrics = group["metrics"]
        latest = {
            "group_id": group["group_id"],
            "label": group["label"],
            "passed": group["rate_verdict"]["passed"],
            "timing_quality_passed": group["rate_verdict"]["timing_quality_passed"],
            "safety_data_passed": group["rate_verdict"]["safety_data_passed"],
            "cap_attainment_passed": group["rate_verdict"].get("cap_attainment_passed"),
            "position_accuracy_passed": group["rate_verdict"].get("position_accuracy_passed"),
            "rate_verdict": group["rate_verdict"],
            "metrics": metrics,
            "velocity_cap_dps": group.get("velocity_cap_dps"),
            "axis": group.get("axis"),
        }
        with self._lock:
            self._groups_finished += 1
            self._last_group_result = latest
            self._current = {"group_id": group["group_id"], "state": "complete", "passed": latest["passed"]}
        self._append_event("group_finished", {"group_id": group["group_id"], "result": latest})

    def _set_state(self, state: str) -> None:
        with self._lock:
            self._state = state
        self._append_event("state_changed", {"state": state})

    def _any_motion_active(self) -> bool:
        snapshot = self.motion_snapshot()
        return any(
            state.get("state") in {"moving", "stopping", "settling"}
            for state in snapshot.get("axes", {}).values()
        )

    def _faulted_axes(self) -> list[int]:
        axes = self.motion_snapshot().get("axes", {})
        return sorted(
            int(node_id)
            for node_id, state in axes.items()
            if isinstance(state, dict) and state.get("state") == "fault"
        )

    def _stop_and_wait(self, session_id: str) -> bool:
        try:
            before_stop = self.motion_snapshot()
            path_state = (before_stop.get("coordinated_path") or {}).get("state")
            self.stop_motion(session_id)
            after_stop = self.motion_snapshot()
        except Exception as exc:  # noqa: BLE001
            self._append_event("smooth_stop_request_failed", {"error": f"{type(exc).__name__}: {exc}"})
            return False
        tracked_axes = {
            int(node_id)
            for node_id, state in after_stop.get("axes", {}).items()
            if isinstance(state, dict)
            and state.get("reference_captured") is True
            and state.get("state") in {"moving", "stopping", "settling"}
        }
        if path_state in {"running", "stopping", "awaiting_encoder_settle"}:
            tracked_axes.update(
                int(node_id)
                for node_id, state in after_stop.get("axes", {}).items()
                if isinstance(state, dict) and state.get("reference_captured") is True
            )
        if not tracked_axes:
            return not any(
                state.get("state") in {"moving", "stopping", "settling"}
                for state in after_stop.get("axes", {}).values()
                if isinstance(state, dict)
            )
        deadline = time.monotonic() + MOTION_SETTLE_TIMEOUT_SECONDS
        while time.monotonic() < deadline:
            axis_snapshots = {
                int(node_id): state
                for node_id, state in self.motion_snapshot().get("axes", {}).items()
                if int(node_id) in tracked_axes
                and state.get("reference_captured") is True
            }
            states = [state.get("state") for state in axis_snapshots.values()]
            if any(value == "fault" for value in states):
                return False
            stationary = set(axis_snapshots) == tracked_axes
            for state in axis_snapshots.values():
                speed = state.get("tracking_speed_degrees_per_second")
                age = state.get("feedback_age_seconds")
                feedback_samples = state.get("stationary_feedback_samples")
                remaining = state.get("trajectory_remaining_seconds")
                velocity = state.get("planned_velocity_degrees_per_second")
                acceleration = state.get("planned_acceleration_degrees_per_second_squared")
                jerk = state.get("planned_jerk_degrees_per_second_cubed")
                values = (speed, age, feedback_samples, remaining, velocity, acceleration, jerk)
                if (
                    state.get("state") not in {"settling", "settled"}
                    or any(
                        not isinstance(value, (int, float))
                        or isinstance(value, bool)
                        or not math.isfinite(float(value))
                        for value in values
                    )
                    or abs(float(speed)) > POSITION_SETTLE_VELOCITY_EPSILON_DPS
                    or float(age) < 0.0
                    or float(age) > STOP_FEEDBACK_MAX_AGE_SECONDS
                    or float(feedback_samples) < STOP_FEEDBACK_REQUIRED_SAMPLES
                    or float(remaining) > 1e-3
                    or abs(float(velocity)) > POSITION_SETTLE_VELOCITY_EPSILON_DPS
                    or abs(float(acceleration)) > POSITION_SETTLE_ACCELERATION_EPSILON_DPS2
                    or abs(float(jerk)) > POSITION_SETTLE_JERK_EPSILON_DPS3
                ):
                    stationary = False
                    break
            if stationary:
                return True
            time.sleep(MOTION_STATUS_POLL_INTERVAL_SECONDS)
        return False

    def _close_active_capture(self) -> None:
        active = self._active_capture
        if active is None:
            return
        run_id, metadata, run_dir, capture_start = active
        try:
            end = self.imu_capture("stop", run_id, self._session_id or "", metadata)
            if end.get("state") != "complete" or end.get("run_id") != run_id:
                raise SweepRuntimeError(f"active IMU capture close was not confirmed: {end}")
            start_path = run_dir / "imu.jsonl"
            if not start_path.exists():
                source = Path(str(capture_start.get("path", "")))
                if source.is_file():
                    _archive_capture(source, start_path, end)
                else:
                    raise SweepRuntimeError("active IMU capture source is unavailable")
        except Exception as exc:  # noqa: BLE001
            self._append_event("active_imu_capture_close_failed", {"error": f"{type(exc).__name__}: {exc}"})
        finally:
            self._active_capture = None

    def _close_events(self) -> None:
        with self._events_lock:
            events = self._events
            self._events = None
            if events is not None:
                try:
                    events.flush()
                    os.fsync(events.fileno())
                finally:
                    events.close()

    def _finalize_archive(self, session_dir: Path, state: str, started_at: float, error: str | None) -> None:
        files = []
        for path in sorted(session_dir.rglob("*")):
            if path.is_symlink():
                raise SweepRuntimeError(f"symlink is not allowed in research archive: {path}")
            if not path.is_file() or path.name in {"manifest.json", "SHA256SUMS", "manifest.sha256"}:
                continue
            files.append({
                "path": path.relative_to(session_dir).as_posix(),
                "bytes": path.stat().st_size,
                "sha256": sha256_file(path),
            })
        sums = session_dir / "SHA256SUMS"
        with sums.open("x", encoding="utf-8") as output:
            for item in files:
                output.write(f"{item['sha256']}  {item['path']}  {item['bytes']} bytes\n")
            output.flush()
            os.fsync(output.fileno())
        manifest = {
            "schema": "pan-tilt-gimbal.motion-speed-ladder.archive.v1",
            "session_id": self._session_id,
            "seed": self._seed,
            "state": state,
            "error": error,
            "created_at_utc": self._started_utc,
            "finalized_at_utc": _utc_now(),
            "elapsed_seconds": round(time.monotonic() - started_at, 6),
            "planned_groups": self._groups_planned,
            "finished_groups": self._groups_finished,
            "selected_update_rate_hz": self._selected_update_rate_hz,
            "qualification_session_id": self._qualification_session_id,
            "control_owner_retained": self._control_owner_retained,
            "files": files,
            "sha256sums_sha256": sha256_file(sums),
        }
        _write_new_json(session_dir / "manifest.json", manifest)
        checksum = session_dir / "manifest.sha256"
        with checksum.open("x", encoding="utf-8") as output:
            output.write(f"{sha256_file(session_dir / 'manifest.json')}  manifest.json\n")
            output.flush()
            os.fsync(output.fileno())

    @staticmethod
    def _append_failure(current: str | None, message: str) -> str:
        return f"{current}; {message}" if current else message


class _Cancelled(Exception):
    pass


class _JsonlSink:
    def __init__(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self._file = path.open("x", encoding="utf-8", buffering=1)

    def write(self, row: dict[str, Any]) -> None:
        self._file.write(json.dumps(row, ensure_ascii=False, sort_keys=True, allow_nan=False) + "\n")
        self._file.flush()

    def close(self) -> None:
        if self._file.closed:
            return
        self._file.flush()
        os.fsync(self._file.fileno())
        self._file.close()


def _read_jsonl_objects(path: Path) -> list[dict[str, Any]]:
    rows = []
    if not path.is_file():
        return rows
    with path.open("r", encoding="utf-8") as source:
        for line_number, line in enumerate(source, start=1):
            try:
                value = json.loads(line)
            except json.JSONDecodeError as exc:
                raise SweepRuntimeError(f"invalid JSONL in {path.name} line {line_number}: {exc}") from exc
            if isinstance(value, dict):
                rows.append(value)
            else:
                raise SweepRuntimeError(f"non-object JSONL row in {path.name} line {line_number}")
    return rows


def _distribution(values: list[float]) -> dict[str, float | int] | None:
    if not values:
        return None
    ordered = sorted(values)

    def percentile(fraction: float) -> float:
        index = min(len(ordered) - 1, max(0, math.ceil(fraction * len(ordered)) - 1))
        return ordered[index]

    return {
        "count": len(ordered),
        "min": round(ordered[0], 4),
        "mean": round(statistics.fmean(ordered), 4),
        "p50": round(percentile(0.50), 4),
        "p95": round(percentile(0.95), 4),
        "max": round(ordered[-1], 4),
    }


def _command_intervals(rows: list[dict[str, Any]]) -> list[float]:
    by_move: dict[Any, list[float]] = {}
    for row in rows:
        if row.get("monotonic") is None:
            continue
        by_move.setdefault(row.get("move_index"), []).append(float(row["monotonic"]))
    intervals = []
    for times in by_move.values():
        ordered = sorted(times)
        intervals.extend(
            (right - left) * 1000.0
            for left, right in zip(ordered, ordered[1:])
            if right > left
        )
    return intervals
