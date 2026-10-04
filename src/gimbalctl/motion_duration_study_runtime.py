"""Single-session runner for Phase 1 update-rate and duration studies."""

from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import shutil
import threading
import time
from typing import Any, Callable
import uuid

from .coordinated_planner import CoordinatedWaypointPlanner
from .motion_types import AxisLimits
from .motion_runtime import SUPPORTED_POSITION_UPDATE_RATES_HZ


UPDATE_RATE_CANDIDATES_HZ = (100, 200, 500)
STABLE_ENDPOINT_ERROR_DEGREES = 0.35
STABLE_ENDPOINT_SPEED_DPS = 0.25
STABLE_ENDPOINT_SAMPLES = 3
MOTION_TRACKING_ERROR_FRACTION = 0.10
RATE_MINIMUM_FRACTION = 0.90
RATE_P95_PERIOD_MULTIPLIER = 1.5
RATE_MAX_LATE_INTERVAL_FRACTION = 0.01
STUDY_SPEED_CEILING_DPS = 960.0
TIME_SHRINK_FACTOR = 0.8
MAX_DURATION_CANDIDATES = 10
MAX_DURATION_CONFIRMATION_FALLBACKS = 1
MAX_TRACE_SAMPLES = 8192
MIN_FREE_BYTES = 512 * 1024 * 1024


class MotionDurationStudyError(RuntimeError):
    """A research session could not safely continue."""


def _json_write_new(path: Path, value: Any) -> None:
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def _json_append(path: Path, value: Any) -> None:
    with path.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(value, ensure_ascii=False, sort_keys=True) + "\n")
        stream.flush()


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def _validate_route(value: Any) -> list[dict[int, float]]:
    if not isinstance(value, list) or not 1 <= len(value) <= 12:
        raise ValueError("waypoints must contain 1 to 12 relative Pan/Tilt targets")
    points: list[dict[int, float]] = []
    previous = {1: 0.0, 2: 0.0}
    for index, item in enumerate(value):
        if not isinstance(item, dict) or set(item) != {1, 2}:
            raise ValueError(f"waypoint {index + 1} must provide both axes")
        point: dict[int, float] = {}
        for axis in (1, 2):
            raw = item[axis]
            if isinstance(raw, bool) or not isinstance(raw, (int, float)):
                raise ValueError(f"waypoint {index + 1} coordinates must be finite numbers")
            try:
                coordinate = float(raw)
            except OverflowError as exc:
                raise ValueError(f"waypoint {index + 1} coordinates must be finite numbers") from exc
            if not math.isfinite(coordinate):
                raise ValueError(f"waypoint {index + 1} coordinates must be finite numbers")
            if axis == 1 and abs(coordinate) > 60.0:
                raise ValueError("Pan waypoint must stay within +/-60 degrees of the captured reference")
            point[axis] = coordinate
        if all(math.isclose(point[axis], previous[axis], abs_tol=1e-12) for axis in (1, 2)):
            raise ValueError(f"waypoint {index + 1} duplicates the previous point")
        points.append(point)
        previous = point
    return points


def _validate_rate_candidates(value: Any) -> tuple[int, ...]:
    if value is None:
        return tuple(UPDATE_RATE_CANDIDATES_HZ)
    if (
        not isinstance(value, list)
        or not value
        or len(value) > len(SUPPORTED_POSITION_UPDATE_RATES_HZ)
    ):
        raise ValueError("update_rate_candidates_hz must be a non-empty list of supported rates")
    if any(
        isinstance(rate, bool)
        or not isinstance(rate, int)
        or rate not in SUPPORTED_POSITION_UPDATE_RATES_HZ
        for rate in value
    ):
        supported = ", ".join(str(rate) for rate in SUPPORTED_POSITION_UPDATE_RATES_HZ)
        raise ValueError(f"update_rate_candidates_hz entries must be supported rates: {supported}")
    if value != sorted(set(value)):
        raise ValueError("update_rate_candidates_hz must be unique and strictly increasing")
    return tuple(value)


def _validate_duration_start(value: Any) -> float | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("duration_start_seconds must be a positive number")
    duration = float(value)
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError("duration_start_seconds must be a positive finite number")
    return duration


def _validate_max_duration_candidates(value: Any) -> int:
    if value is None:
        return MAX_DURATION_CANDIDATES
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError("max_duration_candidates must be an integer")
    if not 1 <= value <= MAX_DURATION_CANDIDATES:
        raise ValueError(f"max_duration_candidates must be between 1 and {MAX_DURATION_CANDIDATES}")
    return value


class MotionDurationStudyRuntime:
    """Qualify requested position rates, then shrink only path duration."""

    def __init__(
        self,
        *,
        experiment_root: Path,
        preflight: Callable[[], dict[str, Any]],
        monitor: Callable[[str], dict[str, Any]],
        set_active: Callable[[str | None], None],
        capture_reference: Callable[[str, int], dict[str, Any]],
        set_can_enabled: Callable[[str, int, bool], dict[str, Any]],
        set_velocity_caps: Callable[[str, dict[int, float]], dict[str, Any]],
        set_update_rate: Callable[[str, int], dict[str, Any]],
        move_waypoints: Callable[[str, list[dict[int, float]], float], dict[str, Any]],
        stop_motion: Callable[[str], dict[str, Any]],
        emergency_stop: Callable[[str], dict[str, Any]],
        release_references: Callable[[str], dict[str, Any]],
        motion_snapshot: Callable[[], dict[str, Any]],
        command_trace: Callable[[int, int, int], dict[str, Any]],
        speed_trace: Callable[[int, int, int], dict[str, Any]],
        encoder_trace: Callable[[int, int, int], dict[str, Any]],
        runtime_identity: Callable[[], dict[str, Any] | None],
    ) -> None:
        self.experiment_root = Path(experiment_root)
        self.preflight = preflight
        self.monitor = monitor
        self.set_active = set_active
        self.capture_reference = capture_reference
        self.set_can_enabled = set_can_enabled
        self.set_velocity_caps = set_velocity_caps
        self.set_update_rate = set_update_rate
        self.move_waypoints = move_waypoints
        self.stop_motion = stop_motion
        self.emergency_stop = emergency_stop
        self.release_references = release_references
        self.motion_snapshot = motion_snapshot
        self.command_trace = command_trace
        self.speed_trace = speed_trace
        self.encoder_trace = encoder_trace
        self.runtime_identity = runtime_identity

        self._lock = threading.RLock()
        self._state = "idle"
        self._session_id: str | None = None
        self._session_dir: Path | None = None
        self._current_group: dict[str, Any] | None = None
        self._last_group: dict[str, Any] | None = None
        self._groups_done = 0
        self._groups_planned = 0
        self._error: str | None = None
        self._selected_rate_hz: int | None = None
        self._cancel = threading.Event()
        self._thread: threading.Thread | None = None
        self._event_lock = threading.Lock()
        self._reference_metadata: dict[str, Any] = {}
        self._session_utc_epoch_anchor = 0.0
        self._session_monotonic_anchor = 0.0
        self._owner_held = False

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "state": self._state,
                "session_id": self._session_id,
                "session_path": None if self._session_dir is None else str(self._session_dir),
                "current_group": None if self._current_group is None else dict(self._current_group),
                "last_group_result": None if self._last_group is None else dict(self._last_group),
                "groups_completed": self._groups_done,
                "groups_planned": self._groups_planned,
                "selected_update_rate_hz": self._selected_rate_hz,
                "error": self._error,
                "mode": "update_rate_then_duration_compression",
                "physical_power_controlled_by_experiment": False,
                "video_recording": False,
            }

    def start(
        self,
        waypoints: Any,
        *,
        update_rate_candidates_hz: Any = None,
        duration_start_seconds: Any = None,
        max_duration_candidates: Any = None,
        reuse_update_rate_from_session_id: Any = None,
    ) -> dict[str, Any]:
        route = _validate_route(waypoints)
        rate_candidates = _validate_rate_candidates(update_rate_candidates_hz)
        duration_start = _validate_duration_start(duration_start_seconds)
        duration_candidate_count = _validate_max_duration_candidates(max_duration_candidates)
        reuse_session_id = None
        if reuse_update_rate_from_session_id is not None:
            reuse_session_id, reused_rate = self._reuse_qualified_rate(
                reuse_update_rate_from_session_id,
                route,
            )
            if (
                update_rate_candidates_hz is not None
                and rate_candidates != (reused_rate,)
            ):
                raise ValueError(
                    "update_rate_candidates_hz must match the selected rate in the source session"
                )
            rate_candidates = (reused_rate,)
        with self._lock:
            if self._state in {"preflight", "running", "cancelling", "finalizing"} or self._owner_held:
                raise MotionDurationStudyError("a motion-duration session is already active")
            if self.experiment_root.exists() and shutil.disk_usage(self.experiment_root).free < MIN_FREE_BYTES:
                raise MotionDurationStudyError("less than 512 MiB is free in the experiment data volume")
            self.experiment_root.mkdir(parents=True, exist_ok=True)
            session_id = str(uuid.uuid4())
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            session_dir = self.experiment_root / f"motion-duration-{stamp}-{session_id}"
            session_dir.mkdir(mode=0o700, exist_ok=False)
            self._session_id = session_id
            self._session_dir = session_dir
            self._session_utc_epoch_anchor = time.time()
            self._session_monotonic_anchor = time.monotonic()
            self._current_group = None
            self._last_group = None
            self._groups_done = 0
            self._groups_planned = (
                (0 if reuse_session_id is not None else len(rate_candidates) * 3)
                + duration_candidate_count
                + 3 * (1 + MAX_DURATION_CONFIRMATION_FALLBACKS)
            )
            self._error = None
            self._selected_rate_hz = None
            self._cancel = threading.Event()
            _json_write_new(session_dir / "session.json", {
                "schema": "pan-tilt-gimbal.motion-duration-study.session.v1",
                "session_id": session_id,
                "created_at_utc": _utc_now(),
                "created_at_monotonic": self._session_monotonic_anchor,
                "mode": "update_rate_then_duration_compression",
                "waypoints_relative_to_captured_encoder": route,
                "update_rate_candidates_hz": rate_candidates,
                "rate_qualification_reused_from_session_id": reuse_session_id,
                "duration_start_seconds": duration_start,
                "update_rate_repetitions": 3,
                "duration_shrink_factor": TIME_SHRINK_FACTOR,
                "max_duration_candidates": duration_candidate_count,
                "endpoint_acceptance": {
                    "position_error_degrees_max": STABLE_ENDPOINT_ERROR_DEGREES,
                    "speed_degrees_per_second_max": STABLE_ENDPOINT_SPEED_DPS,
                    "consecutive_encoder_samples": STABLE_ENDPOINT_SAMPLES,
                },
                "motion_tracking_error_fraction_max": MOTION_TRACKING_ERROR_FRACTION,
                "update_rate_acceptance": {
                    "actual_rate_fraction_min": RATE_MINIMUM_FRACTION,
                    "p95_interval_period_multiple_max": RATE_P95_PERIOD_MULTIPLIER,
                    "late_interval_fraction_max": RATE_MAX_LATE_INTERVAL_FRACTION,
                },
                "video_recording": False,
                "imu_used_for_acceptance": False,
                "runtime_identity": self.runtime_identity(),
            })
            self._append_event("session_created", {"session_id": session_id})
            self._state = "preflight"
            try:
                self.set_active(session_id)
                self._owner_held = True
                self._thread = threading.Thread(
                    target=self._run_session,
                    args=(
                        session_id,
                        route,
                        rate_candidates,
                        duration_start,
                        duration_candidate_count,
                        reuse_session_id,
                    ),
                    name="gimbal-motion-duration-study",
                    daemon=True,
                )
                self._thread.start()
            except Exception as exc:
                self._state = "failed"
                self._error = f"{type(exc).__name__}: {exc}"
                self._finalize(session_id, "failed")
                try:
                    self.set_active(None)
                    self._owner_held = False
                except Exception:
                    pass
                raise
            return self.snapshot()

    def _reuse_qualified_rate(
        self,
        source_session_id: Any,
        route: list[dict[int, float]],
    ) -> tuple[str, int]:
        if not isinstance(source_session_id, str):
            raise ValueError("reuse_update_rate_from_session_id must be a session UUID")
        source_dir = self._session_path(source_session_id)
        session = json.loads((source_dir / "session.json").read_text(encoding="utf-8"))
        summary = json.loads((source_dir / "summary.json").read_text(encoding="utf-8"))
        try:
            selected_rate = int(summary["selected_update_rate_hz"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("source session has no completed update-rate result") from exc
        if selected_rate not in SUPPORTED_POSITION_UPDATE_RATES_HZ:
            raise ValueError("source session update rate is no longer supported")
        source_route = session.get("waypoints_relative_to_captured_encoder")
        expected_route = [
            {"1": float(point[1]), "2": float(point[2])}
            for point in route
        ]
        if source_route != expected_route:
            raise ValueError("source session route differs from the requested route")
        if summary.get("confirmed_repetitions") != 3:
            raise ValueError("source session does not have three confirmed duration repetitions")
        source_identity = session.get("runtime_identity") or {}
        current_identity = self.runtime_identity() or {}
        source_artifacts = source_identity.get("artifacts") or {}
        current_artifacts = current_identity.get("artifacts") or {}
        required_artifacts = (
            "src/gimbalctl/axis_calibration.py",
            "src/gimbalctl/gimbal_can.py",
            "src/gimbalctl/motion.py",
            "src/gimbalctl/motion_runtime.py",
        )
        for suffix in required_artifacts:
            source_matches = [
                digest for path, digest in source_artifacts.items()
                if path.endswith("/" + suffix)
            ]
            current_matches = [
                digest for path, digest in current_artifacts.items()
                if path.endswith("/" + suffix)
            ]
            if (
                len(source_matches) != 1
                or len(current_matches) != 1
                or source_matches[0] != current_matches[0]
            ):
                raise ValueError(f"source session motion artifact changed: {suffix}")
        rate_groups = [
            json.loads(line)
            for line in (source_dir / "groups.jsonl").read_text(encoding="utf-8").splitlines()
            if line
        ]
        qualified_groups = [
            group for group in rate_groups
            if group.get("phase") == "update_rate"
            and group.get("requested_update_rate_hz") == selected_rate
        ]
        if len(qualified_groups) != 3 or not all(
            group.get("accepted") is True for group in qualified_groups
        ):
            raise ValueError("source session lacks three accepted groups at its selected rate")
        return str(uuid.UUID(source_session_id)), selected_rate

    def cancel(self) -> dict[str, Any]:
        with self._lock:
            if self._state == "failed" and self._owner_held:
                self._cancel.set()
                self._state = "cancelling"
                self._thread = threading.Thread(
                    target=self._retry_failed_cleanup,
                    name="gimbal-motion-duration-cleanup",
                    daemon=True,
                )
                self._thread.start()
                self._append_event("cleanup_retry_requested", {})
                return self.snapshot()
            if self._state not in {"preflight", "running"}:
                return self.snapshot()
            self._cancel.set()
            self._state = "cancelling"
        self._append_event("cancel_requested", {})
        return self.snapshot()

    def close(self, *, timeout: float = 15.0) -> None:
        self.cancel()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=max(0.0, timeout))

    def _retry_failed_cleanup(self) -> None:
        session_id = self._session_id
        if session_id is None:
            return
        try:
            self._cleanup_motion(session_id)
            self.set_active(None)
            self._owner_held = False
            self._append_event("cleanup_retry_succeeded", {})
        except Exception as exc:
            self._error = f"{self._error}; cleanup retry failed: {type(exc).__name__}: {exc}"
            self._append_event("cleanup_retry_failed", {"error": self._error})
        finally:
            self._finalize(session_id, "failed")
            self._set_state("failed")

    def read_manifest(self, session_id: str | None) -> dict[str, Any]:
        directory = self._session_path(session_id)
        return json.loads((directory / "manifest.json").read_text(encoding="utf-8"))

    def artifact_path(self, session_id: str, relative_path: str) -> Path:
        if not isinstance(relative_path, str) or not relative_path:
            raise FileNotFoundError("artifact path is required")
        directory = self._session_path(session_id)
        candidate = (directory / relative_path).resolve()
        if directory not in candidate.parents or not candidate.is_file():
            raise FileNotFoundError("artifact is not in the selected session")
        manifest = self.read_manifest(session_id)
        if relative_path not in manifest.get("artifacts", {}):
            raise FileNotFoundError("artifact is not listed in the session manifest")
        return candidate

    def _session_path(self, session_id: str | None) -> Path:
        if not isinstance(session_id, str):
            raise FileNotFoundError("session_id is required")
        try:
            session_id = str(uuid.UUID(session_id))
        except ValueError as exc:
            raise FileNotFoundError("invalid session UUID") from exc
        matches = list(self.experiment_root.glob(f"motion-duration-*-{session_id}"))
        if len(matches) != 1 or not matches[0].is_dir():
            raise FileNotFoundError("motion-duration session was not found")
        return matches[0]

    def _append_event(self, event: str, details: dict[str, Any]) -> None:
        with self._event_lock:
            if self._session_dir is not None:
                _json_append(self._session_dir / "events.jsonl", {
                    "event": event,
                    "at_utc": _utc_now(),
                    "monotonic": time.monotonic(),
                    **details,
                })

    def _run_session(
        self,
        session_id: str,
        route: list[dict[int, float]],
        rate_candidates: tuple[int, ...],
        duration_start_seconds: float | None,
        max_duration_candidates: int,
        reuse_session_id: str | None,
    ) -> None:
        outcome = "complete"
        try:
            checked = self.preflight()
            if checked.get("ready") is not True:
                raise MotionDurationStudyError(str(checked.get("reason") or "preflight failed"))
            _json_write_new(self._session_dir / "preflight.json", checked)  # type: ignore[operator]
            self._set_state("running")
            self._append_event("preflight_passed", {})

            self._set_update_rate(session_id, rate_candidates[0])
            baseline_duration = self._preview_baseline_duration(session_id, route)
            if duration_start_seconds is not None and duration_start_seconds > baseline_duration:
                raise MotionDurationStudyError(
                    "duration_start_seconds cannot exceed the configured baseline duration"
                )
            _json_write_new(self._session_dir / "plan.json", {
                "waypoints_relative_to_captured_encoder": route,
                "baseline_duration_seconds": baseline_duration,
                "duration_search_start_seconds": (
                    baseline_duration if duration_start_seconds is None else duration_start_seconds
                ),
                "study_speed_ceiling_degrees_per_second": STUDY_SPEED_CEILING_DPS,
                "update_rate_candidates_hz": rate_candidates,
                "rate_qualification_reused_from_session_id": reuse_session_id,
                "axis_reference_capture": self._reference_metadata,
            })

            if reuse_session_id is not None:
                self._selected_rate_hz = rate_candidates[0]
                self._append_event("update_rate_qualification_reused", {
                    "source_session_id": reuse_session_id,
                    "update_rate_hz": self._selected_rate_hz,
                })
            else:
                for rate in rate_candidates:
                    self._check_cancelled()
                    rate_results = []
                    for repetition in range(1, 4):
                        self._check_cancelled()
                        result = self._run_group(
                            session_id,
                            route,
                            update_rate_hz=rate,
                            duration_seconds=baseline_duration,
                            phase="update_rate",
                            repetition=repetition,
                        )
                        rate_results.append(result)
                        self._record_group(result)
                    if not all(item["accepted"] for item in rate_results):
                        self._append_event("update_rate_ceiling_found", {
                            "failed_update_rate_hz": rate,
                            "selected_update_rate_hz": self._selected_rate_hz,
                        })
                        break
                    self._selected_rate_hz = rate
                    timing_passed = all(item.get("timing_criteria_met") for item in rate_results)
                    self._append_event(
                        "update_rate_passed" if timing_passed else "update_rate_completed_with_timing_warnings",
                        {
                            "update_rate_hz": rate,
                            "timing_criteria_met": timing_passed,
                        },
                    )

            if self._selected_rate_hz is None:
                raise MotionDurationStudyError("no update rate completed safely")

            stable_duration = baseline_duration if duration_start_seconds is None else duration_start_seconds
            initial_stable_duration = stable_duration
            first_failed_duration: float | None = None
            duration_search: list[dict[str, Any]] = []
            candidate = stable_duration * TIME_SHRINK_FACTOR
            for index in range(max_duration_candidates):
                self._check_cancelled()
                result = self._run_group(
                    session_id,
                    route,
                    update_rate_hz=self._selected_rate_hz,
                    duration_seconds=candidate,
                    phase="duration_compression",
                    repetition=index + 1,
                )
                self._record_group(result)
                duration_search.append({
                    "requested_duration_seconds": candidate,
                    "measured_round_trip_settle_seconds": result.get("measured_round_trip_settle_seconds"),
                    "accepted": result["accepted"],
                    "method": "shrink",
                })
                if result["accepted"]:
                    stable_duration = candidate
                    candidate *= TIME_SHRINK_FACTOR
                    continue
                first_failed_duration = candidate
                break

            if first_failed_duration is not None:
                lower = stable_duration
                upper = first_failed_duration
                for _ in range(4):
                    if upper - lower <= stable_duration * 0.10:
                        break
                    self._check_cancelled()
                    candidate = (lower + upper) / 2.0
                    result = self._run_group(
                        session_id,
                        route,
                        update_rate_hz=self._selected_rate_hz,
                        duration_seconds=candidate,
                        phase="duration_refinement",
                        repetition=len(duration_search) + 1,
                    )
                    self._record_group(result)
                    duration_search.append({
                        "requested_duration_seconds": candidate,
                        "measured_round_trip_settle_seconds": result.get("measured_round_trip_settle_seconds"),
                        "accepted": result["accepted"],
                        "method": "bisect",
                    })
                    if result["accepted"]:
                        lower = candidate
                        stable_duration = candidate
                    else:
                        upper = candidate

            if first_failed_duration is None and index + 1 >= max_duration_candidates:
                self._append_event("duration_search_limit_reached", {
                    "last_accepted_requested_duration_seconds": stable_duration,
                })
            confirmation_candidates = [stable_duration]
            slower_accepted = {
                float(item["requested_duration_seconds"])
                for item in duration_search
                if item["accepted"]
                and float(item["requested_duration_seconds"]) > stable_duration
            }
            if initial_stable_duration > stable_duration:
                slower_accepted.add(initial_stable_duration)
            confirmation_candidates.extend(
                sorted(slower_accepted, reverse=True)[:MAX_DURATION_CONFIRMATION_FALLBACKS]
            )
            final_results = []
            selected_duration = stable_duration
            for candidate_index, confirmation_duration in enumerate(confirmation_candidates):
                final_results = []
                for repetition in range(1, 4):
                    self._check_cancelled()
                    result = self._run_group(
                        session_id,
                        route,
                        update_rate_hz=self._selected_rate_hz,
                        duration_seconds=confirmation_duration,
                        phase="confirmation",
                        repetition=repetition + candidate_index * 3,
                    )
                    final_results.append(result)
                    self._record_group(result)
                if all(item["accepted"] for item in final_results):
                    selected_duration = confirmation_duration
                    break
                self._append_event("duration_confirmation_failed", {
                    "requested_duration_seconds": confirmation_duration,
                    "fallback_available": candidate_index + 1 < len(confirmation_candidates),
                    "reasons": [item.get("reason") for item in final_results],
                })
            if not all(item["accepted"] for item in final_results):
                raise MotionDurationStudyError(
                    "the fastest candidate and one slower fallback did not pass all three confirmation runs"
                )
            confirmed_settle_times = [
                float(move["elapsed_to_encoder_settle_seconds"])
                for group in final_results
                for move in group.get("moves", [])
                if isinstance(move.get("elapsed_to_encoder_settle_seconds"), (int, float))
            ]
            self._append_event("study_complete", {
                "selected_update_rate_hz": self._selected_rate_hz,
                "fastest_confirmed_requested_duration_seconds": selected_duration,
                "confirmed_measured_move_to_settle_seconds": confirmed_settle_times,
                "first_failed_duration_seconds": first_failed_duration,
                "duration_search": duration_search,
            })
            _json_write_new(self._session_dir / "summary.json", {
                "selected_update_rate_hz": self._selected_rate_hz,
                "rate_qualification_reused_from_session_id": reuse_session_id,
                "fastest_confirmed_requested_duration_seconds": selected_duration,
                "confirmed_measured_move_to_settle_seconds": confirmed_settle_times,
                "mean_confirmed_move_to_settle_seconds": (
                    round(sum(confirmed_settle_times) / len(confirmed_settle_times), 6)
                    if confirmed_settle_times else None
                ),
                "max_confirmed_move_to_settle_seconds": (
                    max(confirmed_settle_times) if confirmed_settle_times else None
                ),
                "first_failed_duration_seconds": first_failed_duration,
                "confirmed_repetitions": len(final_results),
                "duration_search": duration_search,
            })
        except InterruptedError as exc:
            outcome = "cancelled"
            self._error = str(exc)
            self._append_event("session_cancelled", {"reason": str(exc)})
        except Exception as exc:
            outcome = "failed"
            self._error = f"{type(exc).__name__}: {exc}"
            self._append_event("session_failed", {"error": self._error})
        finally:
            self._set_state("finalizing")
            cleanup_succeeded = True
            try:
                self._cleanup_motion(session_id)
            except Exception as exc:
                cleanup_succeeded = False
                outcome = "failed"
                self._error = f"{self._error}; cleanup failed: {type(exc).__name__}: {exc}" if self._error else f"cleanup failed: {type(exc).__name__}: {exc}"
            if cleanup_succeeded:
                try:
                    self.set_active(None)
                    self._owner_held = False
                except Exception as exc:
                    outcome = "failed"
                    self._error = f"{self._error}; owner release failed: {type(exc).__name__}: {exc}" if self._error else f"owner release failed: {type(exc).__name__}: {exc}"
            self._finalize(session_id, outcome)
            with self._lock:
                self._state = outcome

    def _preview_baseline_duration(self, session_id: str, route: list[dict[int, float]]) -> float:
        # Establish the baseline from the configured conservative profile. The
        # higher driver ceiling is enabled only for the actual study groups.
        self._prepare_axes(session_id, configure_speed_ceiling=False)
        try:
            axes = self.motion_snapshot().get("axes", {})
            self._reference_metadata = {
                str(axis): {
                    key: axes.get(str(axis), {}).get(key)
                    for key in (
                        "reference_coordinate_counts",
                        "gear_reduction_ratio_motor_rev_per_platform_rev",
                        "motor_subdivision",
                        "position_range_degrees",
                        "max_velocity_degrees_per_second",
                        "max_acceleration_degrees_per_second_squared",
                        "max_jerk_degrees_per_second_cubed",
                        "f5_speed_limit_rpm",
                    )
                }
                for axis in (1, 2)
            }
            limits = {}
            for axis in (1, 2):
                item = axes.get(str(axis), {})
                limits[axis] = AxisLimits(
                    max_velocity_dps=float(item["max_velocity_degrees_per_second"]),
                    max_acceleration_dps2=float(item["max_acceleration_degrees_per_second_squared"]),
                    max_jerk_dps3=float(item["max_jerk_degrees_per_second_cubed"]),
                    minimum_angle_deg=float(item["position_range_degrees"]["minimum"]),
                    maximum_angle_deg=float(item["position_range_degrees"]["maximum"]),
                )
            planner = CoordinatedWaypointPlanner(limits, {1: 0.0, 2: 0.0}, route)
            return planner.minimum_duration_seconds
        finally:
            self._release_axes(session_id)

    def _run_group(
        self,
        session_id: str,
        route: list[dict[int, float]],
        *,
        update_rate_hz: int,
        duration_seconds: float,
        phase: str,
        repetition: int,
    ) -> dict[str, Any]:
        if not math.isfinite(duration_seconds) or duration_seconds <= 0:
            raise MotionDurationStudyError("candidate duration is invalid")
        self._set_update_rate(session_id, update_rate_hz)
        self._prepare_axes(session_id)
        group_id = f"{phase}-hz{update_rate_hz}-t{duration_seconds:.6f}-r{repetition}"
        group_dir = self._session_dir / "groups" / group_id  # type: ignore[operator]
        group_dir.mkdir(mode=0o700, parents=True, exist_ok=False)
        group_started = time.monotonic()
        trace_cursors = self._latest_trace_sequences()
        directions = [route, self._return_route(route)]
        moves = []
        candidate_rejection: str | None = None
        with self._lock:
            self._current_group = {
                "group_id": group_id,
                "phase": phase,
                "repetition": repetition,
                "update_rate_hz": update_rate_hz,
                "duration_seconds": duration_seconds,
                "started_at_utc": _utc_now(),
            }
        self._append_event("group_started", dict(self._current_group))
        active_axes = tuple(
            axis for axis in (1, 2)
            if any(abs(point[axis]) > 1e-9 for point in route)
        )
        try:
            for move_index, waypoints in enumerate(directions, start=1):
                self._check_cancelled()
                before_motion = self.motion_snapshot().get("axes", {})
                move_dir = group_dir / f"move-{move_index}"
                move_dir.mkdir(mode=0o700, exist_ok=False)
                move_record: dict[str, Any] = {
                    "move_index": move_index,
                    "waypoints": waypoints,
                    "endpoint": None,
                    "runtime_timing": {},
                }
                moves.append(move_record)
                try:
                    monitor = self.monitor(session_id)
                    if monitor.get("ready") is not True:
                        raise MotionDurationStudyError(
                            str(monitor.get("reason") or "interlock changed before path start")
                        )
                    motion_started_monotonic = time.monotonic()
                    motion_started_utc = _utc_now()
                    move_record["motion_started_at_utc"] = motion_started_utc
                    move_record["motion_started_monotonic"] = motion_started_monotonic
                    move = self.move_waypoints(session_id, waypoints, duration_seconds)
                    if move.get("status") != "accepted":
                        reason = str(move.get("reason") or move.get("status") or "path was rejected")
                        if "fewer than 5 position updates per segment" in reason:
                            candidate_rejection = reason
                            break
                        raise MotionDurationStudyError(reason)
                    planned_duration = float(move.get("path", {}).get("duration_seconds", duration_seconds))
                    move_record["plan"] = move.get("path")
                    result = self._wait_for_endpoint(session_id, planned_duration, active_axes)
                    move_record["endpoint"] = result
                    endpoint_monotonic = result.get("monotonic")
                    if isinstance(endpoint_monotonic, (int, float)):
                        move_record["elapsed_to_encoder_settle_seconds"] = round(
                            max(0.0, float(endpoint_monotonic) - motion_started_monotonic), 6
                        )
                    move_record["runtime_timing"] = self._motion_timing_delta(
                        before_motion, result.get("axes", {})
                    )
                    if result.get("accepted") is False:
                        candidate_rejection = str(result.get("reason") or "Encoder endpoint criteria failed")
                        break
                except Exception as exc:
                    move_record["error"] = f"{type(exc).__name__}: {exc}"
                    raise
                finally:
                    move_record["traces"] = self._save_traces(
                        move_dir, trace_cursors, update_rate_hz
                    )
                    trace_cursors = self._latest_trace_sequences()
            if candidate_rejection is not None:
                accepted, reason, timing = False, candidate_rejection, {}
            else:
                tracking_error_limits = {
                    axis: max(
                        STABLE_ENDPOINT_ERROR_DEGREES,
                        max(abs(point[axis]) for point in route) * MOTION_TRACKING_ERROR_FRACTION,
                    )
                    for axis in active_axes
                }
                accepted, reason, timing = self._group_acceptance(
                    moves,
                    update_rate_hz,
                    active_axes=active_axes,
                    tracking_error_limits=tracking_error_limits,
                )
        finally:
            self._release_axes(session_id)
        total_seconds = time.monotonic() - group_started
        move_settle_times = [
            float(move["elapsed_to_encoder_settle_seconds"])
            for move in moves
            if isinstance(move.get("elapsed_to_encoder_settle_seconds"), (int, float))
        ]
        result = {
            "group_id": group_id,
            "phase": phase,
            "repetition": repetition,
            "requested_update_rate_hz": update_rate_hz,
            "requested_duration_seconds": duration_seconds,
            "total_group_seconds": total_seconds,
            "measured_move_to_settle_seconds": move_settle_times,
            "measured_round_trip_settle_seconds": (
                round(sum(move_settle_times), 6)
                if len(move_settle_times) == len(directions) else None
            ),
            "moves": moves,
            "timing": timing,
            "accepted": accepted,
            "timing_criteria_met": timing.get("timing_criteria_met", False),
            "reason": reason,
        }
        _json_write_new(group_dir / "result.json", result)
        return result

    def _prepare_axes(self, session_id: str, *, configure_speed_ceiling: bool = True) -> None:
        for axis in (1, 2):
            response = self.set_can_enabled(session_id, axis, True)
            if response.get("status") != "ok" or response.get("enabled") is not True:
                raise MotionDurationStudyError(f"axis {axis} CAN enable was not confirmed")
        for axis in (1, 2):
            response = self.capture_reference(session_id, axis)
            if response.get("status") != "ok":
                raise MotionDurationStudyError(f"axis {axis} Encoder reference capture failed")
        # SERVO42D speed readback is integer RPM. Near standstill it can report
        # +/-1 RPM even when the Encoder is stationary; capture_reference then
        # deliberately plans a short stop handoff. Let that handoff reach the
        # Encoder-confirmed idle state before changing the per-axis speed cap.
        settle_deadline = time.monotonic() + 3.0
        while True:
            axes = self.motion_snapshot().get("axes", {})
            states = [axes.get(str(axis), {}).get("state") for axis in (1, 2)]
            if any(state == "fault" for state in states):
                raise MotionDurationStudyError("position runtime faulted during Encoder reference handoff")
            if all(state in {"ready", "settled"} for state in states):
                break
            if time.monotonic() >= settle_deadline:
                raise MotionDurationStudyError(
                    "Encoder reference handoff did not settle before configuring speed caps"
                )
            self._check_cancelled()
            if self.monitor(session_id).get("ready") is not True:
                raise MotionDurationStudyError("interlock changed during Encoder reference handoff")
            time.sleep(0.02)
        if configure_speed_ceiling:
            response = self.set_velocity_caps(
                session_id,
                {1: STUDY_SPEED_CEILING_DPS, 2: STUDY_SPEED_CEILING_DPS},
            )
            if response.get("status") != "ok":
                raise MotionDurationStudyError("fixed driver speed headroom could not be configured")

    def _release_axes(self, session_id: str) -> None:
        motion = self.motion_snapshot()
        path = motion.get("coordinated_path") or {}
        axes = motion.get("axes", {})
        motion_active = path.get("state") in {"running", "stopping", "awaiting_encoder_settle"} or any(
            axes.get(str(axis), {}).get("state") in {"moving", "stopping", "settling", "fault"}
            for axis in (1, 2)
        )
        if motion_active:
            self.stop_motion(session_id)
            settle_deadline = time.monotonic() + 5.0
            while time.monotonic() < settle_deadline:
                time.sleep(0.05)
                motion = self.motion_snapshot()
                path = motion.get("coordinated_path") or {}
                axes = motion.get("axes", {})
                if path.get("state") not in {"running", "stopping", "awaiting_encoder_settle"} and all(
                    axes.get(str(axis), {}).get("state") in {"settled", "ready"}
                    for axis in (1, 2)
                ):
                    break
            else:
                stopped = self.emergency_stop(session_id)
                if stopped.get("all_axes_stopped") is not True:
                    raise MotionDurationStudyError("axes did not stop; holding torque remains enabled")
                motion = self.motion_snapshot()
                axes = motion.get("axes", {})
        if any(axes.get(str(axis), {}).get("reference_captured") is True for axis in (1, 2)):
            released = self.release_references(session_id)
            if released.get("released") is not True:
                raise MotionDurationStudyError("planned-position references were not released")
        # motion_runtime snapshots do not own/report CAN enable state. Always
        # request an idempotent zero-speed-verified disable through the CAN
        # owner, then require its readback before releasing the experiment.
        for axis in (1, 2):
            release_deadline = time.monotonic() + 5.0
            while True:
                response = self.set_can_enabled(session_id, axis, False)
                if response.get("status") == "ok" and response.get("enabled") is False:
                    break
                if response.get("reason") != "motor_is_still_moving":
                    raise MotionDurationStudyError(
                        f"axis {axis} holding torque release was not confirmed: {response}"
                    )
                if time.monotonic() >= release_deadline:
                    raise MotionDurationStudyError(
                        f"axis {axis} was still moving after the 5-second torque-release wait"
                    )
                # The CAN owner keeps the drive enabled when its zero-speed
                # guard rejects a disable. Retry only that explicit condition;
                # every other error remains fail-closed.
                time.sleep(0.05)

    def _wait_for_endpoint(
        self, session_id: str, planned_duration: float, active_axes: tuple[int, ...]
    ) -> dict[str, Any]:
        deadline = time.monotonic() + max(10.0, planned_duration * 3.0 + 5.0)
        stop_requested = False
        while time.monotonic() < deadline:
            monitor = self.monitor(session_id)
            if monitor.get("ready") is not True:
                raise MotionDurationStudyError(str(monitor.get("reason") or "interlock changed during motion"))
            motion = self.motion_snapshot()
            path = motion.get("coordinated_path") or {}
            axes = motion.get("axes", {})
            if any(axes.get(str(axis), {}).get("state") == "fault" for axis in (1, 2)):
                raise MotionDurationStudyError("position runtime reported a fault")
            if self._cancel.is_set() and not stop_requested:
                self.stop_motion(session_id)
                stop_requested = True
            if path.get("state") == "complete" and all(
                axes.get(str(axis), {}).get("state") in {"settled", "ready"}
                for axis in active_axes
            ):
                    failed_axes = [
                        axis for axis in active_axes
                        if not self._endpoint_axis_passes(axes.get(str(axis), {}))
                    ]
                    return {
                        "at_utc": _utc_now(),
                        "monotonic": time.monotonic(),
                        "path": path,
                        "axes": axes,
                        "accepted": not failed_axes,
                        "reason": None if not failed_axes else f"axis {failed_axes[0]} did not meet Encoder settle criteria",
                    }
            time.sleep(0.05)
        self.stop_motion(session_id)
        raise MotionDurationStudyError("path did not reach Encoder-confirmed settle before timeout")

    @staticmethod
    def _endpoint_axis_passes(item: Any) -> bool:
        return (
            isinstance(item, dict)
            and isinstance(item.get("tracking_error_degrees"), (int, float))
            and abs(float(item["tracking_error_degrees"])) <= STABLE_ENDPOINT_ERROR_DEGREES
            and isinstance(item.get("tracking_speed_degrees_per_second"), (int, float))
            and abs(float(item["tracking_speed_degrees_per_second"])) <= STABLE_ENDPOINT_SPEED_DPS
            and item.get("stationary_feedback_samples", 0) >= STABLE_ENDPOINT_SAMPLES
        )

    @staticmethod
    def _return_route(route: list[dict[int, float]]) -> list[dict[int, float]]:
        return [dict(point) for point in reversed(route[:-1])] + [{1: 0.0, 2: 0.0}]

    def _latest_trace_sequences(self) -> dict[tuple[int, str], int]:
        readers = {"position": self.command_trace, "speed": self.speed_trace, "encoder": self.encoder_trace}
        result = {}
        for axis in (1, 2):
            for name, reader in readers.items():
                snapshot = reader(axis, 0, 1)
                result[(axis, name)] = int(snapshot.get("latest_sequence", 0))
        return result

    def _save_traces(
        self,
        group_dir: Path,
        cursors: dict[tuple[int, str], int],
        update_rate_hz: int,
    ) -> dict[str, Any]:
        readers = {"position": self.command_trace, "speed": self.speed_trace, "encoder": self.encoder_trace}
        metadata: dict[str, Any] = {}
        for axis in (1, 2):
            for name, reader in readers.items():
                cursor = cursors[(axis, name)]
                samples_written = 0
                dropped = 0
                read_errors = 0
                sequence_gaps = 0
                motion_samples = 0
                hold_samples = 0
                samples_for_metrics: list[dict[str, Any]] = []
                motion_tracking_errors: list[float] = []
                output = group_dir / f"{name}-axis-{axis}.jsonl"
                with output.open("x", encoding="utf-8") as stream:
                    while samples_written < MAX_TRACE_SAMPLES:
                        response = reader(axis, cursor, min(2048, MAX_TRACE_SAMPLES - samples_written))
                        samples = response.get("samples", [])
                        dropped = max(dropped, int(response.get("dropped_samples", 0)))
                        first_available = response.get("first_available_sequence")
                        if isinstance(first_available, int) and first_available > cursor + 1:
                            sequence_gaps += first_available - cursor - 1
                            cursor = first_available - 1
                        if not samples:
                            break
                        for sample in samples:
                            sequence = sample.get("sequence")
                            if isinstance(sequence, int) and sequence > cursor + 1:
                                sequence_gaps += sequence - cursor - 1
                            if isinstance(sequence, int):
                                cursor = sequence
                            archived_sample = dict(sample)
                            monotonic = archived_sample.get("monotonic")
                            if isinstance(monotonic, (int, float)) and not isinstance(monotonic, bool):
                                archived_sample["at_utc"] = datetime.fromtimestamp(
                                    self._session_utc_epoch_anchor
                                    + float(monotonic)
                                    - self._session_monotonic_anchor,
                                    timezone.utc,
                                ).isoformat(timespec="milliseconds")
                            stream.write(json.dumps(archived_sample, sort_keys=True) + "\n")
                            if sample.get("status") not in {None, "ok"}:
                                read_errors += 1
                            if name == "position":
                                if sample.get("hold") is True:
                                    hold_samples += 1
                                else:
                                    motion_samples += 1
                                    samples_for_metrics.append(sample)
                            if (
                                name == "encoder"
                                and sample.get("sample_kind") == "motion_encoder"
                                and isinstance(sample.get("tracking_error_degrees"), (int, float))
                                and not isinstance(sample.get("tracking_error_degrees"), bool)
                            ):
                                motion_tracking_errors.append(abs(float(sample["tracking_error_degrees"])))
                        samples_written += len(samples)
                        cursor = int(samples[-1]["sequence"])
                        if len(samples) < 2048:
                            break
                item: dict[str, Any] = {
                    "samples": samples_written,
                    "dropped_total": dropped,
                    "sequence_gaps": sequence_gaps,
                }
                item["read_errors"] = read_errors
                if name == "encoder":
                    item["max_motion_tracking_error_degrees"] = (
                        max(motion_tracking_errors) if motion_tracking_errors else None
                    )
                if name == "position":
                    item["motion_samples"] = motion_samples
                    item["hold_samples"] = hold_samples
                    times: list[float] = []
                    for sample in samples_for_metrics:
                        timestamp = sample.get("monotonic")
                        if (
                            isinstance(timestamp, (int, float))
                            and not isinstance(timestamp, bool)
                            and math.isfinite(float(timestamp))
                            and (not times or float(timestamp) > times[-1])
                        ):
                            times.append(float(timestamp))
                    intervals = sorted(
                        second - first
                        for first, second in zip(times, times[1:])
                        if second > first
                    )
                    span = times[-1] - times[0] if len(times) > 1 else 0.0
                    period = 1.0 / update_rate_hz
                    item.update({
                        "measured_update_rate_hz": (
                            (len(times) - 1) / span if span > 0 else None
                        ),
                        "p95_interval_seconds": (
                            intervals[min(len(intervals) - 1, math.ceil(len(intervals) * 0.95) - 1)]
                            if intervals else None
                        ),
                        "late_interval_fraction": (
                            sum(value > period * RATE_P95_PERIOD_MULTIPLIER for value in intervals)
                            / len(intervals) if intervals else None
                        ),
                    })
                metadata[f"{name}_axis_{axis}"] = item
        return metadata

    @staticmethod
    def _motion_timing_delta(before_axes: Any, after_axes: Any) -> dict[str, Any]:
        result: dict[str, Any] = {}
        if not isinstance(before_axes, dict) or not isinstance(after_axes, dict):
            return result
        for axis in (1, 2):
            before = before_axes.get(str(axis), {})
            after = after_axes.get(str(axis), {})
            due_before = int(before.get("due_tick_count", 0)) if isinstance(before, dict) else 0
            due_after = int(after.get("due_tick_count", 0)) if isinstance(after, dict) else 0
            miss_before = int(before.get("missed_deadline_count", 0)) if isinstance(before, dict) else 0
            miss_after = int(after.get("missed_deadline_count", 0)) if isinstance(after, dict) else 0
            due = max(0, due_after - due_before)
            misses = max(0, miss_after - miss_before)
            writes_before = int(before.get("f5_write_error_count", 0)) if isinstance(before, dict) else 0
            writes_after = int(after.get("f5_write_error_count", 0)) if isinstance(after, dict) else 0
            result[str(axis)] = {
                "due_ticks": due,
                "missed_deadlines": misses,
                "deadline_miss_fraction": misses / due if due else None,
                "f5_write_errors": max(0, writes_after - writes_before),
            }
        return result

    @staticmethod
    def _group_acceptance(
        moves: list[dict[str, Any]],
        update_rate_hz: int,
        *,
        active_axes: tuple[int, ...] = (1, 2),
        tracking_error_limits: dict[int, float] | None = None,
    ) -> tuple[bool, str | None, dict[str, Any]]:
        period = 1.0 / update_rate_hz
        results: dict[str, Any] = {}
        accepted = True
        reason = None
        quality_warnings: list[str] = []
        timing_criteria_met = True
        motion_tracking: dict[str, Any] = {}
        for axis in (1, 2):
            if axis not in active_axes:
                results[str(axis)] = {"active": False, "reason": "axis stationary for this route"}
                continue
            rates = []
            p95_values = []
            late_fractions = []
            for move in moves:
                timing = move["traces"].get(f"position_axis_{axis}", {})
                if isinstance(timing.get("measured_update_rate_hz"), (int, float)):
                    rates.append(float(timing["measured_update_rate_hz"]))
                if isinstance(timing.get("p95_interval_seconds"), (int, float)):
                    p95_values.append(float(timing["p95_interval_seconds"]))
                if isinstance(timing.get("late_interval_fraction"), (int, float)):
                    late_fractions.append(float(timing["late_interval_fraction"]))
            results[str(axis)] = {
                "measured_update_rate_hz": min(rates) if rates else None,
                "p95_interval_seconds": max(p95_values) if p95_values else None,
                "late_interval_fraction": max(late_fractions) if late_fractions else None,
            }
            if (
                not rates
                or min(rates) < update_rate_hz * RATE_MINIMUM_FRACTION
                or not p95_values
                or max(p95_values) > period * RATE_P95_PERIOD_MULTIPLIER
                or not late_fractions
                or max(late_fractions) > RATE_MAX_LATE_INTERVAL_FRACTION
            ):
                timing_criteria_met = False
                quality_warnings.append(f"axis {axis} update timing did not meet the fixed rate criteria")
            for move in moves:
                trace = move.get("traces", {})
                runtime = move.get("runtime_timing", {}).get(str(axis), {})
                tracking = trace.get(f"encoder_axis_{axis}", {})
                max_error = tracking.get("max_motion_tracking_error_degrees")
                error_limit = (
                    None if tracking_error_limits is None else tracking_error_limits.get(axis)
                )
                tracked_axis = motion_tracking.setdefault(str(axis), {
                    "max_error_degrees": None,
                    "limit_degrees": error_limit,
                })
                if isinstance(max_error, (int, float)) and not isinstance(max_error, bool):
                    previous_max = tracked_axis.get("max_error_degrees")
                    tracked_axis["max_error_degrees"] = (
                        float(max_error)
                        if not isinstance(previous_max, (int, float))
                        else max(float(previous_max), float(max_error))
                    )
                if error_limit is not None and (
                    not isinstance(max_error, (int, float))
                    or float(max_error) > error_limit
                ):
                    accepted = False
                    reason = f"axis {axis} exceeded the motion tracking-error limit"
                trace_diagnostics = any(
                    trace.get(f"{name}_axis_{axis}", {}).get("read_errors", 0) > 0
                    or trace.get(f"{name}_axis_{axis}", {}).get("sequence_gaps", 0) > 0
                    for name in ("speed", "encoder")
                )
                trace_diagnostics = trace_diagnostics or any(
                    trace.get(f"position_axis_{axis}", {}).get(field, 0) > 0
                    for field in ("read_errors", "sequence_gaps", "dropped_total")
                )
                if trace_diagnostics:
                    timing_criteria_met = False
                    quality_warnings.append(f"axis {axis} trace has read errors, gaps, or dropped samples")
                deadline_fraction = runtime.get("deadline_miss_fraction")
                if deadline_fraction is None or deadline_fraction > RATE_MAX_LATE_INTERVAL_FRACTION:
                    timing_criteria_met = False
                    quality_warnings.append(f"axis {axis} runtime deadline misses exceeded the timing target")
                if runtime.get("f5_write_errors", 0) > 0:
                    accepted = False
                    reason = f"axis {axis} had a failed F5 position-command write"
                if trace.get(f"position_axis_{axis}", {}).get("samples", 0) <= 0:
                    timing_criteria_met = False
                    quality_warnings.append(f"axis {axis} has no archived position-command samples")
                if any(not MotionDurationStudyRuntime._endpoint_axis_passes(
                    move.get("endpoint", {}).get("axes", {}).get(str(axis), {})
                ) for move in moves):
                    accepted = False
                    reason = f"axis {axis} did not meet Encoder settle criteria"
        results["timing_criteria_met"] = timing_criteria_met
        results["quality_warnings"] = list(dict.fromkeys(quality_warnings))
        results["motion_tracking"] = motion_tracking
        if not accepted and reason is None:
            reason = "motion did not meet a required safety or endpoint criterion"
        return accepted, reason, results

    def _cleanup_motion(self, session_id: str) -> None:
        self._release_axes(session_id)

    def _finalize(self, session_id: str, outcome: str) -> None:
        directory = self._session_dir
        if directory is None:
            return
        manifest: dict[str, Any] = {
            "schema": "pan-tilt-gimbal.motion-duration-study.manifest.v1",
            "session_id": session_id,
            "state": outcome,
            "finished_at_utc": _utc_now(),
            "artifacts": {},
        }
        for path in sorted(directory.rglob("*")):
            if not path.is_file() or path.name in {"manifest.json", "SHA256SUMS"}:
                continue
            relative = path.relative_to(directory).as_posix()
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            manifest["artifacts"][relative] = {"sha256": digest, "size_bytes": path.stat().st_size}
        _json_write_new(directory / "manifest.json", manifest)
        sums = "".join(f"{item['sha256']}  {name}\n" for name, item in manifest["artifacts"].items())
        (directory / "SHA256SUMS").write_text(sums, encoding="utf-8")
        with self._lock:
            self._state = outcome

    def _record_group(self, result: dict[str, Any]) -> None:
        with self._lock:
            self._groups_done += 1
            self._last_group = dict(result)
            self._current_group = None
        if self._session_dir is not None:
            _json_append(self._session_dir / "groups.jsonl", result)

    def _set_update_rate(self, session_id: str, rate: int) -> None:
        result = self.set_update_rate(session_id, rate)
        if result.get("status") != "ok":
            raise MotionDurationStudyError(f"could not set position update rate to {rate} Hz")

    def _check_cancelled(self) -> None:
        if self._cancel.is_set():
            raise InterruptedError("cancel requested")

    def _set_state(self, state: str) -> None:
        with self._lock:
            self._state = state
