"""Execute and reduce one fixed-route rate trial under a retained study lease."""

from __future__ import annotations

from collections.abc import Mapping
from datetime import datetime, timezone
import math
import threading
import time
from dataclasses import replace
from gimbalctl.phase1_study_coordinator_contracts import (
    AxisRateEvidence, RateTrialCancelled, RateTrialCompleted, RateTrialFailed,
    RateTrialPortResult, RateTrialRequest,
)
from gimbalctl.phase1_study_evidence_window import (
    EncoderSampleMetadata, F5TraceSnapshot, Phase1EvidenceWindowRequest,
    RawEncoderSnapshot, SettleCycleSnapshot, TraceProvenance,
    build_phase1_evidence_window,
)
from gimbalctl.phase1_study_motion_acceptance import MotionAcceptanceEvidence, MotionAxis
from gimbalctl.phase1_study_path import CapturedEncoderReference
from motion_trace_capture import MotionTraceCapture
from gimbalctl.phase1_study_control import Phase1StudyControlPort


class Phase1RateTrialOperation:
    """Blocking single-trial operation with a concurrent controlled-stop hook."""

    def __init__(self, control: Phase1StudyControlPort, session_id: str,
                 owner_id: str, request: RateTrialRequest,
                 encoder_sources_by_axis: Mapping[int, str]) -> None:
        self.control = control
        self.session_id = session_id
        self.owner_id = owner_id
        self.request = request
        self.encoder_sources_by_axis = dict(encoder_sources_by_axis)
        self._cancelled = threading.Event()
        self._motion_accepted = False
        self._reference: CapturedEncoderReference | None = None
        self._rings: dict[int, MotionTraceCapture] = {}
        self._path_id: str | None = None
        self._reference_generations: dict[int, int] = {}

    def cancel(self) -> None:
        self._cancelled.set()
        if self._motion_accepted and self.control.has_active_motion():
            response = self.control.request_stop(1)
            if response.get("status") != "stopping":
                raise RuntimeError(f"controlled study stop was not accepted: {response}")

    def wait(self) -> RateTrialPortResult:
        try:
            result = self._run()
        except _Cancelled as error:
            result = RateTrialCancelled(str(error), captured_reference=self._reference,
                                        raw_trace_evidence_by_axis=self._raw_trace_evidence())
        except Exception as error:
            result = RateTrialFailed(f"{type(error).__name__}: {error}", captured_reference=self._reference,
                                     raw_trace_evidence_by_axis=self._raw_trace_evidence())
        try:
            cleanup_evidence = self._cleanup_trial()
        except Exception as error:
            return RateTrialFailed(
                f"trial cleanup failed: {type(error).__name__}: {error}",
                captured_reference=self._reference,
                raw_trace_evidence_by_axis=self._raw_trace_evidence(),
                torque_release_evidence_by_axis=getattr(self, "_cleanup_evidence", {}),
            )
        if any(row.get("confirmed") is not True for row in cleanup_evidence.values()):
            return RateTrialFailed(
                "trial torque-release cleanup was not confirmed",
                captured_reference=self._reference,
                raw_trace_evidence_by_axis=self._raw_trace_evidence(),
                torque_release_evidence_by_axis=cleanup_evidence,
            )
        result = replace(result, torque_release_evidence_by_axis=cleanup_evidence)
        return result

    def _run(self) -> RateTrialCompleted:
        self._check_owner()
        for axis in (1, 2):
            if not self.control.can_enable_confirmed(axis, True):
                enabled = self.control.set_can_enabled(axis, True)
                if enabled.get("status") != "ok" or enabled.get("enabled") is not True:
                    raise RuntimeError(f"axis {axis} drive enable was not confirmed: {enabled}")
        # A prior trial returns to its own captured origin. Release both axis
        # references, then establish fresh 0x31 origins for this trial.
        for axis in (1, 2):
            if self.control.has_reference(axis):
                result = self.control.release_position_reference(axis)
                if result.get("status") != "ok":
                    raise RuntimeError(f"axis {axis} reference release failed: {result}")
        for axis in (1, 2):
            limits = (-60.0, 60.0) if axis == 1 else (None, None)
            result = self.control.capture_position_reference(
                axis, minimum_angle_deg=limits[0], maximum_angle_deg=limits[1]
            )
            if result.get("status") != "ok":
                raise RuntimeError(f"fresh axis {axis} 0x31 reference failed: {result}")
        snapshot = self.control.motion_snapshot()
        axes = snapshot.get("axes")
        if not isinstance(axes, Mapping):
            raise RuntimeError("motion snapshot lacks both reference coordinates")
        captured_monotonic = time.monotonic()
        self._reference = CapturedEncoderReference(
            int(axes["1"]["reference_coordinate_counts"]),
            int(axes["2"]["reference_coordinate_counts"]),
            captured_monotonic,
            datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
        )
        reference_generation = {axis: self.control.reference_generation(axis) for axis in (1, 2)}
        self._reference_generations = reference_generation
        feedback = self.control.encoder_feedback_source(self.owner_id)
        if feedback is None:
            raise RuntimeError("pinned CAN owner's Encoder feedback source is unavailable")
        # Each axis has an independent software cursor, captured atomically.
        initial_windows = feedback.samples_since_sequences({1: 0, 2: 0})
        start_sequences = {window.axis: window.latest_sequence for window in initial_windows}
        rings = {axis: MotionTraceCapture(self.control, self.owner_id, axis) for axis in (1, 2)}
        self._rings = rings
        for capture in rings.values():
            capture.start(start_sequences)
        self._check_cancelled()
        rate_result = self.control.set_update_rate(self.request.target_rate_hz)
        if rate_result.get("status") != "ok":
            raise RuntimeError(f"position update rate was not accepted: {rate_result}")
        self._check_cancelled()
        waypoints = [
            {1: point.pan_degrees, 2: point.tilt_degrees}
            for point in self.request.path.round_trip_waypoints[1:]
        ]
        started_at = time.monotonic()
        motion = self.control.set_waypoints(
            waypoints, t_ref_seconds=self.request.t_ref_seconds,
            update_rate_hz=self.request.target_rate_hz, session_id=self.session_id,
        )
        if motion.get("status") not in {"accepted", "already_at_target"}:
            raise RuntimeError(f"fixed round-trip path was not accepted: {motion}")
        self._motion_accepted = motion.get("status") == "accepted"
        current_path = self._wait_for_path()
        path_id = str(current_path["path_id"])
        self._path_id = path_id
        route_duration = _estimated_route_duration_seconds(self.request)
        deadline = time.monotonic() + _motion_deadline_seconds(route_duration)
        settled = False
        while time.monotonic() < deadline:
            self._check_owner()
            if self._cancelled.is_set():
                self.cancel()
                self._wait_settled(time.monotonic() + 30.0)
                raise _Cancelled("rate trial cancelled after controlled stop")
            for capture in rings.values():
                capture.drain()
            state = self.control.motion_snapshot()
            axis_states = state["axes"]
            if not self.control.has_active_motion():
                if all(axis_states[str(axis)].get("state") == "settled"
                       and axis_states[str(axis)].get("position_accuracy_within_tolerance") is True
                       for axis in (1, 2)):
                    settled = True
                    break
                raise RuntimeError("round-trip ended without confirmed encoder-settled endpoints")
            time.sleep(0.01)
        if not settled:
            self.cancel()
            self._wait_settled(time.monotonic() + 30.0)
            raise RuntimeError("rate trial exceeded its controlled motion deadline")
        # Require fresh paired endpoint cycles after the last F5 write.
        settle_deadline = time.monotonic() + 5.0
        while time.monotonic() < settle_deadline:
            for capture in rings.values():
                capture.drain()
            if all(self._has_three_fresh_cycles(axis, rings[axis]) for axis in (1, 2)):
                break
            time.sleep(0.02)
        else:
            raise RuntimeError("fresh post-motion 0x31/0x32 paired endpoint cycles are unavailable")
        self._check_owner()
        policy = {
            axis: self._build_axis_policy(axis, rings[axis], start_sequences,
                                         reference_generation[axis], path_id, started_at)
            for axis in (1, 2)
        }
        if any(item.integrity_gaps for item in policy.values()):
            raise RuntimeError("rate evidence window incomplete: " + "; ".join(
                f"axis {axis}: {', '.join(item.integrity_gaps)}" for axis, item in policy.items()
                if item.integrity_gaps
            ))
        f5_errors = sum(
            int(row.get("write_status") == "write_error")
            for capture in rings.values() for row in capture.f5_rows
        )
        motion_evidence = MotionAcceptanceEvidence(
            runtime_settled=True,
            f5_write_error_count=f5_errors,
            axes=tuple(
                axis_policy.motion.axes[0] for axis_policy in (policy[1], policy[2])
            ),
        )
        writes = self._successful_writes_per_segment(rings, path_id)
        raw_trace_evidence = self._raw_trace_evidence()
        return RateTrialCompleted(
            tuple(AxisRateEvidence(
                MotionAxis.PAN if axis == 1 else MotionAxis.TILT, policy[axis].rate
            ) for axis in (1, 2)),
            motion_evidence,
            writes,
            self._reference,
            raw_trace_evidence,
        )

    def _raw_trace_evidence(self) -> dict[str, object]:
        result: dict[str, object] = {}
        for axis, capture in self._rings.items():
            try:
                capture.drain()
            except Exception:
                # Preserve what was already copied even if the live ring can
                # no longer be drained during a failure/cancellation path.
                pass
            result[str(axis)] = {
                "owner_instance_id": self.owner_id,
                "path_id": self._path_id,
                "reference_generation": self._reference_generations.get(axis),
                "encoder_source": self.encoder_sources_by_axis.get(axis),
                "f5_rows": list(capture.f5_rows),
                "encoder_rows": list(capture.encoder_trace_rows),
                "speed_rows": list(capture.speed_trace_rows),
                "feedback_cycles": [cycle.as_dict() for cycle in capture.cycles],
            }
        return result

    def _successful_writes_per_segment(self, rings: Mapping[int, MotionTraceCapture],
                                       path_id: str) -> tuple[int, ...]:
        segment_count = 2 * len(self.request.path.waypoints)
        counts_by_axis = {axis: [0] * segment_count for axis in (1, 2)}
        for axis in (1, 2):
            for row in rings[axis].f5_rows:
                if row.get("path_id") != path_id or row.get("hold") is True:
                    continue
                index = row.get("path_segment_index")
                count = row.get("path_segment_count")
                if (isinstance(index, bool) or not isinstance(index, int)
                        or isinstance(count, bool) or count != segment_count
                        or not 0 <= index < segment_count):
                    raise RuntimeError("F5 trace lacks valid planner segment attribution")
                if row.get("write_status") == "success":
                    counts_by_axis[axis][index] += 1
        # A planner segment is adequately sampled only when both axes have
        # that many successful receipts. Never add independent axis writes as
        # if they were distinct moments on the shared path timeline.
        return tuple(
            min(counts_by_axis[1][index], counts_by_axis[2][index])
            for index in range(segment_count)
        )

    def _build_axis_policy(self, axis: int, capture: MotionTraceCapture,
                           start_sequences: Mapping[int, int], reference_generation: int,
                           path_id: str, start: float):
        capture.assert_healthy()
        axis_id = MotionAxis.PAN if axis == 1 else MotionAxis.TILT
        current_f5 = self.control.f5_trace(axis)
        current_cycles = self.control.feedback_cycles(axis)
        f5_cursor = capture.cursors.f5_sequence
        provenance = TraceProvenance(
            self.owner_id, self.owner_id, True, f"{self.session_id}:clock", path_id,
            reference_generation,
        )
        enc = self.control.encoder_samples_since_sequences(self.owner_id, start_sequences)
        sample_window = next(window for window in enc if window.axis == axis)
        expected_source = self.encoder_sources_by_axis.get(axis)
        observed_sources = {sample.source for sample in sample_window.samples}
        if expected_source not in {"poll", "auto_return"}:
            raise RuntimeError(f"axis {axis} has no authoritative Encoder source configuration")
        if observed_sources != {expected_source}:
            raise RuntimeError(
                f"axis {axis} Encoder source is mixed or mismatched: "
                f"expected {expected_source}, observed {sorted(observed_sources)}"
            )
        metadata = {
            int(row["source_sequence"]): EncoderSampleMetadata(
                int(row["stream_generation"]), float(row["sample_age_seconds"])
            )
            for row in capture.encoder_trace_rows
            if row.get("sample_kind") == "raw_encoder_0x35_telemetry"
            and isinstance(row.get("source_sequence"), int)
            and isinstance(row.get("stream_generation"), int)
            and isinstance(row.get("sample_age_seconds"), (int, float))
        }
        moving_times = [
            float(row.get("write_completed_monotonic_seconds") or row.get("attempt_completed_monotonic_seconds"))
            for row in capture.f5_rows
            if row.get("path_id") == path_id and row.get("write_status") == "success"
            and row.get("hold") is not True and row.get("velocity_degrees_per_second") != 0
            and (row.get("write_completed_monotonic_seconds") is not None
                 or row.get("attempt_completed_monotonic_seconds") is not None)
        ]
        if not moving_times:
            raise RuntimeError(f"axis {axis} has no moving F5 receipts")
        end = max(moving_times)
        endpoint_cycles = _post_motion_endpoint_cycles(capture.cycles, end)
        endpoint_ids = {cycle.read_cycle_id for cycle in endpoint_cycles}
        if len(endpoint_cycles) < 3:
            raise RuntimeError(f"axis {axis} lacks three post-motion endpoint cycles")
        endpoint_settle_rows = tuple(
            row for row in capture.encoder_trace_rows
            if row.get("sample_kind") == "settle_feedback"
            and row.get("read_cycle_id") in endpoint_ids
        )
        endpoint_speed_rows = tuple(
            row for row in capture.speed_trace_rows
            if row.get("sample_kind") == "speed_feedback"
            and row.get("read_cycle_id") in endpoint_ids
        )
        offset = max(
            abs(point.pan_degrees if axis == 1 else point.tilt_degrees)
            for point in self.request.path.waypoints
        )
        built = build_phase1_evidence_window(
            Phase1EvidenceWindowRequest(
                axis_id, self.request.target_rate_hz, path_id, reference_generation,
                self.owner_id, expected_source, start, end, offset, True,
            ),
            f5=F5TraceSnapshot(
                axis_id, provenance, f5_cursor,
                int(capture.f5_rows[0]["sequence"]) if capture.f5_rows else None,
                int(current_f5["latest_sequence"]),
                max(0, int(current_f5["dropped_samples"]) - capture.cursors.f5_dropped),
                tuple(capture.f5_rows),
            ),
            raw_encoder=RawEncoderSnapshot(
                axis_id, provenance, sample_window, time.monotonic(), metadata,
            ),
            settle=SettleCycleSnapshot(
                axis_id, provenance, endpoint_cycles[0].read_cycle_id - 1,
                endpoint_cycles[0].read_cycle_id,
                endpoint_cycles[-1].read_cycle_id,
                max(0, int(current_cycles["dropped_cycles"]) - capture.cursors.cycle_dropped),
                endpoint_cycles, endpoint_settle_rows, endpoint_speed_rows,
            ),
        )
        return built.policy_evidence

    def _cleanup_trial(self) -> dict[str, object]:
        cleanup_evidence: dict[str, object] = {}
        self._cleanup_evidence = cleanup_evidence
        if self.control.has_active_motion():
            for axis in (1, 2):
                if self.control.has_active_motion():
                    response = self.control.request_stop(axis)
                    if response.get("status") != "stopping":
                        raise RuntimeError(f"axis {axis} controlled stop was not accepted: {response}")
            self._wait_settled(time.monotonic() + 30.0)
        for axis in (1, 2):
            if self.control.has_reference(axis):
                response = self.control.release_position_reference(axis)
                if response.get("status") != "ok" or self.control.has_reference(axis):
                    raise RuntimeError(f"axis {axis} position reference did not release: {response}")
        for axis in (1, 2):
            record: dict[str, object] = {
                "axis": axis,
                "command_started_monotonic_ns": time.monotonic_ns(),
                "command": {"enabled": False},
            }
            cleanup_evidence[str(axis)] = record
            try:
                response = self.control.set_can_enabled(axis, False)
                record["command_response"] = dict(response)
                record["command_completed_monotonic_ns"] = time.monotonic_ns()
                readback = self.control.can_enable_confirmed(axis, False)
                record["readback"] = {"enabled": False, "confirmed": readback}
                record["readback_monotonic_ns"] = time.monotonic_ns()
                record["confirmed"] = (
                    response.get("status") == "ok"
                    and response.get("enabled") is False
                    and readback
                )
            except Exception as error:
                record["error"] = f"{type(error).__name__}: {error}"
                record["confirmed"] = False
            if record["confirmed"] is not True:
                raise RuntimeError(f"axis {axis} torque release/readback was not confirmed: {record}")
        return cleanup_evidence

    def _wait_for_path(self) -> Mapping[str, object]:
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self._check_owner()
            path = self.control.motion_snapshot().get("coordinated_path")
            if isinstance(path, Mapping) and path.get("path_id"):
                return path
            time.sleep(0.01)
        raise RuntimeError("motion runtime did not publish path identity")

    def _has_three_fresh_cycles(self, axis: int, capture: MotionTraceCapture) -> bool:
        # Count from the cursor taken at capture start, not ``cycle_after``:
        # drain() advances that to the newest row it consumed, which would hide
        # the endpoint cycles already drained before this wait.
        result = self.control.feedback_cycles(
            axis, after_read_cycle_id=capture.cursors.cycle_id, limit=8192
        )
        cycles = [row for row in result["cycles"] if row.get("status") == "complete"
                  and row.get("encoder_received_monotonic_ns") is not None
                  and row.get("speed_received_monotonic_ns") is not None]
        return len(cycles) >= 3

    def _wait_settled(self, deadline: float) -> None:
        while time.monotonic() < deadline:
            self._check_owner()
            if not self.control.has_active_motion():
                return
            time.sleep(0.01)
        raise RuntimeError("controlled stop did not settle before the cleanup deadline")

    def _check_owner(self) -> None:
        if not self.control.owner_is_current(self.owner_id):
            raise RuntimeError("monolithic CAN owner changed during rate trial")

    def _check_cancelled(self) -> None:
        if self._cancelled.is_set():
            raise _Cancelled("rate trial cancelled before path admission")


class _Cancelled(RuntimeError):
    pass


def _estimated_route_duration_seconds(request: RateTrialRequest) -> float:
    length = request.path_length_radians
    if length is None:
        raise ValueError("rate trial requires the server-derived runtime curve length")
    if length <= 0:
        raise ValueError("rate trial route must have positive spherical length")
    # T_ref uses the runtime's normalized smooth planner curve length.
    estimate = request.t_ref_seconds * length / math.pi
    if estimate <= 0 or not math.isfinite(estimate):
        raise ValueError("rate trial route duration is not finite and positive")
    return estimate


def _motion_deadline_seconds(estimated_route_duration: float) -> float:
    """Bound motion wait to 2x the plan plus 2s, with 5s/120s limits."""
    return min(120.0, max(5.0, estimated_route_duration * 2.0 + 2.0))


def _post_motion_endpoint_cycles(cycles, last_moving_f5_time: float):
    """Use endpoint read cycles only after the final moving F5 receipt."""
    return tuple(
        cycle for cycle in cycles
        if cycle.encoder_received_monotonic_ns is not None
        and cycle.encoder_received_monotonic_ns / 1_000_000_000 >= last_moving_f5_time
    )
