from __future__ import annotations

from types import SimpleNamespace
import threading
from datetime import datetime, timezone
import time
from pathlib import Path

import pytest

from gimbalctl.phase1.coordinator_contracts import RateTrialRequest
from gimbalctl.phase1.path import (
    TORQUE_RELEASE_CANARY_CONFIRMATION,
    PanTiltWaypoint,
    Phase1StudyPath,
    TorqueReleaseCanaryAcknowledgement,
)
from phase1_api.rate_trial_operation import Phase1RateTrialOperation, _post_motion_endpoint_cycles
from phase1_api.candidate_api_adapter import Phase1CandidateApiAdapter
from phase1_api.study_api_adapter import Phase1StudyApiAdapter
from gimbalctl.phase1.archive.store import ClockAnchor, Phase1StudyArchive
from gimbalctl.phase1.archive.reader import read_phase1_archive
from gimbalctl.phase1.coordinator_contracts import RateTrialCompleted
from gimbalctl.phase1.path import CapturedEncoderReference
from gimbalctl.phase1.session_recorder import Phase1StudySessionRecorder


def _request() -> RateTrialRequest:
    path = Phase1StudyPath(
        (PanTiltWaypoint(20, 30), PanTiltWaypoint(-10, -15)),
        TorqueReleaseCanaryAcknowledgement(
            TORQUE_RELEASE_CANARY_CONFIRMATION, "2026-10-05T00:00:00Z"
        ),
    )
    return RateTrialRequest(100, 1.5, 1, path, 1.0)


def test_candidate_and_study_adapters_share_neutral_owner_boundary() -> None:
    assert not issubclass(Phase1StudyApiAdapter, Phase1CandidateApiAdapter)
    assert Phase1CandidateApiAdapter.__bases__[0].__name__ == "MonolithicCanOwnerAdapter"
    assert Phase1StudyApiAdapter.__bases__[0].__name__ == "MonolithicCanOwnerAdapter"


def test_power_off_barrier_rejects_new_workflow_reservation() -> None:
    api = SimpleNamespace(
        _motor_command_gate=threading.RLock(),
        _experiment_lock=threading.RLock(),
        _experiment_session_id=None,
        _experiment_motion_mode=None,
        _stationary_encoder_capture_reserved=False,
        stationary_capture_reserved=lambda: False,
        _power_off_in_progress=True,
    )

    with pytest.raises(RuntimeError, match="power-off transition"):
        Phase1StudyApiAdapter(api).reserve_study("new-session")


def test_study_adapter_rechecks_pinned_owner_immediately_before_path_admission() -> None:
    old_owner = SimpleNamespace(instance_id="old", running=True)
    api = SimpleNamespace(
        _motor_command_gate=threading.RLock(),
        _experiment_lock=threading.RLock(),
        _position_setpoint_gate=threading.RLock(),
        _experiment_session_id="session",
        _experiment_motion_mode="phase1_study",
        _can_owner=SimpleNamespace(instance_id="replacement", running=True),
    )
    api.current_can_owner = lambda: api._can_owner
    adapter = Phase1StudyApiAdapter(api)
    adapter._pinned_owner = old_owner

    with pytest.raises(RuntimeError, match="CAN owner changed"):
        adapter.set_waypoints([{1: 10, 2: 10}], t_ref_seconds=1.0,
                              update_rate_hz=100, session_id="session")


def test_write_counts_are_attributed_to_actual_planner_segments() -> None:
    operation = Phase1RateTrialOperation.__new__(Phase1RateTrialOperation)
    operation.request = _request()
    rings = {
        axis: SimpleNamespace(f5_rows=[])
        for axis in (1, 2)
    }
    # There are four route segments. Segment 2 is intentionally undersampled.
    for axis, rows in rings.items():
        for index, amount in enumerate((3, 5, 1, 4)):
            rows.f5_rows.extend(
                {
                    "path_id": "path-1",
                    "path_segment_index": index,
                    "path_segment_count": 4,
                    "write_status": "success",
                    "hold": False,
                }
                for _ in range(amount)
            )
        rows.f5_rows.append({"path_id": "other", "path_segment_index": 0,
                             "path_segment_count": 4, "write_status": "success"})

    assert operation._successful_writes_per_segment(rings, "path-1") == (3, 5, 1, 4)


def test_three_writes_on_each_axis_do_not_add_to_six_for_sample_floor() -> None:
    operation = Phase1RateTrialOperation.__new__(Phase1RateTrialOperation)
    operation.request = _request()
    rings = {
        axis: SimpleNamespace(f5_rows=[
            {"path_id": "path-1", "path_segment_index": segment,
             "path_segment_count": 4, "write_status": "success", "hold": False}
            for segment in range(4) for _ in range(3)
        ])
        for axis in (1, 2)
    }

    assert operation._successful_writes_per_segment(rings, "path-1") == (3, 3, 3, 3)
    assert min(operation._successful_writes_per_segment(rings, "path-1")) < 5


def test_write_counts_reject_missing_or_inconsistent_segment_attribution() -> None:
    operation = Phase1RateTrialOperation.__new__(Phase1RateTrialOperation)
    operation.request = _request()
    rings = {
        axis: SimpleNamespace(f5_rows=[{
            "path_id": "path-1", "path_segment_index": 0,
            "path_segment_count": 3, "write_status": "success",
        }])
        for axis in (1, 2)
    }

    with pytest.raises(RuntimeError, match="planner segment attribution"):
        operation._successful_writes_per_segment(rings, "path-1")


def test_endpoint_evidence_excludes_in_motion_feedback_before_final_write() -> None:
    cycles = (
        SimpleNamespace(read_cycle_id=4, encoder_received_monotonic_ns=99_000_000_000),
        SimpleNamespace(read_cycle_id=5, encoder_received_monotonic_ns=100_000_000_000),
        SimpleNamespace(read_cycle_id=6, encoder_received_monotonic_ns=101_000_000_000),
    )

    endpoint = _post_motion_endpoint_cycles(cycles, 100.0)

    assert tuple(cycle.read_cycle_id for cycle in endpoint) == (5, 6)


def test_operation_rejects_encoder_source_join_mismatch() -> None:
    class Capture:
        cursors = SimpleNamespace(f5_sequence=1, cycle_id=1, f5_dropped=0, cycle_dropped=0)
        f5_rows = []
        encoder_trace_rows = []
        cycles = []
        speed_trace_rows = []

        def assert_healthy(self):
            return None

    class Control:
        def f5_trace(self, *_args, **_kwargs):
            return {"latest_sequence": 1, "dropped_samples": 0}
        def feedback_cycles(self, *_args, **_kwargs):
            return {"latest_read_cycle_id": 1, "dropped_cycles": 0}
        def encoder_samples_since_sequences(self, *_args, **_kwargs):
            sample = SimpleNamespace(source="auto_return")
            return (SimpleNamespace(axis=1, samples=(sample,)),)

    operation = Phase1RateTrialOperation(Control(), "session", "owner", _request(), {1: "poll"})

    with pytest.raises(RuntimeError, match="mixed or mismatched"):
        operation._build_axis_policy(1, Capture(), {1: 0}, 1, "path", 1.0)


class _Feedback:
    def samples_since_sequences(self, _sequences):
        return tuple(SimpleNamespace(axis=axis, latest_sequence=0, samples=()) for axis in (1, 2))


class _OperationControl:
    def __init__(self, *, current_owner=True, cancel_on_rate=False, block_path=False,
                 fail_disable_axis=None):
        self.current_owner = current_owner
        self.cancel_on_rate = cancel_on_rate
        self.block_path = block_path
        self.operation = None
        self.references = set()
        self.enabled = {1: True, 2: True}
        self.cleanup = []
        self.active = False
        self.waypoint_call = None
        self.path_id = "path-test"
        self.fail_disable_axis = fail_disable_axis

    def owner_is_current(self, _owner): return self.current_owner
    def can_enable_confirmed(self, axis, enabled): return self.enabled[axis] is enabled
    def set_can_enabled(self, axis, enabled):
        if not enabled and axis == self.fail_disable_axis:
            return {"status": "error", "enabled": True, "error": "ack missing"}
        self.enabled[axis] = enabled
        self.cleanup.append(("enable", axis, enabled))
        return {"status": "ok", "enabled": enabled}
    def has_reference(self, axis): return axis in self.references
    def release_position_reference(self, axis):
        self.references.discard(axis)
        self.cleanup.append(("release", axis))
        return {"status": "ok"}
    def capture_position_reference(self, axis, **_limits):
        self.references.add(axis)
        return {"status": "ok"}
    def motion_snapshot(self):
        return {
            "axes": {str(axis): {"reference_coordinate_counts": axis * 100,
                                 "state": "settled",
                                 "position_accuracy_within_tolerance": True}
                     for axis in (1, 2)},
            "coordinated_path": {"path_id": self.path_id},
        }
    def reference_generation(self, _axis): return 1
    def encoder_feedback_source(self, _owner): return _Feedback()
    def encoder_samples_since_sequences(self, _owner, _sequences): return _Feedback().samples_since_sequences({})
    def f5_trace(self, _axis, *, after_sequence=0, limit=None):
        return {"latest_sequence": 0, "dropped_samples": 0, "first_available_sequence": None, "samples": []}
    def encoder_trace(self, _axis, *, after_sequence=0, limit=None):
        return {"latest_sequence": 0, "dropped_samples": 0, "first_available_sequence": None, "samples": []}
    def speed_trace(self, _axis, *, after_sequence=0, limit=None):
        return {"latest_sequence": 0, "dropped_samples": 0, "first_available_sequence": None, "samples": []}
    def feedback_cycles(self, _axis, *, after_read_cycle_id=0, limit=None):
        return {"latest_read_cycle_id": 0, "dropped_cycles": 0, "first_available_read_cycle_id": None, "cycles": []}
    def set_update_rate(self, _rate):
        if self.cancel_on_rate:
            self.operation.cancel()
        return {"status": "ok"}
    def set_waypoints(self, waypoints, **kwargs):
        self.waypoint_call = (waypoints, kwargs)
        if self.block_path:
            return {"status": "blocked", "reason": "fake rejection"}
        self.active = True
        return {"status": "accepted", "path": {"path_id": self.path_id}}
    def has_active_motion(self): return self.active
    def request_stop(self, _axis):
        self.active = False
        return {"status": "stopping"}


def test_operation_owner_loss_fails_closed_and_releases_torque() -> None:
    control = _OperationControl(current_owner=False)
    operation = Phase1RateTrialOperation(control, "session", "owner", _request(), {1: "poll", 2: "poll"})

    result = operation.wait()

    assert result.__class__.__name__ == "RateTrialFailed"
    assert "owner changed" in result.reason
    assert control.enabled == {1: False, 2: False}


def test_operation_sends_the_full_fixed_round_trip_to_the_existing_path_adapter() -> None:
    control = _OperationControl(block_path=True)
    operation = Phase1RateTrialOperation(control, "session", "owner", _request(), {1: "poll", 2: "poll"})

    result = operation.wait()

    expected = [
        {1: point.pan_degrees, 2: point.tilt_degrees}
        for point in _request().path.round_trip_waypoints[1:]
    ]
    assert result.__class__.__name__ == "RateTrialFailed"
    assert "fixed round-trip path was not accepted" in result.reason
    assert control.waypoint_call[0] == expected
    assert control.waypoint_call[1] == {
        "t_ref_seconds": 1.5, "update_rate_hz": 100, "session_id": "session"
    }
    assert control.references == set()
    assert control.enabled == {1: False, 2: False}


def test_operation_happy_path_reduces_full_feedback_and_returns_raw_archive_rows(monkeypatch, tmp_path) -> None:
    from gimbalctl.encoder.feedback_models import EncoderAxisSampleWindow, EncoderSample
    from gimbalctl.can.frames import CanFrame
    from gimbalctl.motion.feedback_cycle import MotionFeedbackCycle, MotionReadbackCycleStatus
    from gimbalctl.phase1.evidence.window import (
        build_phase1_evidence_window,
    )
    import phase1_api.rate_trial_operation as operation_module

    class Capture:
        def __init__(self, control, owner, axis):
            self.axis = axis
            self.cursors = SimpleNamespace(
                f5_sequence=0, f5_dropped=0, cycle_id=0, cycle_dropped=0
            )
            self.cycle_after = 0
            self.f5_rows = control.raw_by_axis[axis][0]
            self.encoder_trace_rows = control.raw_by_axis[axis][1]
            self.speed_trace_rows = control.raw_by_axis[axis][2]
            self.cycles = list(control.raw_by_axis[axis][3])

        def start(self, _sequences):
            return self.cursors

        def drain(self):
            return None

        def assert_healthy(self):
            return None

    class Control(_OperationControl):
        def __init__(self):
            super().__init__()
            self.active = False
            self.windows = {}
            self.raw_by_axis = {}

        def has_active_motion(self):
            # The fake planner publishes an accepted path already at its
            # settled endpoint; the operation still consumes the full traces.
            return False

        def encoder_samples_since_sequences(self, _owner, _sequences):
            return tuple(self.windows[axis] for axis in (1, 2))

        def f5_trace(self, axis, *, after_sequence=0, limit=None):
            return {"latest_sequence": 20, "dropped_samples": 0,
                    "first_available_sequence": 1, "samples": self.raw_by_axis[axis][0]}

        def encoder_trace(self, axis, *, after_sequence=0, limit=None):
            return {"latest_sequence": 20, "dropped_samples": 0,
                    "first_available_sequence": 1, "samples": self.raw_by_axis[axis][1]}

        def speed_trace(self, axis, *, after_sequence=0, limit=None):
            return {"latest_sequence": 3, "dropped_samples": 0,
                    "first_available_sequence": 1, "samples": self.raw_by_axis[axis][2]}

        def feedback_cycles(self, axis, *, after_read_cycle_id=0, limit=None):
            cycles = self.raw_by_axis[axis][3]
            return {"latest_read_cycle_id": 3, "dropped_cycles": 0,
                    "first_available_read_cycle_id": 1,
                    "cycles": [cycle.as_dict() for cycle in cycles]}

    control = Control()
    for axis in (1, 2):
        f5_rows = tuple({
            "sequence": seq, "path_id": "path-test", "generation": 1,
            "stale_generation_at_completion": False, "hold": False,
            "velocity_degrees_per_second": 5.0, "write_status": "success",
            "write_timing_source": "can_tx_receipt",
            "write_completed_monotonic_seconds": 10 + (seq - 1) * 0.01,
            "attempt_completed_monotonic_seconds": 10 + (seq - 1) * 0.01,
            "path_segment_index": (seq - 1) // 5, "path_segment_count": 4,
        } for seq in range(1, 21))
        samples = tuple(EncoderSample(
            axis=axis, node_id=axis, sequence=seq, raw_counts=1000 + seq,
            received_at_utc=1000 + seq * 0.01,
            received_at_monotonic=10 + (seq - 1) * 0.01,
            source="poll", request_sequence=seq, period_seconds=0.01,
            raw_frame=CanFrame(axis, bytes((0x35,))),
        ) for seq in range(1, 21))
        cycles = tuple(MotionFeedbackCycle(
            node_id=axis, read_cycle_id=seq, owner_instance_id="owner",
            status=MotionReadbackCycleStatus.COMPLETE,
            cycle_started_monotonic_ns=int((10.201 + (seq - 1) * 0.11) * 1e9),
            encoder_request_started_monotonic_ns=int((10.201 + (seq - 1) * 0.11) * 1e9),
            encoder_received_monotonic_ns=int((10.202 + (seq - 1) * 0.11) * 1e9),
            coordinate_counts=1000 + seq,
            speed_request_started_monotonic_ns=int((10.203 + (seq - 1) * 0.11) * 1e9),
            speed_received_monotonic_ns=int((10.204 + (seq - 1) * 0.11) * 1e9),
            speed_rpm=0,
        ) for seq in (1, 2, 3))
        encoder_rows = tuple({
            "sequence": seq, "sample_kind": "raw_encoder_0x35_telemetry",
            "source_sequence": seq, "stream_generation": 2,
            "sample_age_seconds": 0.001,
            "received_at_monotonic_seconds": sample.received_at_monotonic,
            "raw_encoder_counts": sample.raw_counts,
        } for seq, sample in enumerate(samples, 1))
        feedback_rows = tuple({
            "read_cycle_id": seq, "sample_kind": "settle_feedback",
            "owner_instance_id": "owner", "tracking_error_degrees": 0.1,
            "coordinate_counts": 1000 + seq,
            "received_monotonic_ns": cycle.encoder_received_monotonic_ns,
        } for seq, cycle in enumerate(cycles, 1))
        speed_rows = tuple({
            "read_cycle_id": seq, "sample_kind": "speed_feedback",
            "owner_instance_id": "owner", "velocity_degrees_per_second": 0.1,
            "speed_rpm": 0,
            "received_monotonic_ns": cycle.speed_received_monotonic_ns,
        } for seq, cycle in enumerate(cycles, 1))
        control.windows[axis] = EncoderAxisSampleWindow(
            axis, axis, 0, 1, 20, 0, 0, samples
        )
        control.raw_by_axis[axis] = (
            list(f5_rows), list(encoder_rows + feedback_rows), list(speed_rows), cycles
        )

    class Feedback:
        def samples_since_sequences(self, _sequences):
            return tuple(SimpleNamespace(axis=axis, latest_sequence=0, samples=()) for axis in (1, 2))

    control.encoder_feedback_source = lambda _owner: Feedback()
    control.reference_generation = lambda _axis: 1
    monkeypatch.setattr(operation_module, "MotionTraceCapture", Capture)
    monkeypatch.setattr(operation_module.time, "monotonic", lambda: 10.0)
    monkeypatch.setattr(operation_module.time, "monotonic_ns", lambda: 10_000_000_000)
    monkeypatch.setattr(operation_module.time, "sleep", lambda _seconds: None)

    def reduce_axis(request, *, f5, raw_encoder, settle):
        return build_phase1_evidence_window(
            request, f5=f5, raw_encoder=raw_encoder, settle=settle
        )

    monkeypatch.setattr(operation_module, "build_phase1_evidence_window", reduce_axis)
    operation = Phase1RateTrialOperation(
        control, "session", "owner", _request(), {1: "poll", 2: "poll"}
    )

    result = operation.wait()

    assert isinstance(result, RateTrialCompleted), getattr(result, "reason", None)
    assert len(result.axis_evidence) == 2
    assert all(item.evidence.encoder_rate_hz is not None for item in result.axis_evidence)
    assert all(len(axis.endpoint_samples) == 3 for axis in result.motion_evidence.axes)
    assert result.successful_writes_per_segment == (5, 5, 5, 5)
    assert set(result.torque_release_evidence_by_axis) == {"1", "2"}
    assert all(
        row["confirmed"] is True
        and row["readback"]["enabled"] is False
        and row["readback_monotonic_ns"] >= row["command_started_monotonic_ns"]
        for row in result.torque_release_evidence_by_axis.values()
    )
    assert set(result.raw_trace_evidence_by_axis) == {"1", "2"}
    for axis in ("1", "2"):
        evidence = result.raw_trace_evidence_by_axis[axis]
        assert len(evidence["f5_rows"]) == 20
        assert len([row for row in evidence["encoder_rows"]
                    if row.get("sample_kind") == "raw_encoder_0x35_telemetry"]) == 20
        assert len(evidence["feedback_cycles"]) == 3

    archive = Phase1StudyArchive.create(
        tmp_path, session_id="phase1-operation-happy-path", anchor=ClockAnchor.capture()
    )
    Phase1StudySessionRecorder(archive, "phase1-operation-happy-path").rate_trial_port_finished(
        _request(), result, None
    )
    archive.finalize()
    diagnostics = []
    _manifest, rows, _counts, _malformed, _integrity = read_phase1_archive(
        archive.directory, diagnostics, include_rows=True
    )
    persisted = [
        row[1]["data"] for row in rows["sample"]
        if row[1].get("name") == "phase1_rate_trial_raw"
    ]
    assert not diagnostics
    assert len(persisted) == 2 * (20 + 23 + 3 + 3)
    assert {row["family"] for row in persisted} == {
        "f5_rows", "encoder_rows", "speed_rows", "feedback_cycles"
    }
    finished = next(
        row[1]["data"] for row in rows["event"]
        if row[1].get("name") == "rate_trial_port_finished"
    )
    archived_release = finished["torque_release_evidence_by_axis"]
    assert archived_release == result.torque_release_evidence_by_axis
    assert all(item["command"]["enabled"] is False for item in archived_release.values())


def test_unconfirmed_torque_release_is_failed_and_archive_keeps_partial_ack_evidence(
    tmp_path: Path,
) -> None:
    control = _OperationControl(fail_disable_axis=2)
    result = Phase1RateTrialOperation(
        control, "session", "owner", _request(), {1: "poll", 2: "poll"}
    ).wait()

    assert result.__class__.__name__ == "RateTrialFailed"
    assert "torque release/readback was not confirmed" in result.reason
    assert result.torque_release_evidence_by_axis["1"]["confirmed"] is True
    assert result.torque_release_evidence_by_axis["2"]["confirmed"] is False
    archive = Phase1StudyArchive.create(
        tmp_path, session_id="phase1-operation-release-failed", anchor=ClockAnchor.capture()
    )
    Phase1StudySessionRecorder(archive, "phase1-operation-release-failed").rate_trial_port_finished(
        _request(), result, None
    )
    archive.finalize()
    diagnostics = []
    _manifest, rows, _counts, _malformed, _integrity = read_phase1_archive(
        archive.directory, diagnostics, include_rows=True
    )
    finished = next(
        row[1]["data"] for row in rows["event"]
        if row[1].get("name") == "rate_trial_port_finished"
    )
    assert not diagnostics
    assert finished["status"] == "failed"
    assert finished["torque_release_evidence_by_axis"]["2"]["confirmed"] is False


def test_operation_times_out_with_controlled_stop_and_cleanup(monkeypatch) -> None:
    import phase1_api.rate_trial_operation as operation_module

    now = [100.0]
    monkeypatch.setattr(operation_module.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(operation_module.time, "sleep", lambda _seconds: now.__setitem__(0, now[0] + 10.0))
    control = _OperationControl()
    operation = Phase1RateTrialOperation(control, "session", "owner", _request(), {1: "poll", 2: "poll"})

    result = operation.wait()

    assert result.__class__.__name__ == "RateTrialFailed"
    assert "motion deadline" in result.reason
    assert control.active is False
    assert control.references == set()
    assert control.enabled == {1: False, 2: False}


def test_short_route_motion_deadline_uses_route_scale_and_is_bounded() -> None:
    from phase1_api.rate_trial_operation import (
        _estimated_route_duration_seconds,
        _motion_deadline_seconds,
    )

    short = RateTrialRequest(500, 4.0, 1, Phase1StudyPath(
        (PanTiltWaypoint(0.01, 0.01),),
        TorqueReleaseCanaryAcknowledgement(
            TORQUE_RELEASE_CANARY_CONFIRMATION, "2026-10-05T00:00:00Z"
        ),
    ), 0.0005)
    route_duration = _estimated_route_duration_seconds(short)

    assert route_duration < 0.01
    assert _motion_deadline_seconds(route_duration) == 5.0
    assert _motion_deadline_seconds(10_000) == 120.0


def test_motion_trace_capture_refuses_unbounded_accumulation() -> None:
    from control_runtime.motion_trace_capture import MotionTraceCapture

    class Control:
        def encoder_samples_since_sequences(self, _owner, _sequences):
            return (SimpleNamespace(axis=1, latest_sequence=0),)

        def f5_trace(self, _axis, *, after_sequence=0, limit=None):
            return {"latest_sequence": 3, "dropped_samples": 0,
                    "first_available_sequence": 1,
                    "samples": [{"sequence": n} for n in (1, 2, 3)]}

        def encoder_trace(self, _axis, *, after_sequence=0, limit=None):
            return {"latest_sequence": 0, "dropped_samples": 0,
                    "first_available_sequence": None, "samples": []}

        speed_trace = encoder_trace

        def feedback_cycles(self, _axis, *, after_read_cycle_id=0, limit=None):
            return {"latest_read_cycle_id": 0, "dropped_cycles": 0,
                    "first_available_read_cycle_id": None, "cycles": []}

    capture = MotionTraceCapture(Control(), "owner", 1)
    capture.start({1: 0})
    capture.max_rows_per_stream = 2

    with pytest.raises(RuntimeError, match="bounded 2-row"):
        capture.drain()


def test_operation_cancel_before_path_cleans_fresh_references_and_drives() -> None:
    control = _OperationControl(cancel_on_rate=True)
    operation = Phase1RateTrialOperation(control, "session", "owner", _request(), {1: "poll", 2: "poll"})
    control.operation = operation

    result = operation.wait()

    assert result.__class__.__name__ == "RateTrialCancelled", result.reason
    assert control.references == set()
    assert control.enabled == {1: False, 2: False}
    assert {item[1] for item in control.cleanup if item[0] == "release"} == {1, 2}


def test_rate_trial_archive_recovers_raw_f5_encoder_and_read_cycle_rows(tmp_path: Path) -> None:
    anchor = ClockAnchor.capture()
    archive = Phase1StudyArchive.create(tmp_path, session_id="phase1-rate-raw", anchor=anchor)
    now = time.monotonic()
    reference = CapturedEncoderReference(100, 200, now, datetime.now(timezone.utc).isoformat())
    raw = {
        str(axis): {
            "owner_instance_id": "owner-1",
            "path_id": "path-1",
            "reference_generation": axis,
            "encoder_source": "poll",
            "f5_rows": [{"sequence": axis, "write_status": "success",
                         "write_completed_monotonic_seconds": now}],
            "encoder_rows": [{"source_sequence": axis, "received_at_monotonic_seconds": now,
                              "raw_encoder_counts": axis * 20}],
            "speed_rows": [],
            "feedback_cycles": [{"read_cycle_id": axis, "cycle_started_monotonic_ns": time.monotonic_ns(),
                                 "owner_instance_id": "owner-1"}],
        }
        for axis in (1, 2)
    }
    result = RateTrialCompleted((), None, (1, 1), reference, raw)
    recorder = Phase1StudySessionRecorder(archive, "phase1-rate-raw")
    recorder.rate_trial_port_finished(_request(), result, None)
    archive.finalize()

    diagnostics = []
    _manifest, rows, _counts, _malformed, _integrity = read_phase1_archive(
        archive.directory, diagnostics, include_rows=True
    )
    raw_rows = [item[1]["data"] for item in rows["sample"]
                if item[1].get("name") == "phase1_rate_trial_raw"]
    assert not diagnostics
    assert {(item["axis"], item["family"]) for item in raw_rows} >= {
        ("1", "f5_rows"), ("2", "f5_rows"), ("1", "encoder_rows"),
        ("2", "encoder_rows"), ("1", "feedback_cycles"), ("2", "feedback_cycles"),
    }


def test_fresh_endpoint_cycle_count_ignores_the_drain_cursor() -> None:
    requested = []

    class Control:
        def feedback_cycles(self, axis, *, after_read_cycle_id, limit):
            requested.append(after_read_cycle_id)
            row = {
                "status": "complete",
                "encoder_received_monotonic_ns": 1,
                "speed_received_monotonic_ns": 2,
            }
            return {"cycles": [row, row, row]}

    capture = SimpleNamespace(cycle_after=99, cursors=SimpleNamespace(cycle_id=4))
    operation = Phase1RateTrialOperation(Control(), "session", "owner", _request(), {1: "poll"})

    assert operation._has_three_fresh_cycles(1, capture) is True
    assert requested == [4]
