from __future__ import annotations

from collections import deque
import json
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Mapping

import pytest

from gimbalctl.encoder.feedback_models import EncoderAxisSampleWindow, EncoderSample
from gimbalctl.can.codec import checksum
from gimbalctl.can.frames import CanFrame
from gimbalctl.encoder.auto_return_capture import AutoReturnEncoderCaptureService
from gimbalctl.phase1.evidence.session import Phase1StudyEvidenceSession
from tools.control_runtime.encoder_auto_return_capture_routes import post_response


class _Feedback:
    axis_to_node = {1: 1, 2: 2}

    def __init__(self, *, missing_axis: int | None = None, source: str = "auto_return") -> None:
        self._lock = threading.Lock()
        self._samples = {axis: deque(maxlen=8) for axis in self.axis_to_node}
        self._sequence = {axis: 0 for axis in self.axis_to_node}
        self._overwrites = {axis: 0 for axis in self.axis_to_node}
        self._state = {axis: "disabled" for axis in self.axis_to_node}
        self._period = {axis: None for axis in self.axis_to_node}
        self._uncertain = {axis: False for axis in self.axis_to_node}
        self.missing_axis = missing_axis
        self.source = source
        self.config_calls: list[tuple[int, int]] = []
        self.fail_disable: set[int] = set()

    def configure_auto_return(self, node_id: int, *, period_ms: int, timeout: float = 0.5) -> None:
        assert timeout > 0
        axis = node_id
        self.config_calls.append((node_id, period_ms))
        if period_ms == 0 and node_id in self.fail_disable:
            self._uncertain[node_id] = True
            self._state[node_id] = "uncertain"
            raise TimeoutError("disable ACK missing")
        with self._lock:
            self._state[axis] = "disabled" if period_ms == 0 else "enabled"
            self._period[axis] = None if period_ms == 0 else period_ms
            self._uncertain[axis] = False
        if period_ms and axis != self.missing_axis:
            self.publish(axis)

    def metrics(self):
        with self._lock:
            return SimpleNamespace(axes={
                axis: SimpleNamespace(
                    auto_return_state=self._state[axis],
                    auto_return_period_ms=self._period[axis],
                    auto_return_uncertain=self._uncertain[axis],
                ) for axis in self.axis_to_node
            })

    def publish(self, axis: int) -> None:
        with self._lock:
            self._sequence[axis] += 1
            sequence = self._sequence[axis]
            node = self.axis_to_node[axis]
            ring = self._samples[axis]
            if len(ring) == ring.maxlen:
                self._overwrites[axis] += 1
            payload = bytes((0x35,)) + (1000 + sequence).to_bytes(6, "big", signed=True)
            ring.append(EncoderSample(
                axis=axis,
                node_id=node,
                sequence=sequence,
                raw_counts=1000 + sequence,
                received_at_utc=time.time(),
                received_at_monotonic=time.monotonic(),
                source=self.source,
                request_sequence=None,
                period_seconds=0.05,
                raw_frame=CanFrame(node, payload + bytes((checksum(node, payload),))),
            ))

    def samples_since_sequences(self, cursors: Mapping[int, int]):
        with self._lock:
            result = []
            for axis, node in self.axis_to_node.items():
                cursor = cursors[axis]
                ring = self._samples[axis]
                retained = tuple(sample for sample in ring if sample.sequence > cursor)
                latest = self._sequence[axis]
                missing = max(0, retained[0].sequence - cursor - 1) if retained else max(0, latest - cursor)
                result.append(EncoderAxisSampleWindow(
                    axis=axis,
                    node_id=node,
                    after_sequence=cursor,
                    oldest_sequence=ring[0].sequence if ring else None,
                    latest_sequence=latest,
                    ring_overwrites=self._overwrites[axis],
                    missing_sequences=missing,
                    samples=retained,
                ))
            return tuple(result)


class _Owner:
    running = True

    def __init__(self, feedback: _Feedback | None = None) -> None:
        self.encoder_feedback = feedback or _Feedback()
        self.motor_commands: list[str] = []

    def send_position(self, *_args, **_kwargs):
        self.motor_commands.append("F5")

    def send_speed(self, *_args, **_kwargs):
        self.motor_commands.append("F6")


def _service(tmp_path, owner_ref, *, ready=True):
    return AutoReturnEncoderCaptureService(
        archive_root=tmp_path,
        preflight=lambda: {
            "ready": ready,
            "axes_to_node": {1: 1, 2: 2},
            "axes": {"1": {"can_enabled": False, "speed_rpm": 0}, "2": {"can_enabled": False, "speed_rpm": 0}},
            "auto_return": {"1": "disabled", "2": "disabled"},
            "motor_commands_sent": False,
        },
        current_owner=lambda: owner_ref[0],
    )


def test_auto_return_capture_acknowledges_both_axes_records_raw_frames_then_disables(tmp_path) -> None:
    owner = _Owner()
    service = _service(tmp_path, [owner])
    started = service.start(period_ms=50)
    assert started.state == "capturing"
    assert started.configuration_acknowledged == {1: True, 2: True}
    owner.encoder_feedback.publish(1)
    owner.encoder_feedback.publish(2)
    completed = service.finalize()

    assert completed.state == "completed"
    assert completed.finalization is not None
    assert completed.finalization["complete"] is True
    assert owner.encoder_feedback.config_calls == [(1, 50), (2, 50), (1, 0), (2, 0)]
    assert completed.disable_acknowledged == {1: True, 2: True}
    assert owner.motor_commands == []
    events_path = tmp_path / started.session_id / "encoder-evidence" / started.session_id / "events.jsonl"
    events = [json.loads(line) for line in events_path.read_text(encoding="utf-8").splitlines()]
    start_event = next(event for event in events if event["name"] == "stationary_auto_return_capture_starting")
    preflight_axes = start_event["data"]["stationary_preflight"]["axes"]
    assert preflight_axes["1"]["readbacks"][-1]["source"] == "owner.encoder_feedback.metrics.recheck"
    assert preflight_axes["2"]["readbacks"][-1]["value"]["state"] == "disabled"
    samples_path = tmp_path / started.session_id / "encoder-evidence" / started.session_id / "samples.jsonl"
    rows = [json.loads(line)["data"] for line in samples_path.read_text(encoding="utf-8").splitlines()]
    assert {row["node_id"] for row in rows} == {1, 2}
    assert all(row["source"] == "auto_return" and row["request_sequence"] is None for row in rows)
    assert all(bytes.fromhex(row["raw_frame_data_hex"])[0] == 0x35 for row in rows)


def test_frames_received_during_axis_configuration_are_outside_evidence_window(tmp_path) -> None:
    class _TransitionFeedback(_Feedback):
        def configure_auto_return(self, node_id: int, *, period_ms: int, timeout: float = 0.5) -> None:
            if period_ms > 0:
                self.source = "unknown"
                self.publish(node_id)
                self.source = "auto_return"
            super().configure_auto_return(node_id, period_ms=period_ms, timeout=timeout)

    owner = _Owner(_TransitionFeedback())
    service = _service(tmp_path, [owner])

    started = service.start(period_ms=1)
    owner.encoder_feedback.publish(1)
    owner.encoder_feedback.publish(2)
    completed = service.finalize()

    assert completed.state == "completed"
    assert completed.finalization is not None and completed.finalization["complete"] is True
    samples_path = tmp_path / started.session_id / "encoder-evidence" / started.session_id / "samples.jsonl"
    rows = [json.loads(line)["data"] for line in samples_path.read_text(encoding="utf-8").splitlines()]
    assert len(rows) == 2
    assert {row["source"] for row in rows} == {"auto_return"}


@pytest.mark.parametrize("period_ms", [1, 5, 10, 20])
def test_auto_return_capture_accepts_fast_positive_periods(tmp_path, period_ms: int) -> None:
    owner = _Owner()
    service = _service(tmp_path, [owner])

    started = service.start(period_ms=period_ms)

    assert started.state == "capturing"
    assert started.period_ms == period_ms
    assert owner.encoder_feedback.config_calls[:2] == [(1, period_ms), (2, period_ms)]
    owner.encoder_feedback.publish(1)
    owner.encoder_feedback.publish(2)
    completed = service.finalize()
    assert completed.state == "completed"
    assert owner.encoder_feedback.config_calls[-2:] == [(1, 0), (2, 0)]


@pytest.mark.parametrize("period_ms", [0, -1, 1001])
def test_auto_return_capture_rejects_periods_outside_one_to_1000_ms(tmp_path, period_ms: int) -> None:
    owner = _Owner()
    preflight_calls = []
    service = AutoReturnEncoderCaptureService(
        archive_root=tmp_path,
        preflight=lambda: preflight_calls.append(True) or {"ready": True},
        current_owner=lambda: owner,
    )

    with pytest.raises(ValueError, match="period_ms must be an integer from 1 to 1000"):
        service.start(period_ms=period_ms)

    assert preflight_calls == []
    assert owner.encoder_feedback.config_calls == []
    assert list(tmp_path.iterdir()) == []


def test_auto_return_source_confusion_seals_partial_and_disables_streams(tmp_path) -> None:
    owner = _Owner(_Feedback(source="poll"))
    service = _service(tmp_path, [owner])
    service.start()
    owner.encoder_feedback.publish(1)
    owner.encoder_feedback.publish(2)
    failed = service.finalize()

    assert failed.state == "partial"
    assert failed.finalization is not None and failed.finalization["complete"] is False
    assert any("source confusion" in reason.lower() for reason in failed.finalization["reasons"])
    assert owner.encoder_feedback.config_calls[-2:] == [(1, 0), (2, 0)]


def test_auto_return_requires_each_axis_sample_and_partializes_start_failure(tmp_path) -> None:
    owner = _Owner(_Feedback(missing_axis=2))
    service = _service(tmp_path, [owner])
    service.start()
    owner.encoder_feedback.publish(1)
    failed = service.finalize()
    assert failed.state == "partial"
    assert failed.finalization is not None and failed.finalization["complete"] is False
    assert any("axis 2" in reason and "no archived" in reason for reason in failed.finalization["reasons"])


def test_preflight_refusal_does_not_configure_auto_return_or_create_archive(tmp_path) -> None:
    owner = _Owner()
    service = _service(tmp_path, [owner], ready=False)
    with pytest.raises(RuntimeError, match="preflight"):
        service.start()
    assert owner.encoder_feedback.config_calls == []
    failed = service.status()
    assert failed.session_id is not None
    assert not (tmp_path / failed.session_id).exists()
    failures = list((tmp_path / "auto-return-preflight-failures").glob("*.json"))
    assert len(failures) == 1
    failure_record = json.loads(failures[0].read_text(encoding="utf-8"))
    assert failure_record["record"]["reason"] == "stationary capture preflight failed"


def test_preflight_failure_without_evidence_can_be_retried(tmp_path) -> None:
    owner = _Owner()
    ready = [False]
    service = AutoReturnEncoderCaptureService(
        archive_root=tmp_path,
        preflight=lambda: {
            "ready": ready[0],
            "axes_to_node": {1: 1, 2: 2},
            "axes": {"1": {"can_enabled": False, "speed_rpm": 0}, "2": {"can_enabled": False, "speed_rpm": 0}},
            "auto_return": {"1": "disabled", "2": "disabled"},
            "motor_commands_sent": False,
        },
        current_owner=lambda: owner,
    )

    with pytest.raises(RuntimeError, match="preflight"):
        service.start(period_ms=50)
    failed = service.status()
    assert failed.state == "failed"
    assert failed.evidence is None
    assert failed.finalization is None
    assert failed.configuration_acknowledged == {}
    assert failed.disable_acknowledged == {}
    assert failed.preflight_failure is not None
    assert failed.preflight_failure["reason"] == "stationary capture preflight failed"
    assert list((tmp_path / "auto-return-preflight-failures").glob("*.json"))

    ready[0] = True
    started = service.start(period_ms=50)
    assert started.state == "capturing"
    assert started.configuration_acknowledged == {1: True, 2: True}
    completed = service.finalize()
    assert completed.finalization is not None
    assert completed.finalization["sealed"] is True


def test_preflight_failure_preserves_each_axis_condition_and_http_409_evidence(tmp_path) -> None:
    owner = _Owner()
    preflight = {
        "ready": False,
        "reason": "axis_1_must_be_disabled_and_stopped",
        "axes": {
            "1": {"node_id": 1, "can_enabled": False, "speed_rpm": 52},
            "2": {"node_id": 2, "can_enabled": True, "speed_rpm": 0},
        },
        "motor_commands_sent": False,
    }
    service = AutoReturnEncoderCaptureService(
        archive_root=tmp_path,
        preflight=lambda: preflight,
        current_owner=lambda: owner,
    )

    class State:
        auto_return_encoder_capture = service

        @staticmethod
        def start_auto_return_encoder_capture(period_ms: int) -> dict[str, object]:
            return service.start(period_ms=period_ms).as_dict()

        @staticmethod
        def finish_auto_return_encoder_capture(*, cancel: bool) -> dict[str, object]:
            raise AssertionError("preflight start failure must not finish a capture")

    status, response = post_response(State(), {"action": "start", "period_ms": 50})

    assert status.value == 409
    assert response["message"] == "axis_1_must_be_disabled_and_stopped"
    assert response["error_code"] == "preflight_rejected"
    failure = response["preflight_failure"]
    assert failure["schema"] == "auto-return-capture-preflight-failure.v2"
    assert failure["reason"] == "axis_1_must_be_disabled_and_stopped"
    assert failure["raw_axes"] == preflight["axes"]
    assert failure["axes"] == [
        {
            "axis": 1,
            "node_id": 1,
            "can_enabled": False,
            "speed_rpm": 52,
            "auto_return_state": None,
            "auto_return_uncertain": None,
            "auto_return_period_ms": None,
            "readbacks": [],
            "failed_conditions": ["must_be_stopped", "auto_return_state_unknown"],
        },
        {
            "axis": 2,
            "node_id": 2,
            "can_enabled": True,
            "speed_rpm": 0,
            "auto_return_state": None,
            "auto_return_uncertain": None,
            "auto_return_period_ms": None,
            "readbacks": [],
            "failed_conditions": ["must_be_disabled", "auto_return_state_unknown"],
        },
    ]
    assert failure["observation_finished_monotonic_ns"] >= failure["observation_started_monotonic_ns"]
    assert failure["evidence_path"]
    assert owner.encoder_feedback.config_calls == []
    assert list((tmp_path / "auto-return-preflight-failures").glob("*.json"))


def test_preflight_failure_record_is_create_exclusive_and_retry_stays_allowed(tmp_path) -> None:
    owner = _Owner()
    ready = [False]
    service = AutoReturnEncoderCaptureService(
        archive_root=tmp_path,
        preflight=lambda: {
            "ready": ready[0],
            "reason": "axis_1_must_be_disabled_and_stopped",
            "axes": {"1": {"node_id": 1, "can_enabled": False, "speed_rpm": 13}},
            "axes_to_node": {1: 1, 2: 2},
        },
        current_owner=lambda: owner,
    )
    with pytest.raises(RuntimeError, match="axis_1_must_be_disabled_and_stopped"):
        service.start()
    first = service.status().preflight_failure
    assert first is not None
    first_path = first["evidence_path"]
    first_bytes = Path(first_path).read_bytes()

    with pytest.raises(RuntimeError, match="axis_1_must_be_disabled_and_stopped"):
        service.start()
    failure_files = sorted((tmp_path / "auto-return-preflight-failures").glob("*.json"))
    assert len(failure_files) == 2
    assert Path(first_path).read_bytes() == first_bytes

    ready[0] = True
    started = service.start()
    assert started.state == "capturing"
    service.cancel()


def test_preflight_failure_v2_keeps_legacy_reader_fields(tmp_path) -> None:
    service = _service(tmp_path, [_Owner()], ready=False)
    with pytest.raises(RuntimeError):
        service.start()
    evidence = service.status().preflight_failure
    assert evidence is not None
    record = json.loads(Path(evidence["evidence_path"]).read_text(encoding="utf-8"))["record"]

    # Existing consumers read these v1-era keys directly; v2 adds fields without
    # changing their names or the immutable envelope around them.
    assert record["reason"] == "stationary capture preflight failed"
    assert isinstance(record["raw_axes"], dict)
    assert record["schema"] == "auto-return-capture-preflight-failure.v2"
    assert record["reason_code"] == "preflight_rejected"


def test_preflight_failure_archive_write_error_is_reported_without_capture(tmp_path, monkeypatch) -> None:
    import gimbalctl.encoder.stationary_preflight_evidence as evidence_module

    service = _service(tmp_path, [_Owner()], ready=False)

    def fail_write(*_args, **_kwargs):
        raise OSError("archive unavailable")

    monkeypatch.setattr(evidence_module, "_write_immutable_record", fail_write)
    with pytest.raises(RuntimeError, match="stationary capture preflight failed"):
        service.start()

    failed = service.status()
    assert failed.state == "failed"
    assert failed.evidence is None
    assert failed.finalization is None
    assert failed.preflight_failure is not None
    assert failed.preflight_failure["evidence_path"] is None
    assert failed.preflight_failure["evidence_error"] == "OSError: archive unavailable"
    assert not list(tmp_path.glob("**/manifest.json"))


@pytest.mark.parametrize(
    ("gate", "expected_code"),
    [
        ("owner_stopped", "existing_can_owner_not_running"),
        ("axes_mismatch", "preflight_axes_do_not_match_encoder_feedback"),
        ("auto_return_active", "auto_return_not_confirmed_disabled"),
    ],
)
def test_post_callback_preflight_gates_also_write_typed_failure_evidence(
    tmp_path, gate: str, expected_code: str
) -> None:
    owner = _Owner()
    if gate == "owner_stopped":
        owner.running = False
    preflight = {
        "ready": True,
        "axes_to_node": {1: 1, 2: 99} if gate == "axes_mismatch" else {1: 1, 2: 2},
        "axes": {
            "1": {"node_id": 1, "can_enabled": False, "speed_rpm": 0},
            "2": {"node_id": 2, "can_enabled": False, "speed_rpm": 0},
        },
        "motor_commands_sent": False,
    }
    if gate == "auto_return_active":
        owner.encoder_feedback._state[1] = "enabled"
        owner.encoder_feedback._period[1] = 50
    service = AutoReturnEncoderCaptureService(
        archive_root=tmp_path,
        preflight=lambda: preflight,
        current_owner=lambda: owner,
    )

    with pytest.raises(RuntimeError):
        service.start()

    failed = service.status()
    assert failed.state == "failed"
    assert failed.evidence is None
    assert failed.finalization is None
    evidence = failed.preflight_failure
    assert evidence is not None
    assert evidence["reason_code"] == expected_code
    assert len(list((tmp_path / "auto-return-preflight-failures").glob("*.json"))) == 1
    if gate == "auto_return_active":
        axis_one = next(axis for axis in evidence["axes"] if axis["axis"] == 1)
        recheck = next(row for row in axis_one["readbacks"] if row["field"] == "auto_return_status_recheck")
        assert recheck["value"]["state"] == "enabled"
        assert recheck["source"] == "owner.encoder_feedback.metrics.recheck"


@pytest.mark.parametrize(
    ("case", "expected_code", "expected_condition"),
    [
        ("missing_axis", "auto_return_status_axis_unavailable", "auto_return_status_unavailable"),
        ("unknown_fields", "auto_return_status_unknown", "auto_return_state_unknown"),
    ],
)
def test_missing_or_unknown_auto_return_metrics_are_explicitly_archived(
    tmp_path, case: str, expected_code: str, expected_condition: str
) -> None:
    owner = _Owner()
    valid = SimpleNamespace(
        auto_return_state="disabled",
        auto_return_uncertain=False,
        auto_return_period_ms=None,
    )
    if case == "missing_axis":
        axes = {1: valid}
    else:
        axes = {
            1: SimpleNamespace(
                auto_return_state=None,
                auto_return_uncertain=None,
                auto_return_period_ms=None,
            ),
            2: valid,
        }
    owner.encoder_feedback.metrics = lambda: SimpleNamespace(axes=axes)
    service = _service(tmp_path, [owner])

    with pytest.raises(RuntimeError):
        service.start()

    evidence = service.status().preflight_failure
    assert evidence is not None
    assert evidence["reason_code"] == expected_code
    blocked_axis_id = 2 if case == "missing_axis" else 1
    blocked_axis = next(axis for axis in evidence["axes"] if axis["axis"] == blocked_axis_id)
    assert expected_condition in blocked_axis["failed_conditions"]
    readback = next(row for row in blocked_axis["readbacks"] if row["field"] == "auto_return_status_recheck")
    assert readback["source"] == "owner.encoder_feedback.metrics.recheck"
    assert readback["error"] is not None


def test_owner_replacement_forces_partial_and_does_not_configure_replacement(tmp_path) -> None:
    original, replacement = _Owner(), _Owner()
    owner_ref = [original]
    service = _service(tmp_path, owner_ref)
    service.start()
    owner_ref[0] = replacement
    finished = service.finalize()
    assert finished.state == "failed"
    assert finished.finalization is not None and finished.finalization["complete"] is False
    assert replacement.encoder_feedback.config_calls == []
    assert original.encoder_feedback.config_calls[-2:] == [(1, 50), (2, 50)]


def test_disable_ack_failure_is_recorded_in_partial_manifest(tmp_path) -> None:
    owner = _Owner()
    owner.encoder_feedback.fail_disable.add(2)
    service = _service(tmp_path, [owner])
    started = service.start()
    failed = service.finalize()

    assert failed.state == "failed"
    assert failed.finalization is not None and failed.finalization["complete"] is False
    manifest_path = tmp_path / started.session_id / "encoder-evidence" / started.session_id / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert manifest["state"] == "partial"
    assert manifest["session_metadata"]["cleanup_confirmed"] is False
    assert "disable unconfirmed" in manifest["reason"]
    assert failed.disable_acknowledged == {1: True, 2: False}
    with pytest.raises(RuntimeError, match="already active"):
        service.start()


def test_archive_event_failure_forces_partial_even_when_auto_return_cleanup_acks(monkeypatch, tmp_path) -> None:
    original = Phase1StudyEvidenceSession.append_event

    def fail_disable_event(self, name, *, monotonic_ns, data):
        if name == "stationary_auto_return_axis_disabled":
            raise OSError("archive event writer unavailable")
        return original(self, name, monotonic_ns=monotonic_ns, data=data)

    monkeypatch.setattr(Phase1StudyEvidenceSession, "append_event", fail_disable_event)
    owner = _Owner()
    service = _service(tmp_path, [owner])
    started = service.start()
    failed = service.finalize()

    assert failed.state == "failed"
    assert failed.finalization is not None and failed.finalization["complete"] is False
    manifest_path = tmp_path / started.session_id / "encoder-evidence" / started.session_id / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert manifest["session_metadata"]["cleanup_confirmed"] is True
    assert "archive event writer unavailable" in manifest["reason"]


def test_failed_partial_configuration_still_attempts_disable_for_every_axis(tmp_path) -> None:
    class _ConfigFailureFeedback(_Feedback):
        def configure_auto_return(self, node_id: int, *, period_ms: int, timeout: float = 0.5) -> None:
            if node_id == 2 and period_ms > 0:
                # Model a lost ACK after the device applied the requested setting.
                super().configure_auto_return(node_id, period_ms=period_ms, timeout=timeout)
                raise TimeoutError("enable ACK missing")
            super().configure_auto_return(node_id, period_ms=period_ms, timeout=timeout)

    owner = _Owner(_ConfigFailureFeedback())
    service = _service(tmp_path, [owner])
    with pytest.raises(RuntimeError, match="enable ACK missing"):
        service.start()
    assert owner.encoder_feedback.config_calls[-2:] == [(1, 0), (2, 0)]
    failed = service.status()
    assert failed.evidence is None
    assert failed.finalization is None
    assert failed.configuration_acknowledged == {1: True, 2: False}
    assert failed.disable_acknowledged == {1: True, 2: True}
    assert not (tmp_path / failed.session_id).exists()
    assert owner.encoder_feedback.config_calls == [(1, 50), (2, 50), (1, 0), (2, 0)]
    with pytest.raises(RuntimeError, match="already active"):
        service.start()


def test_evidence_start_failure_disables_every_configured_axis(monkeypatch, tmp_path) -> None:
    original_start = Phase1StudyEvidenceSession.start

    def fail_after_capture_starts(self):
        original_start(self)
        raise OSError("evidence worker startup failed")

    monkeypatch.setattr(Phase1StudyEvidenceSession, "start", fail_after_capture_starts)
    owner = _Owner()
    service = _service(tmp_path, [owner])

    with pytest.raises(RuntimeError, match="evidence worker startup failed"):
        service.start(period_ms=5)

    failed = service.status()
    assert failed.state == "failed"
    assert failed.configuration_acknowledged == {1: True, 2: True}
    assert failed.disable_acknowledged == {1: True, 2: True}
    assert failed.finalization is not None and failed.finalization["complete"] is False
    assert owner.encoder_feedback.config_calls == [(1, 5), (2, 5), (1, 0), (2, 0)]
    assert (tmp_path / failed.session_id / "encoder-evidence" / failed.session_id / "manifest.json").exists()
