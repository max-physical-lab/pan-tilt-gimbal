from __future__ import annotations

from collections import deque
from datetime import datetime, timezone
import json
import threading
import time
from typing import Mapping

import pytest

from gimbalctl.encoder_feedback import EncoderAxisSampleWindow, EncoderSample
from gimbalctl.gimbal_can import CanFrame
from gimbalctl.phase1_study_archive import ClockAnchor, Phase1StudyArchive
from gimbalctl.phase1_study_archive_sealing import (
    COMPLETED_STUDY_OUTCOMES,
    STATIONARY_ENCODER_CAPTURE_COMPLETED,
)
from gimbalctl.phase1_study_evidence_session import (
    Phase1StudyEvidenceError,
    Phase1StudyEvidenceSession,
)


def _sample(axis: int, sequence: int) -> EncoderSample:
    return EncoderSample(
        axis=axis,
        node_id=axis,
        sequence=sequence,
        raw_counts=axis * 10_000 + sequence,
        received_at_utc=time.time(),
        received_at_monotonic=time.monotonic(),
        source="poll",
        request_sequence=sequence,
        period_seconds=0.01,
        raw_frame=CanFrame(axis, bytes((0x35, 0, 0, 0, 0, 0, 0, 0))),
    )


class _Feedback:
    def __init__(self) -> None:
        self.axis_to_node = {1: 1, 2: 2}
        self._samples = {axis: deque(maxlen=4096) for axis in self.axis_to_node}
        self._latest = {axis: 0 for axis in self.axis_to_node}
        self._lock = threading.Lock()
        self.calls = 0
        self.block_after_calls: int | None = None
        self.blocked = threading.Event()
        self.unblock = threading.Event()

    def publish(self, axis: int, count: int = 1) -> None:
        with self._lock:
            for _ in range(count):
                self._latest[axis] += 1
                self._samples[axis].append(_sample(axis, self._latest[axis]))

    def samples_since_sequences(
        self,
        after_sequence_by_axis: Mapping[int, int],
    ) -> tuple[EncoderAxisSampleWindow, ...]:
        self.calls += 1
        if self.block_after_calls is not None and self.calls >= self.block_after_calls:
            self.blocked.set()
            self.unblock.wait(timeout=2.0)
        with self._lock:
            return tuple(
                EncoderAxisSampleWindow(
                    axis=axis,
                    node_id=node_id,
                    after_sequence=after_sequence_by_axis[axis],
                    oldest_sequence=(
                        self._samples[axis][0].sequence if self._samples[axis] else None
                    ),
                    latest_sequence=self._latest[axis],
                    ring_overwrites=0,
                    missing_sequences=0,
                    samples=tuple(
                        sample
                        for sample in self._samples[axis]
                        if sample.sequence > after_sequence_by_axis[axis]
                    ),
                )
                for axis, node_id in self.axis_to_node.items()
            )


def _session(
    tmp_path,
    feedback_source,
    *,
    session_id="phase1-evidence-test",
    queue_capacity=512,
    capture_close_timeout_seconds=1.0,
    archive_finalize_timeout_seconds=10.0,
    clock_anchor: ClockAnchor | None = None,
) -> Phase1StudyEvidenceSession:
    return Phase1StudyEvidenceSession(
        session_directory=tmp_path,
        session_id=session_id,
        current_feedback=feedback_source,
        queue_capacity=queue_capacity,
        capture_close_timeout_seconds=capture_close_timeout_seconds,
        archive_finalize_timeout_seconds=archive_finalize_timeout_seconds,
        clock_anchor=clock_anchor,
    )


def _read_jsonl(path) -> list[dict[str, object]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


FROZEN_COMPLETED_OUTCOMES = (
    "fastest_reproducible_t_ref",
    "fastest_within_tested_floor",
    "candidate_limit_reached",
    "no_qualified_update_rate",
    "insufficient_feedback",
    "insufficient_command_samples",
    "phase1_single_candidate_completed",
    "rate_qualification_completed",
)


def test_sealer_outcome_set_matches_frozen_completed_outcomes() -> None:
    assert COMPLETED_STUDY_OUTCOMES == frozenset(FROZEN_COMPLETED_OUTCOMES)


@pytest.mark.parametrize("outcome", FROZEN_COMPLETED_OUTCOMES)
def test_frozen_completed_outcome_seals_complete_when_evidence_is_complete(tmp_path, outcome) -> None:
    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback)
    session.start()
    result = session.finish(session_outcome=outcome, cleanup_confirmed=True)

    assert result.sealed is True
    assert result.complete is True
    assert result.manifest["state"] == "complete"
    assert result.manifest["data_loss_detected"] is False
    archive_dir = session.archive_directory
    assert archive_dir is not None
    close_events = [
        record
        for record in _read_jsonl(archive_dir / "events.jsonl")
        if record["name"] == "encoder_capture_closed"
    ]
    assert len(close_events) == 1
    assert close_events[0]["data"]["session_outcome"] == outcome


@pytest.mark.parametrize(
    "outcome",
    ("cancelled", "failed", "partial", "manual_recovery_required", "unknown_outcome"),
)
def test_noncompleted_or_unknown_outcome_seals_partial(tmp_path, outcome) -> None:
    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback)
    session.start()
    result = session.finish(session_outcome=outcome, cleanup_confirmed=True)

    assert result.sealed is True
    assert result.complete is False
    assert result.manifest["state"] == "partial"
    assert outcome in str(result.manifest["reason"])


def test_cancelled_candidate_outcome_is_persisted_with_reproducibility_metadata(tmp_path) -> None:
    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback)
    session.start()

    result = session.finish(
        session_outcome="cancelled",
        cleanup_confirmed=True,
        session_metadata={
            "session_outcome": "cancelled",
            "candidate_terminal_outcome": "cancelled",
            "cancel_requested": True,
            "candidate_request": {"target_degrees": -12.5, "t_ref_seconds": 2.4},
            "fresh_position_references": {"1": {"status": "ok", "coordinate_counts": 1234}},
        },
    )

    assert result.sealed is True
    assert result.complete is False
    assert result.manifest["session_metadata"]["session_outcome"] == "cancelled"
    assert result.manifest["session_metadata"]["candidate_request"]["target_degrees"] == -12.5
    close_event = next(
        record
        for record in _read_jsonl(session.archive_directory / "events.jsonl")
        if record["name"] == "encoder_capture_closed"
    )
    assert close_event["data"]["session_outcome"] == "cancelled"


def test_stationary_capture_outcome_is_not_a_motion_study_verdict(tmp_path) -> None:
    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback)
    session.start()

    result = session.finish(
        session_outcome=STATIONARY_ENCODER_CAPTURE_COMPLETED,
        cleanup_confirmed=True,
    )

    assert result.sealed is True
    assert result.complete is False
    assert result.manifest["state"] == "partial"


def test_stationary_capture_opt_in_requires_its_distinct_outcome(tmp_path) -> None:
    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback)
    session.start()

    try:
        with pytest.raises(ValueError, match="explicit outcome"):
            session.finish(
                session_outcome="candidate_limit_reached",
                cleanup_confirmed=True,
                stationary_encoder_capture=True,
            )
    finally:
        # The rejected opt-in must not leave the archive's non-daemon writer
        # blocked on queue.get(). Seal it through the valid stationary-capture
        # outcome so the test still exercises the intended rejection first.
        result = session.finish(
            session_outcome=STATIONARY_ENCODER_CAPTURE_COMPLETED,
            cleanup_confirmed=True,
        )

    assert result.sealed is True
    assert result.manifest is not None
    assert result.manifest["state"] == "partial"
    assert session.workers_running is False


def test_candidate_limit_outcome_with_capture_start_failure_seals_partial(tmp_path) -> None:
    session = _session(tmp_path, lambda: None)

    with pytest.raises(Phase1StudyEvidenceError, match="does not expose live Encoder feedback"):
        session.start()
    result = session.finish(session_outcome="candidate_limit_reached", cleanup_confirmed=True)

    assert result.sealed is True
    assert result.complete is False
    assert result.manifest["state"] == "partial"
    assert any("did not start" in reason for reason in result.reasons)
    archive_dir = session.archive_directory
    assert archive_dir is not None
    close_events = [record for record in _read_jsonl(archive_dir / "events.jsonl") if record["name"] == "encoder_capture_closed"]
    assert len(close_events) == 1
    assert close_events[0]["data"]["session_outcome"] == "candidate_limit_reached"


@pytest.mark.parametrize("inject_anchor", (False, True))
def test_session_uses_one_anchor_for_archive_events_and_encoder_samples(
    tmp_path,
    monkeypatch,
    inject_anchor,
) -> None:
    anchor = ClockAnchor(
        datetime.now(timezone.utc),
        time.monotonic_ns() - 5_000_000_000,
    )
    capture_calls = []
    if not inject_anchor:
        def capture_anchor(cls) -> ClockAnchor:
            capture_calls.append(cls)
            return anchor

        monkeypatch.setattr(ClockAnchor, "capture", classmethod(capture_anchor))

    feedback = _Feedback()
    session = _session(
        tmp_path,
        lambda: feedback,
        clock_anchor=anchor if inject_anchor else None,
    )
    assert session.clock_anchor is (anchor if inject_anchor else None)
    session.start()
    assert session.clock_anchor is anchor
    feedback.publish(1)
    feedback.publish(2)
    result = session.finish(
        session_outcome="fastest_reproducible_t_ref",
        cleanup_confirmed=True,
    )

    assert result.complete is True
    assert len(capture_calls) == (0 if inject_anchor else 1)
    assert result.manifest["clock_anchor"] == {
        "utc": anchor.utc.isoformat(timespec="microseconds").replace("+00:00", "Z"),
        "monotonic_ns": anchor.monotonic_ns,
    }
    archive_dir = session.archive_directory
    assert archive_dir is not None
    for filename in ("events.jsonl", "samples.jsonl"):
        records = _read_jsonl(archive_dir / filename)
        assert records
        for record in records:
            assert record["timestamp_utc"] == anchor.utc_at(record["monotonic_ns"])


def test_evidence_starts_at_current_cursors_and_refuses_finalize_before_cleanup(tmp_path) -> None:
    feedback = _Feedback()
    feedback.publish(1)
    feedback.publish(2)
    session = _session(tmp_path, lambda: feedback)

    started = session.start()
    assert started.started is True
    capture = session.capture_snapshot
    assert capture is not None and capture.result is not None
    assert capture.result.start_sequences == {1: 1, 2: 1}
    feedback.publish(1, 2)
    feedback.publish(2, 1)

    with pytest.raises(Phase1StudyEvidenceError, match="before motion cleanup"):
        session.finish(session_outcome="candidate_limit_reached", cleanup_confirmed=False)
    assert session.workers_running is True
    archive_dir = session.archive_directory
    assert archive_dir is not None
    assert not (archive_dir / "manifest.json").exists()

    result = session.finish(session_outcome="candidate_limit_reached", cleanup_confirmed=True)
    assert result.sealed is True
    assert result.complete is True
    assert result.manifest["state"] == "complete"
    assert result.manifest["data_loss_detected"] is False
    assert result.manifest["records"]["written_by_kind"]["sample"] == 3
    assert result.manifest["records"]["written"] == result.manifest["records"]["accepted"]
    samples = _read_jsonl(archive_dir / "samples.jsonl")
    assert {
        (item["data"]["axis"], item["data"]["software_receive_sequence"])
        for item in samples
    } == {(1, 2), (1, 3), (2, 2)}


def test_candidate_limit_outcome_stays_partial_when_capture_is_incomplete(tmp_path) -> None:
    original = _Feedback()
    recreated = _Feedback()
    current = {"feedback": original}
    session = _session(tmp_path, lambda: current["feedback"])
    session.start()
    current["feedback"] = recreated

    with pytest.raises(Phase1StudyEvidenceError, match="instance changed"):
        session.assert_healthy()
    result = session.finish(session_outcome="candidate_limit_reached", cleanup_confirmed=True)

    assert result.sealed is True
    assert result.complete is False
    assert result.manifest["state"] == "partial"
    assert any("instance changed" in reason for reason in result.reasons)


def test_feedback_axis_mapping_change_marks_archive_partial(tmp_path) -> None:
    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback)
    session.start()
    feedback.axis_to_node[1] = 3

    with pytest.raises(Phase1StudyEvidenceError, match="mapping changed"):
        session.assert_healthy()
    result = session.finish(session_outcome="fastest_reproducible_t_ref", cleanup_confirmed=True)

    assert result.sealed is True
    assert result.complete is False
    assert result.manifest["state"] == "partial"
    assert any("mapping changed" in reason for reason in result.reasons)


def test_capture_close_timeout_leaves_archive_open_for_retry(tmp_path) -> None:
    feedback = _Feedback()
    feedback.block_after_calls = 3
    session = _session(
        tmp_path,
        lambda: feedback,
        capture_close_timeout_seconds=0.01,
    )
    session.start()
    assert feedback.blocked.wait(timeout=1.0)

    with pytest.raises(TimeoutError, match="did not stop"):
        session.finish(session_outcome="cancelled", cleanup_confirmed=True)
    archive_dir = session.archive_directory
    assert archive_dir is not None
    assert session.workers_running is True
    assert not (archive_dir / "manifest.json").exists()

    feedback.unblock.set()
    result = session.finish(session_outcome="cancelled", cleanup_confirmed=True)
    assert result.sealed is True
    assert result.complete is False
    assert result.manifest["state"] == "partial"
    assert not session.workers_running


def test_persisted_manifest_and_counts_are_checked_after_finalize(tmp_path, monkeypatch) -> None:
    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback)
    session.start()
    archive_dir = session.archive_directory
    assert archive_dir is not None
    original_finalize = Phase1StudyArchive.finalize

    def corrupt_persisted_manifest(
        archive: Phase1StudyArchive,
        *,
        state="complete",
        reason=None,
        timeout_seconds=10.0,
    ):
        returned = original_finalize(
            archive,
            state=state,
            reason=reason,
            timeout_seconds=timeout_seconds,
        )
        persisted_path = archive.directory / "manifest.json"
        persisted = json.loads(persisted_path.read_text(encoding="utf-8"))
        persisted["records"]["written"] += 1
        persisted["records"]["written_by_kind"]["event"] += 1
        persisted_path.write_text(json.dumps(persisted), encoding="utf-8")
        return returned

    monkeypatch.setattr(Phase1StudyArchive, "finalize", corrupt_persisted_manifest)
    result = session.finish(session_outcome="candidate_limit_reached", cleanup_confirmed=True)

    assert result.sealed is True
    assert result.complete is False
    assert result.manifest["records"]["written"] == 3
    assert any("differs from the persisted manifest" in reason for reason in result.reasons)
    assert any("accepted and written record counts differ" in reason for reason in result.reasons)
    assert any("events.jsonl line count" in reason for reason in result.reasons)


def test_directory_fsync_failure_is_terminal_unsealed_and_never_complete(tmp_path, monkeypatch) -> None:
    from gimbalctl import phase1_study_archive as archive_module

    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback)
    session.start()
    archive = session._archive
    assert archive is not None
    directory_fd = archive._directory_fd
    original_fsync = archive_module.os.fsync

    def fail_directory_fsync(fd: int) -> None:
        if fd == directory_fd:
            raise OSError("simulated archive directory fsync failure")
        original_fsync(fd)

    monkeypatch.setattr(archive_module.os, "fsync", fail_directory_fsync)
    result = session.finish(session_outcome="fastest_reproducible_t_ref", cleanup_confirmed=True)

    assert (archive.directory / "manifest.json").is_file()
    assert archive.finalization_failed is True
    assert result.sealed is False
    assert result.complete is False
    assert any("directory fsync failure" in reason for reason in result.reasons)
    assert session.workers_running is False

    retry = session.finish(session_outcome="fastest_reproducible_t_ref", cleanup_confirmed=True)
    assert retry.sealed is False
    assert retry.complete is False
    assert session.workers_running is False


def test_directory_close_failure_is_terminal_unsealed_and_never_complete(tmp_path, monkeypatch) -> None:
    from gimbalctl import phase1_study_archive as archive_module

    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback)
    session.start()
    archive = session._archive
    assert archive is not None
    directory_fd = archive._directory_fd
    original_close = archive_module.os.close

    def fail_directory_close(fd: int) -> None:
        if fd == directory_fd:
            raise OSError("simulated archive directory close failure")
        original_close(fd)

    monkeypatch.setattr(archive_module.os, "close", fail_directory_close)
    try:
        result = session.finish(session_outcome="fastest_reproducible_t_ref", cleanup_confirmed=True)

        assert (archive.directory / "manifest.json").is_file()
        assert archive.finalization_failed is True
        assert result.sealed is False
        assert result.complete is False
        assert any("directory close failure" in reason for reason in result.reasons)
        assert session.workers_running is False

        retry = session.finish(session_outcome="fastest_reproducible_t_ref", cleanup_confirmed=True)
        assert retry.sealed is False
        assert retry.complete is False
        assert session.workers_running is False
    finally:
        original_close(directory_fd)


def test_capture_queue_overflow_produces_partial_archive_and_failure_reason(
    tmp_path,
    monkeypatch,
) -> None:
    from gimbalctl import phase1_study_archive as archive_module

    writer_started = threading.Event()
    release_writer = threading.Event()
    original_write = archive_module._write_data_line

    def blocked_write(fd: int, data: bytes) -> None:
        writer_started.set()
        if not release_writer.wait(timeout=2.0):
            raise TimeoutError("test writer did not resume")
        original_write(fd, data)

    monkeypatch.setattr(archive_module, "_write_data_line", blocked_write)
    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback, queue_capacity=1)
    try:
        session.start()
        assert writer_started.wait(timeout=1.0)
        feedback.publish(1, 50)
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            if session.snapshot().reasons:
                break
            time.sleep(0.002)
        assert session.snapshot().reasons
    finally:
        release_writer.set()

    result = session.finish(session_outcome="candidate_limit_reached", cleanup_confirmed=True)
    assert result.sealed is True
    assert result.complete is False
    assert result.manifest["state"] == "partial"
    assert result.manifest["data_loss_detected"] is True


def test_archive_writer_timeout_remains_retryable_without_manifest(tmp_path, monkeypatch) -> None:
    from gimbalctl import phase1_study_archive as archive_module

    writer_started = threading.Event()
    release_writer = threading.Event()
    original_write = archive_module._write_data_line

    def blocked_write(fd: int, data: bytes) -> None:
        writer_started.set()
        if not release_writer.wait(timeout=2.0):
            raise TimeoutError("test archive writer did not resume")
        original_write(fd, data)

    monkeypatch.setattr(archive_module, "_write_data_line", blocked_write)
    feedback = _Feedback()
    session = _session(
        tmp_path,
        lambda: feedback,
        archive_finalize_timeout_seconds=0.01,
    )
    try:
        session.start()
        assert writer_started.wait(timeout=1.0)
        feedback.publish(1)
        first = session.finish(session_outcome="fastest_reproducible_t_ref", cleanup_confirmed=True)
        assert first.sealed is False
        assert first.complete is False
        assert any("archive finalization timed out" in reason for reason in first.reasons)
        assert session.workers_running is True
        assert any(
            "archive finalization timed out" in reason
            for reason in session.snapshot().reasons
        )
        with pytest.raises(RuntimeError, match="preserve its original session outcome"):
            session.finish(session_outcome="failed", cleanup_confirmed=True)
        archive_dir = session.archive_directory
        assert archive_dir is not None
        assert not (archive_dir / "manifest.json").exists()
    finally:
        release_writer.set()

    second = session.finish(session_outcome="fastest_reproducible_t_ref", cleanup_confirmed=True)
    assert second.sealed is True
    assert second.complete is True
    assert second.manifest["state"] == "complete"
    assert not session.workers_running


def test_manifest_visible_after_directory_durability_error_is_still_unsealed(
    tmp_path,
    monkeypatch,
) -> None:
    from gimbalctl import phase1_study_archive as archive_module

    original_write_exclusive = archive_module._write_exclusive

    def write_then_fail(directory_fd: int, name: str, data: bytes) -> None:
        original_write_exclusive(directory_fd, name, data)
        if name == "manifest.json":
            raise OSError("simulated directory fsync failure after manifest write")

    monkeypatch.setattr(archive_module, "_write_exclusive", write_then_fail)
    feedback = _Feedback()
    session = _session(tmp_path, lambda: feedback)
    session.start()

    result = session.finish(session_outcome="fastest_reproducible_t_ref", cleanup_confirmed=True)

    assert result.sealed is False
    assert result.complete is False
    assert result.manifest is not None
    assert result.manifest["state"] == "complete"
    assert any("simulated directory fsync failure" in reason for reason in result.reasons)
    assert not session.workers_running
    assert session.snapshot().archive_finalized is False

    retry = session.finish(session_outcome="fastest_reproducible_t_ref", cleanup_confirmed=True)
    assert retry.sealed is False
    assert retry.complete is False
    assert any("previously failed" in reason for reason in retry.reasons)


def test_finish_waits_for_capture_start_before_sealing(tmp_path) -> None:
    class ObservedLock:
        def __init__(self) -> None:
            self._lock = threading.Lock()
            self._count_lock = threading.Lock()
            self._attempts = 0
            self.second_attempt = threading.Event()

        def __enter__(self):
            with self._count_lock:
                self._attempts += 1
                if self._attempts == 2:
                    self.second_attempt.set()
            self._lock.acquire()
            return self

        def __exit__(self, _exc_type, _exc, _traceback) -> None:
            self._lock.release()

    feedback = _Feedback()
    feedback.block_after_calls = 1
    session = _session(tmp_path, lambda: feedback)
    lifecycle_lock = ObservedLock()
    session._lifecycle_lock = lifecycle_lock
    start_result = {}
    finish_result = {}
    thread_errors = []
    finish_done = threading.Event()

    def start() -> None:
        try:
            start_result["value"] = session.start()
        except BaseException as error:
            thread_errors.append(error)

    def finish() -> None:
        try:
            finish_result["value"] = session.finish(
                session_outcome="cancelled",
                cleanup_confirmed=True,
            )
        except BaseException as error:
            thread_errors.append(error)
        finally:
            finish_done.set()

    finish_thread = threading.Thread(target=finish)
    start_thread = threading.Thread(target=start)
    start_thread.start()
    try:
        assert feedback.blocked.wait(timeout=1.0)
        finish_thread.start()
        assert lifecycle_lock.second_attempt.wait(timeout=1.0)
        assert not finish_done.wait(timeout=0.02)
    finally:
        feedback.unblock.set()
        start_thread.join(timeout=2.0)
        if finish_thread.ident is not None:
            finish_thread.join(timeout=2.0)
        if session.workers_running and not start_thread.is_alive():
            session.finish(session_outcome="cancelled", cleanup_confirmed=True)

    assert not start_thread.is_alive()
    assert not finish_thread.is_alive()
    assert not thread_errors
    assert start_result["value"].started is True
    result = finish_result["value"]
    assert result.sealed is True
    assert result.capture.started is True
    assert result.capture.closed is True
    assert result.manifest["state"] == "partial"
    assert not session.workers_running
