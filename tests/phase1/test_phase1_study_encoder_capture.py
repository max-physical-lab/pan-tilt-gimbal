from __future__ import annotations

from collections import deque
import json
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Mapping

import pytest

from gimbalctl.encoder.feedback_models import EncoderAxisSampleWindow, EncoderSample
from gimbalctl.can.frames import CanFrame
from gimbalctl.phase1.archive.store import (
    ArchiveQueueFull,
    ArchiveWriteError,
    ClockAnchor,
    Phase1StudyArchive,
)
from gimbalctl.phase1.encoder.capture import Phase1StudyEncoderCapture


def _sample(*, axis: int, sequence: int, received_at: float) -> EncoderSample:
    node_id = axis
    return EncoderSample(
        axis=axis,
        node_id=node_id,
        sequence=sequence,
        raw_counts=axis * 1000 + sequence,
        received_at_utc=1_800_000_000.0 + received_at - 20.0,
        received_at_monotonic=received_at,
        source="auto_return" if axis == 1 else "poll",
        request_sequence=sequence if axis == 2 else None,
        period_seconds=0.002,
        raw_frame=CanFrame(node_id, bytes((0x35, 0, 0, 0, 0, 0, 0, 0))),
        poll_requested_at_monotonic_ns=(
            int((received_at - 0.001) * 1_000_000_000) if axis == 2 else None
        ),
    )


class _FakeFeedback:
    def __init__(self, *, capacity: int = 4096) -> None:
        self.axis_to_node = {1: 1, 2: 2}
        self._samples = {axis: deque(maxlen=capacity) for axis in self.axis_to_node}
        self._latest = {axis: 0 for axis in self.axis_to_node}
        self._overwrites = {axis: 0 for axis in self.axis_to_node}
        self._condition = threading.Condition()

    def publish(self, sample: EncoderSample) -> None:
        with self._condition:
            ring = self._samples[sample.axis]
            if len(ring) == ring.maxlen:
                self._overwrites[sample.axis] += 1
            ring.append(sample)
            self._latest[sample.axis] = sample.sequence
            self._condition.notify_all()

    def samples_since_sequences(
        self,
        after_sequence_by_axis: Mapping[int, int],
    ) -> tuple[EncoderAxisSampleWindow, ...]:
        with self._condition:
            result = []
            for axis, node_id in self.axis_to_node.items():
                cursor = after_sequence_by_axis[axis]
                ring = self._samples[axis]
                samples = tuple(sample for sample in ring if sample.sequence > cursor)
                missing = (
                    max(0, samples[0].sequence - cursor - 1)
                    if samples
                    else max(0, self._latest[axis] - cursor)
                )
                result.append(
                    EncoderAxisSampleWindow(
                        axis=axis,
                        node_id=node_id,
                        after_sequence=cursor,
                        oldest_sequence=ring[0].sequence if ring else None,
                        latest_sequence=self._latest[axis],
                        ring_overwrites=self._overwrites[axis],
                        missing_sequences=missing,
                        samples=samples,
                    )
                )
            return tuple(result)


def _archive(tmp_path: Path, *, queue_capacity: int = 1024) -> Phase1StudyArchive:
    return Phase1StudyArchive.create(
        tmp_path,
        session_id="encoder-capture",
        anchor=ClockAnchor(datetime(2026, 10, 4, tzinfo=timezone.utc), 20_000_000_000),
        queue_capacity=queue_capacity,
    )


def _capture(feedback: _FakeFeedback, archive: Phase1StudyArchive) -> Phase1StudyEncoderCapture:
    return Phase1StudyEncoderCapture(feedback, archive, monotonic=lambda: 20.5)


def _read_records(path: Path) -> list[dict[str, object]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def _wait_for(predicate, *, timeout: float = 2.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.002)
    assert predicate()


def test_capture_drains_over_200_hz_samples_in_global_receive_time_order(tmp_path: Path) -> None:
    feedback = _FakeFeedback()
    for sequence in range(1, 301):
        feedback.publish(_sample(axis=1, sequence=sequence, received_at=20.0 + sequence * 0.001))
        feedback.publish(_sample(axis=2, sequence=sequence, received_at=20.0 + sequence * 0.001 + 0.0005))
    archive = _archive(tmp_path)
    capture = _capture(feedback, archive)

    capture.start(after_sequence_by_axis={1: 0, 2: 0})
    result = capture.close()
    manifest = archive.finalize()

    assert result.closed is True
    assert result.complete is True
    assert result.samples_accepted_by_archive == 600
    assert result.latest_sequences == {1: 300, 2: 300}
    assert manifest["state"] == "complete"
    samples = _read_records(archive.directory / "samples.jsonl")
    assert len(samples) == 600
    monotonic_ns = [record["monotonic_ns"] for record in samples]
    assert monotonic_ns == sorted(monotonic_ns)
    first = samples[0]["data"]
    assert isinstance(first, dict)
    assert first["software_sequence_semantics"] == "process_receive_sequence_not_device_frame_sequence"
    assert first["source"] in {"poll", "auto_return"}
    assert "request_sequence" in first and "period_seconds" in first
    assert first["poll_requested_at_monotonic_ns"] is None
    assert "received_at_utc_unix_seconds" in first and "received_at_monotonic_seconds" in first
    assert len(str(first["raw_frame_data_hex"])) == 16
    poll_rows = [row for row in samples if row["data"]["source"] == "poll"]
    assert poll_rows
    assert all(
        row["data"]["poll_requested_at_monotonic_ns"] < row["monotonic_ns"]
        for row in poll_rows
    )


def test_expected_encoder_source_can_be_declared_per_axis(tmp_path: Path) -> None:
    feedback = _FakeFeedback()
    feedback.publish(_sample(axis=1, sequence=1, received_at=20.001))
    feedback.publish(_sample(axis=2, sequence=1, received_at=20.002))
    archive = _archive(tmp_path)
    capture = Phase1StudyEncoderCapture(
        feedback,
        archive,
        expected_source={1: "auto_return", 2: "poll"},
        monotonic=lambda: 20.5,
    )

    capture.start(after_sequence_by_axis={1: 0, 2: 0})
    result = capture.close()
    manifest = archive.finalize()

    assert result.complete is True
    assert result.samples_accepted_by_axis == {1: 1, 2: 1}
    assert manifest["state"] == "complete"


def test_capture_archives_ring_overwrite_as_explicit_gap_and_partial_result(tmp_path: Path) -> None:
    feedback = _FakeFeedback(capacity=3)
    for sequence in range(1, 7):
        feedback.publish(_sample(axis=1, sequence=sequence, received_at=20.0 + sequence * 0.01))
    archive = _archive(tmp_path)
    capture = _capture(feedback, archive)

    capture.start(after_sequence_by_axis={1: 0, 2: 0})
    result = capture.close()
    manifest = archive.finalize(state="partial", reason="encoder ring reported overwritten samples")

    assert result.complete is False
    assert result.ring_missing_sequences_by_axis == {1: 3, 2: 0}
    assert result.samples_accepted_by_archive == 3
    assert manifest["state"] == "partial"
    events = _read_records(archive.directory / "events.jsonl")
    gaps = [event for event in events if event["name"] == "encoder_ring_gap"]
    assert len(gaps) == 1
    assert gaps[0]["data"]["schema"] == "phase1.encoder_ring_gap.v1"
    assert gaps[0]["data"]["missing_sequence_start"] == 1
    assert gaps[0]["data"]["missing_sequence_end"] == 3


def test_queue_rejection_is_incomplete_and_persisted_when_queue_recovers(
    tmp_path: Path,
    monkeypatch,
) -> None:
    feedback = _FakeFeedback()
    feedback.publish(_sample(axis=1, sequence=1, received_at=20.001))
    archive = _archive(tmp_path)
    original_append_sample = archive.append_sample
    rejected_once = False

    def reject_once(name: str, *, monotonic_ns: int, data: dict[str, object]) -> int:
        nonlocal rejected_once
        if not rejected_once:
            rejected_once = True
            raise ArchiveQueueFull("simulated full writer queue")
        return original_append_sample(name, monotonic_ns=monotonic_ns, data=data)

    monkeypatch.setattr(archive, "append_sample", reject_once)
    capture = _capture(feedback, archive)

    capture.start(after_sequence_by_axis={1: 0, 2: 0})
    _wait_for(lambda: any(reason.startswith("archive append failed:") for reason in capture.result().incomplete_reasons))
    result = capture.close()
    manifest = archive.finalize(state="partial", reason="encoder capture reported an archive queue failure")

    assert result.complete is False
    assert result.fatal_error is None
    assert result.archive_rejected_samples_by_axis[1] == 1
    assert manifest["state"] == "partial"
    events = _read_records(archive.directory / "events.jsonl")
    failures = [event for event in events if event["name"] == "encoder_archive_incomplete"]
    assert len(failures) == 1, (events, result, manifest)
    assert failures[0]["data"]["schema"] == "phase1.encoder_archive_incomplete.v1"
    assert failures[0]["data"]["failure_type"] == "ArchiveQueueFull"
    assert failures[0]["data"]["rejected_samples_by_axis"] == {"1": 1, "2": 0}


def test_writer_failure_stops_capture_and_reports_unarchivable_loss(tmp_path: Path, monkeypatch) -> None:
    feedback = _FakeFeedback()
    feedback.publish(_sample(axis=2, sequence=1, received_at=20.001))
    archive = _archive(tmp_path)

    def fail_write(name: str, *, monotonic_ns: int, data: dict[str, object]) -> int:
        del name, monotonic_ns, data
        raise ArchiveWriteError("simulated failed archive writer")

    monkeypatch.setattr(archive, "append_sample", fail_write)
    capture = _capture(feedback, archive)

    capture.start(after_sequence_by_axis={1: 0, 2: 0})
    _wait_for(lambda: capture.result().fatal_error is not None)
    result = capture.close()
    manifest = archive.finalize(state="partial", reason="encoder capture detected archive writer failure")

    assert result.complete is False
    assert "ArchiveWriteError" in result.fatal_error
    assert result.archive_rejected_samples_by_axis == {1: 0, 2: 1}
    assert manifest["state"] == "partial"
    assert manifest["records"]["accepted"] == 0


def test_close_drains_samples_already_in_feedback_before_returning(tmp_path: Path) -> None:
    feedback = _FakeFeedback()
    for sequence in range(1, 51):
        feedback.publish(_sample(axis=2, sequence=sequence, received_at=20.0 + sequence * 0.001))
    archive = _archive(tmp_path)
    capture = _capture(feedback, archive)

    capture.start(after_sequence_by_axis={1: 0, 2: 0})
    result = capture.close()
    manifest = archive.finalize()

    assert result.complete is True
    assert result.samples_accepted_by_archive == 50
    assert result.latest_sequences == {1: 0, 2: 50}
    assert manifest["records"]["written_by_kind"]["sample"] == 50


def test_capture_samples_can_be_appended_after_a_newer_session_event(tmp_path: Path) -> None:
    feedback = _FakeFeedback()
    feedback.publish(_sample(axis=1, sequence=1, received_at=20.010))
    feedback.publish(_sample(axis=2, sequence=1, received_at=20.011))
    archive = _archive(tmp_path)
    command_sequence = archive.append_event(
        "position-command",
        monotonic_ns=20_020_000_000,
        data={"target": "later than buffered encoder samples"},
    )
    capture = _capture(feedback, archive)

    capture.start(after_sequence_by_axis={1: 0, 2: 0})
    result = capture.close()
    manifest = archive.finalize()

    assert command_sequence == 1
    assert result.complete is True
    assert result.samples_accepted_by_archive == 2
    assert manifest["state"] == "complete"
    assert manifest["data_loss_detected"] is False
    events = _read_records(archive.directory / "events.jsonl")
    samples = _read_records(archive.directory / "samples.jsonl")
    assert events[0]["sequence"] == 1
    assert events[0]["timestamp_utc"] == "2026-10-04T00:00:00.020000Z"
    assert [sample["sequence"] for sample in samples] == [2, 3]
    assert [sample["monotonic_ns"] for sample in samples] == [20_010_000_000, 20_011_000_000]
    assert [sample["timestamp_utc"] for sample in samples] == [
        "2026-10-04T00:00:00.010000Z",
        "2026-10-04T00:00:00.011000Z",
    ]
    chronology = sorted(events + samples, key=lambda row: (row["monotonic_ns"], row["sequence"]))
    assert [row["sequence"] for row in chronology] == [2, 3, 1]


def test_result_is_incomplete_until_closed_and_future_cursor_is_rejected(tmp_path: Path) -> None:
    feedback = _FakeFeedback()
    archive = _archive(tmp_path)
    capture = _capture(feedback, archive)

    assert capture.result().complete is False
    with pytest.raises(ValueError, match="ahead"):
        capture.start(after_sequence_by_axis={1: 1, 2: 0})
    assert capture.result().started is False
    assert archive.finalize()["state"] == "complete"
