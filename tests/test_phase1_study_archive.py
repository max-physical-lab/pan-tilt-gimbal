from __future__ import annotations

import hashlib
import json
import os
import threading
from datetime import datetime, timezone
from pathlib import Path

import pytest

from gimbalctl import phase1_study_archive as archive_module
from gimbalctl.phase1_study_archive import (
    ArchiveFinalizationError,
    ArchiveQueueFull,
    ArchiveWriteError,
    ClockAnchor,
    Phase1StudyArchive,
)


def _anchor() -> ClockAnchor:
    return ClockAnchor(datetime(2026, 10, 4, tzinfo=timezone.utc), 10_000_000_000)


def _read_jsonl(path: Path) -> list[dict[str, object]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def test_ingestion_sequence_preserves_out_of_order_source_times_and_utc(tmp_path: Path) -> None:
    archive = Phase1StudyArchive.create(tmp_path, session_id="phase1-one", anchor=_anchor())
    event_sequence = archive.append_event("start", monotonic_ns=10_000_000_000, data={"path": "fixed"})
    sample_sequence = archive.append_sample("encoder", monotonic_ns=10_001_500_000, data={"pan_degrees": 2.5})
    late_sample_sequence = archive.append_event("command", monotonic_ns=10_001_000_000, data={"accepted": True})
    assert (event_sequence, sample_sequence, late_sample_sequence) == (1, 2, 3)
    manifest = archive.finalize()
    assert manifest["state"] == "complete"
    assert manifest["records"] == {
        "accepted": 3,
        "written": 3,
        "written_by_kind": {"event": 2, "sample": 1},
    }

    events = _read_jsonl(archive.directory / "events.jsonl")
    samples = _read_jsonl(archive.directory / "samples.jsonl")
    assert events[0]["sequence"] == 1
    assert events[0]["timestamp_utc"] == "2026-10-04T00:00:00.000000Z"
    assert events[1]["sequence"] == 3
    assert events[1]["monotonic_ns"] == 10_001_000_000
    assert events[1]["timestamp_utc"] == "2026-10-04T00:00:00.001000Z"
    assert samples[0]["sequence"] == 2
    assert samples[0]["timestamp_utc"] == "2026-10-04T00:00:00.001500Z"
    chronology = sorted(events + samples, key=lambda row: (row["monotonic_ns"], row["sequence"]))
    assert [row["sequence"] for row in chronology] == [1, 3, 2]

    original = (archive.directory / "events.jsonl").read_bytes()
    with pytest.raises(FileExistsError, match="session already exists"):
        Phase1StudyArchive.create(tmp_path, session_id="phase1-one", anchor=_anchor())
    assert (archive.directory / "events.jsonl").read_bytes() == original


def test_queue_saturation_is_fail_closed_and_allows_safety_stop_event(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    started = threading.Event()
    release = threading.Event()
    original_write = archive_module._write_data_line

    def blocked_write(fd: int, data: bytes) -> None:
        started.set()
        if not release.wait(timeout=5):
            raise TimeoutError("test writer was not released")
        original_write(fd, data)

    monkeypatch.setattr(archive_module, "_write_data_line", blocked_write)

    try:
        archive = Phase1StudyArchive.create(tmp_path, session_id="bounded", anchor=_anchor(), queue_capacity=1)
        archive.append_event("writing", monotonic_ns=10_000_000_001, data={})
        assert started.wait(timeout=2)
        archive.append_sample("queued", monotonic_ns=10_000_000_002, data={})
        with pytest.raises(ArchiveQueueFull, match="queue is full"):
            archive.append_event("overflow", monotonic_ns=10_000_000_003, data={})
        release.set()
        archive._queue.join()
        archive.append_event("safety-stop", monotonic_ns=10_000_000_004, data={"requested": True})
        manifest = archive.finalize()
        assert manifest["state"] == "partial"
        assert manifest["reason"] == "queue_overflow_rejected=1"
        assert manifest["data_loss_detected"] is True
        assert manifest["records"]["accepted"] == 3
        assert manifest["records"]["written"] == 3
        assert manifest["rejected_records"]["queue_overflow"] == 1
        assert manifest["rejected_records"]["queue_overflow_by_kind"] == {"event": 1, "sample": 0}
        events = _read_jsonl(archive.directory / "events.jsonl")
        assert [event["name"] for event in events] == ["writing", "safety-stop"]
    finally:
        release.set()


def test_backpressured_raw_batch_survives_high_rate_queue_pressure(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import time

    original_write = archive_module._write_data_line

    def paced_write(fd: int, data: bytes) -> None:
        time.sleep(0.0001)
        original_write(fd, data)

    monkeypatch.setattr(archive_module, "_write_data_line", paced_write)
    archive = Phase1StudyArchive.create(
        tmp_path, session_id="raw-backpressure", anchor=_anchor(), queue_capacity=8
    )
    deadline = time.monotonic() + 10.0
    row_count = 2_000
    for index in range(row_count):
        archive.append_sample_with_backpressure(
            "phase1_rate_trial_raw",
            monotonic_ns=10_000_000_001 + index,
            data={"row": index},
            deadline_monotonic=deadline,
        )

    manifest = archive.finalize(timeout_seconds=10.0)

    assert manifest["state"] == "complete"
    assert manifest["records"]["accepted"] == row_count
    assert manifest["records"]["written"] == row_count
    assert manifest["data_loss_detected"] is False
    rows = _read_jsonl(archive.directory / "samples.jsonl")
    assert [row["data"]["row"] for row in rows] == list(range(row_count))


def test_backpressure_deadline_preserves_partial_rows_and_marks_loss(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import time

    started = threading.Event()
    release = threading.Event()
    original_write = archive_module._write_data_line

    def blocked_write(fd: int, data: bytes) -> None:
        started.set()
        if not release.wait(timeout=5):
            raise TimeoutError("test writer was not released")
        original_write(fd, data)

    monkeypatch.setattr(archive_module, "_write_data_line", blocked_write)
    archive = Phase1StudyArchive.create(
        tmp_path, session_id="raw-backpressure-timeout", anchor=_anchor(), queue_capacity=1
    )
    try:
        archive.append_sample_with_backpressure(
            "raw", monotonic_ns=10_000_000_001, data={"row": 1},
            deadline_monotonic=time.monotonic() + 2,
        )
        assert started.wait(timeout=2)
        archive.append_sample_with_backpressure(
            "raw", monotonic_ns=10_000_000_002, data={"row": 2},
            deadline_monotonic=time.monotonic() + 2,
        )
        with pytest.raises(ArchiveQueueFull, match="backpressure deadline"):
            archive.append_sample_with_backpressure(
                "raw", monotonic_ns=10_000_000_003, data={"row": 3},
                deadline_monotonic=time.monotonic() + 0.01,
            )
        release.set()
        manifest = archive.finalize(timeout_seconds=2)
        assert manifest["state"] == "partial"
        assert manifest["data_loss_detected"] is True
        assert manifest["records"]["accepted"] == 2
        assert manifest["records"]["written"] == 2
        assert [row["data"]["row"] for row in _read_jsonl(archive.directory / "samples.jsonl")] == [1, 2]
    finally:
        release.set()


def test_writer_error_is_synchronous_and_leaves_partial_manifest(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def failed_write(_fd: int, _data: bytes) -> None:
        raise OSError("simulated disk failure")

    monkeypatch.setattr(archive_module, "_write_data_line", failed_write)

    archive = Phase1StudyArchive.create(tmp_path, session_id="failed", anchor=_anchor())
    archive.append_event("start", monotonic_ns=10_000_000_001, data={})
    archive._worker.join(timeout=2)
    assert not archive._worker.is_alive()
    with pytest.raises(ArchiveWriteError, match="writer has failed"):
        archive.append_sample("later", monotonic_ns=10_000_000_002, data={})
    with pytest.raises(ArchiveWriteError, match="partially finalized"):
        archive.finalize()

    manifest = json.loads((archive.directory / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["state"] == "partial"
    assert "simulated disk failure" in manifest["reason"]
    assert manifest["records"] == {
        "accepted": 1,
        "written": 0,
        "written_by_kind": {"event": 0, "sample": 0},
    }
    assert manifest["rejected_records"]["writer_failure"] == 1
    assert manifest["data_loss_detected"] is True
    assert manifest["writer_failure"] == {
        "type": "OSError",
        "message": "simulated disk failure",
        "accepted_not_written": 1,
    }


def test_finalize_timeout_keeps_writer_open_for_same_policy_retry(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    started = threading.Event()
    release = threading.Event()
    original_write = archive_module._write_data_line

    def blocked_write(fd: int, data: bytes) -> None:
        started.set()
        if not release.wait(timeout=5):
            raise TimeoutError("test writer was not released")
        original_write(fd, data)

    monkeypatch.setattr(archive_module, "_write_data_line", blocked_write)
    archive: Phase1StudyArchive | None = None
    try:
        archive = Phase1StudyArchive.create(
            tmp_path,
            session_id="finalize-timeout",
            anchor=_anchor(),
            queue_capacity=1,
        )
        archive.append_event("writing", monotonic_ns=10_000_000_001, data={})
        assert started.wait(timeout=2)
        archive.append_sample("queued", monotonic_ns=10_000_000_002, data={})

        with pytest.raises(TimeoutError, match="queue did not drain"):
            archive.finalize(timeout_seconds=0.01)
        assert archive.writer_running
        assert not (archive.directory / "manifest.json").exists()
        with pytest.raises(RuntimeError, match="preserve its original state"):
            archive.finalize(state="partial", reason="changed", timeout_seconds=0.01)
        with pytest.raises(RuntimeError, match="already finalizing"):
            archive.append_event("late", monotonic_ns=10_000_000_003, data={})

        release.set()
        manifest = archive.finalize(timeout_seconds=1.0)
        assert manifest["state"] == "complete"
        assert manifest["records"]["accepted"] == 2
        assert manifest["records"]["written"] == 2
        assert not archive.writer_running
    finally:
        release.set()
        if archive is not None and archive.writer_running:
            archive.finalize(timeout_seconds=1.0)


@pytest.mark.parametrize("failure_point", ["hash", "manifest"])
def test_archive_metadata_io_failure_is_terminal_and_unsealed(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    failure_point: str,
) -> None:
    archive = Phase1StudyArchive.create(tmp_path, session_id=f"metadata-{failure_point}", anchor=_anchor())
    archive.append_event("start", monotonic_ns=10_000_000_001, data={})

    if failure_point == "hash":
        def failed_hash(_fd: int) -> dict[str, int | str]:
            raise OSError("simulated archive hash read failure")

        monkeypatch.setattr(archive_module, "_describe_file", failed_hash)
    else:
        original_write_exclusive = archive_module._write_exclusive

        def failed_manifest_write(directory_fd: int, name: str, data: bytes) -> None:
            if name == "manifest.json":
                raise OSError("simulated manifest write failure")
            original_write_exclusive(directory_fd, name, data)

        monkeypatch.setattr(archive_module, "_write_exclusive", failed_manifest_write)

    with pytest.raises(ArchiveFinalizationError, match="remains unsealed"):
        archive.finalize()
    assert archive.finalization_failed is True
    assert archive.writer_running is False
    assert not (archive.directory / "manifest.json").exists()
    assert (archive.directory / "events.jsonl").is_file()
    with pytest.raises(ArchiveFinalizationError, match="previously failed"):
        archive.finalize()


def test_finalize_hashes_data_and_supports_explicit_partial_state(tmp_path: Path) -> None:
    archive = Phase1StudyArchive.create(tmp_path, session_id="partial", anchor=_anchor())
    archive.append_sample("position", monotonic_ns=10_000_000_001, data={"tilt": 4.0})
    manifest = archive.finalize(state="partial", reason="operator stopped session")
    assert manifest["state"] == "partial"
    assert manifest["reason"] == "operator stopped session"

    expected_names = {"events.jsonl", "samples.jsonl"}
    assert set(manifest["artifacts"]) == expected_names
    expected_sums = []
    for name, metadata in manifest["artifacts"].items():
        raw = (archive.directory / name).read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        assert metadata == {"sha256": digest, "size_bytes": len(raw)}
        expected_sums.append(f"{digest}  {name}")
    assert (archive.directory / "SHA256SUMS").read_text(encoding="ascii").splitlines() == sorted(
        expected_sums, key=lambda line: line.rsplit("  ", 1)[-1]
    )
    assert "manifest.json" not in manifest["artifacts"]
    with pytest.raises(RuntimeError, match="already been finalized"):
        archive.finalize(state="partial", reason="duplicate")


def test_archive_rejects_path_escape_symlink_and_non_finite_record(tmp_path: Path) -> None:
    outside = tmp_path.parent / f"{tmp_path.name}-outside"
    outside.mkdir()
    with pytest.raises(ValueError, match="path component"):
        Phase1StudyArchive.create(tmp_path, session_id="../escape", anchor=_anchor())
    link = tmp_path / "symlink-session"
    link.symlink_to(outside, target_is_directory=True)
    with pytest.raises(ValueError, match="must not be a symlink"):
        Phase1StudyArchive.create(tmp_path, session_id="symlink-session", anchor=_anchor())
    assert list(outside.iterdir()) == []

    archive = Phase1StudyArchive.create(tmp_path, session_id="safe", anchor=_anchor())
    with pytest.raises(ValueError, match="Out of range float"):
        archive.append_sample("bad-number", monotonic_ns=10_000_000_001, data={"pan": float("nan")})
    manifest = archive.finalize()
    assert manifest["records"]["accepted"] == 0
    mode = os.stat(archive.directory).st_mode & 0o777
    assert mode == 0o700
    assert os.stat(archive.directory / "samples.jsonl").st_mode & 0o777 == 0o600
