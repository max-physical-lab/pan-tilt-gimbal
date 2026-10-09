from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
from typing import Any

from gimbalctl.phase1.archive.store import ClockAnchor, Phase1StudyArchive
from gimbalctl.phase1.encoder.report import build_report
from gimbalctl.can.codec import checksum
from reports.phase1_encoder_archive_report import render_markdown


_SEQUENCE_SEMANTICS = "process_receive_sequence_not_device_frame_sequence"


def _sample(
    *,
    axis: int = 1,
    sequence: int = 1,
    counts: int | None = 100,
    monotonic_ns: int = 1_000_000_000,
    source: str = "poll",
    request_sequence: int | None = None,
    poll_requested_at_monotonic_ns: int | None = None,
) -> dict[str, Any]:
    data: dict[str, Any] = {
        "axis": axis,
        "node_id": axis,
        "software_receive_sequence": sequence,
        "software_sequence_semantics": _SEQUENCE_SEMANTICS,
        "raw_counts": counts,
        "source": source,
        "request_sequence": (sequence if source == "poll" else None)
        if request_sequence is None
        else request_sequence,
        "poll_requested_at_monotonic_ns": (
            monotonic_ns - 5_000_000
            if source == "poll" and poll_requested_at_monotonic_ns is None
            else poll_requested_at_monotonic_ns
        ),
        "period_seconds": 0.01,
        "received_at_utc_unix_seconds": 1_800_000_000.0 + monotonic_ns / 1_000_000_000,
        "received_at_monotonic_seconds": monotonic_ns / 1_000_000_000,
        "raw_frame_data_hex": _raw_frame_hex(axis, counts if counts is not None else 0),
    }
    return data


def _raw_frame_hex(node_id: int, counts: int) -> str:
    response = b"\x35" + counts.to_bytes(6, byteorder="big", signed=True)
    return (response + bytes((checksum(node_id, response),))).hex()


def _archive(
    tmp_path: Path,
    samples: list[dict[str, Any]],
    *,
    events: list[tuple[str, int, dict[str, Any]]] | None = None,
    state: str = "complete",
) -> Path:
    anchor = ClockAnchor(datetime(2026, 10, 4, tzinfo=timezone.utc), 0)
    archive = Phase1StudyArchive.create(tmp_path, session_id="phase1-report-test", anchor=anchor)
    for sample in samples:
        archive.append_sample(
            "encoder_0x35",
            monotonic_ns=int(sample.pop("_monotonic_ns")),
            data=sample,
        )
    for name, monotonic_ns, data in events or []:
        archive.append_event(name, monotonic_ns=monotonic_ns, data=data)
    if state == "partial":
        archive.finalize(state="partial", reason="fixture capture was intentionally partial")
    else:
        archive.finalize()
    return archive.directory


def _sample_record(
    *,
    axis: int = 1,
    sequence: int = 1,
    counts: int | None = 100,
    monotonic_ns: int = 1_000_000_000,
    source: str = "poll",
    request_sequence: int | None = None,
    poll_requested_at_monotonic_ns: int | None = None,
) -> dict[str, Any]:
    received_seconds = monotonic_ns / 1_000_000_000
    data = _sample(
        axis=axis,
        sequence=sequence,
        counts=counts,
        monotonic_ns=int(received_seconds * 1_000_000_000),
        source=source,
        request_sequence=request_sequence,
        poll_requested_at_monotonic_ns=poll_requested_at_monotonic_ns,
    )
    data["received_at_monotonic_seconds"] = received_seconds
    data["_monotonic_ns"] = int(received_seconds * 1_000_000_000)
    return data


def _records(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def _rewrite_jsonl(path: Path, rows: list[Any]) -> None:
    path.write_text("".join(json.dumps(row, sort_keys=True, separators=(",", ":")) + "\n" for row in rows), encoding="utf-8")


def _reseal(directory: Path) -> None:
    manifest_path = directory / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    artifacts = {}
    for name in ("events.jsonl", "samples.jsonl"):
        raw = (directory / name).read_bytes()
        artifacts[name] = {"sha256": hashlib.sha256(raw).hexdigest(), "size_bytes": len(raw)}
    manifest["artifacts"] = artifacts
    event_lines = len((directory / "events.jsonl").read_text(encoding="utf-8").splitlines())
    sample_lines = len((directory / "samples.jsonl").read_text(encoding="utf-8").splitlines())
    total = event_lines + sample_lines
    manifest["records"] = {
        "accepted": total,
        "written": total,
        "written_by_kind": {"event": event_lines, "sample": sample_lines},
    }
    manifest["data_loss_detected"] = False
    manifest["state"] = "complete"
    manifest_path.write_text(json.dumps(manifest, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    (directory / "SHA256SUMS").write_text(
        "".join(f"{artifacts[name]['sha256']}  {name}\n" for name in sorted(artifacts)),
        encoding="ascii",
    )


def _archive_samples(
    tmp_path: Path,
    samples: list[dict[str, Any]],
    *,
    events: list[tuple[str, int, dict[str, Any]]] | None = None,
    state: str = "complete",
) -> Path:
    return _archive(tmp_path, [dict(sample) for sample in samples], events=events, state=state)


def test_valid_archive_reports_per_axis_receive_timing_and_encoder_count_velocity(tmp_path: Path) -> None:
    directory = _archive_samples(
        tmp_path,
        [
            _sample_record(sequence=1, counts=100, monotonic_ns=1_000_000_000),
            _sample_record(sequence=2, counts=200, monotonic_ns=1_010_000_000),
            _sample_record(sequence=3, counts=500, monotonic_ns=1_030_000_000),
            _sample_record(axis=2, sequence=1, counts=-5, monotonic_ns=1_001_000_000, source="auto_return"),
            _sample_record(axis=2, sequence=2, counts=5, monotonic_ns=1_011_000_000, source="auto_return"),
        ],
    )

    report = build_report(directory)

    assert report["integrity"]["status"] == "verified"
    axis1 = report["axes"]["1"]
    assert axis1["receive_timing"]["interval_seconds"]["percentiles"]["p50"] == 0.015
    assert axis1["receive_timing"]["archived_observation_rate_hz"]["value_hz"] == 2 / 0.03
    assert axis1["count_velocity"]["counts_per_second"]["min"] == 10_000
    assert axis1["count_velocity"]["counts_per_second"]["max"] == 15_000
    assert "motor_degrees_per_second" not in axis1["count_velocity"]
    assert axis1["count_velocity"]["status"] == "available"
    latency = axis1["matched_poll_request_receive_latency"]
    assert latency["status"] == "available"
    assert latency["valid_response_count"] == 3
    assert latency["latency_ms"]["p50"] == 5.0
    assert axis1["frame_validation"]["counts_by_status"] == {"verified": 3}
    assert report["axes"]["2"]["sources"] == {"auto_return": 2}
    assert report["axes"]["2"]["frame_validation"]["counts_by_status"] == {"verified": 2}
    assert report["axes"]["2"]["matched_poll_request_receive_latency"]["status"] == "unavailable"
    assert report["axes"]["2"]["matched_poll_request_receive_latency"]["valid_response_count"] == 0
    assert report["axes"]["1"]["receive_timing"]["scope"].endswith("not complete CAN receive frequency")
    markdown = render_markdown(report)
    assert "Archive evidence completeness: complete" in markdown
    assert "not the complete CAN receive stream" in markdown


def test_poll_request_receive_latency_excludes_missing_timestamps_gaps_and_duplicates(tmp_path: Path) -> None:
    rows = [
        _sample_record(sequence=1, request_sequence=1, monotonic_ns=1_000_000_000),
        _sample_record(sequence=2, request_sequence=3, monotonic_ns=1_020_000_000),
        _sample_record(sequence=3, request_sequence=3, monotonic_ns=1_021_000_000),
        _sample_record(sequence=4, request_sequence=5, monotonic_ns=1_040_000_000),
    ]
    rows[3].pop("poll_requested_at_monotonic_ns")
    directory = _archive_samples(tmp_path, rows)

    report = build_report(directory)
    latency = report["axes"]["1"]["matched_poll_request_receive_latency"]

    assert latency["status"] == "partial"
    assert latency["valid_response_count"] == 1
    assert latency["latency_ms"]["max"] == 5.0
    assert latency["duplicate_request_sequences"] == 1
    assert latency["duplicate_request_sequence_rows"] == 2
    assert latency["missing_request_sequence_count_in_archive"] == 2
    assert latency["missing_request_timestamp_rows"] == 1
    assert report["archive_evidence"]["status"] == "complete"


def test_legacy_poll_archive_without_request_timestamp_stays_complete(tmp_path: Path) -> None:
    legacy = _sample_record(sequence=1, monotonic_ns=1_000_000_000)
    legacy.pop("poll_requested_at_monotonic_ns")
    report = build_report(_archive_samples(tmp_path, [legacy]))
    latency = report["axes"]["1"]["matched_poll_request_receive_latency"]

    assert report["archive_evidence"]["status"] == "complete"
    assert latency["status"] == "unavailable"
    assert latency["missing_request_timestamp_rows"] == 1


def test_poll_latency_rejects_invalid_or_nonmonotonic_request_timestamp(tmp_path: Path) -> None:
    invalid = _sample_record(
        sequence=1,
        request_sequence=1,
        monotonic_ns=1_000_000_000,
        poll_requested_at_monotonic_ns=-1,
    )
    nonmonotonic = _sample_record(
        sequence=2,
        request_sequence=2,
        monotonic_ns=1_010_000_000,
        poll_requested_at_monotonic_ns=1_010_000_000,
    )
    report = build_report(_archive_samples(tmp_path, [invalid, nonmonotonic]))
    latency = report["axes"]["1"]["matched_poll_request_receive_latency"]

    assert latency["status"] == "unavailable"
    assert latency["valid_response_count"] == 0
    assert latency["invalid_request_timestamp_rows"] == 1
    assert latency["nonmonotonic_timestamp_pairs"] == 1


def test_poll_request_timestamp_must_not_be_attached_to_auto_return_sample(tmp_path: Path) -> None:
    auto_return = _sample_record(
        sequence=1,
        monotonic_ns=1_000_000_000,
        source="auto_return",
        poll_requested_at_monotonic_ns=990_000_000,
    )
    report = build_report(_archive_samples(tmp_path, [auto_return]))
    latency = report["axes"]["1"]["matched_poll_request_receive_latency"]

    assert latency["status"] == "unavailable"
    assert latency["valid_response_count"] == 0
    assert latency["non_poll_rows_with_request_timestamp"] == 1
    assert report["input"]["incomplete_sample_rows"] == 1


def test_process_ring_and_archive_gaps_are_reported_as_software_evidence(tmp_path: Path) -> None:
    ring_gap = {
        "axis": 1,
        "node_id": 1,
        "software_sequence_semantics": _SEQUENCE_SEMANTICS,
        "missing_sequence_start": 2,
        "missing_sequence_end": 2,
        "missing_count": 1,
        "oldest_retained_sequence": 3,
        "latest_sequence_at_snapshot": 3,
        "ring_overwrites_total": 1,
    }
    incomplete = {
        "failure_type": "ArchiveQueueFull",
        "failure_message": "queue full",
        "software_sequence_semantics": _SEQUENCE_SEMANTICS,
        "rejected_samples_by_axis": {"1": 2},
        "ring_missing_sequences_by_axis": {"1": 1, "2": 0},
        "unarchived_ring_gap_events": 0,
        "rejected_record_count": 2,
    }
    directory = _archive_samples(
        tmp_path,
        [
            _sample_record(sequence=1, monotonic_ns=1_000_000_000),
            _sample_record(sequence=3, monotonic_ns=1_020_000_000),
        ],
        events=[
            ("encoder_ring_gap", 1_020_000_000, ring_gap),
            ("encoder_archive_incomplete", 1_021_000_000, incomplete),
        ],
        state="partial",
    )

    report = build_report(directory)

    assert report["integrity"]["status"] == "partial"
    assert report["axes"]["1"]["software_sequence"]["missing_sequence_count_in_archive"] == 1
    assert report["axes"]["1"]["receive_timing"]["archived_observation_rate_hz"]["status"] == "partial"
    gaps = report["gaps"]["process_receive"]["explicit_events"]
    assert gaps["explicit_ring_gap_count_by_axis"] == {"1": 1}
    assert gaps["archive_incomplete_event_count"] == 1
    assert gaps["archive_rejected_record_count_reported_by_capture"] == 2
    assert "CAN wire loss" in gaps["meaning"]
    assert report["gaps"]["archive_sequence"]["missing_sequence_count_between_archived_rows"] == 0


def test_missing_timestamps_make_rate_and_velocity_unavailable(tmp_path: Path) -> None:
    samples = [
        _sample_record(sequence=1, monotonic_ns=1_000_000_000),
        _sample_record(sequence=2, monotonic_ns=1_010_000_000),
        _sample_record(sequence=3, monotonic_ns=1_020_000_000),
    ]
    samples[1].pop("received_at_monotonic_seconds")
    directory = _archive_samples(tmp_path, samples)

    report = build_report(directory)
    axis = report["axes"]["1"]

    assert axis["invalid_timestamp_rows"] == 1
    assert axis["receive_timing"]["archived_observation_rate_hz"] == {
        "status": "unavailable",
        "value_hz": None,
        "reason": "fewer than two unambiguous, strictly increasing receive timestamps",
    }
    assert axis["count_velocity"]["counts_per_second"] is None
    assert axis["count_velocity"]["status"] == "unavailable"
    assert axis["receive_timing"]["interval_seconds"]["unavailable_intervals"] == 2


def test_duplicate_and_nonmonotonic_timestamps_do_not_create_fake_metrics(tmp_path: Path) -> None:
    directory = _archive_samples(
        tmp_path,
        [
            _sample_record(sequence=1, counts=10, monotonic_ns=1_000_000_000),
            _sample_record(sequence=2, counts=20, monotonic_ns=1_000_000_000),
            _sample_record(sequence=3, counts=30, monotonic_ns=900_000_000),
        ],
    )

    axis = build_report(directory)["axes"]["1"]

    timing = axis["receive_timing"]["interval_seconds"]
    assert timing["duplicate_timestamp_pairs"] == 1
    assert timing["nonmonotonic_timestamp_pairs"] == 1
    assert timing["percentiles"] is None
    assert axis["receive_timing"]["archived_observation_rate_hz"]["status"] == "unavailable"
    assert axis["receive_timing"]["archived_observation_rate_hz"]["value_hz"] is None
    assert axis["count_velocity"]["counts_per_second"] is None


def test_incomplete_sample_and_malformed_jsonl_are_counted_without_inventing_sequence_loss(tmp_path: Path) -> None:
    directory = _archive_samples(
        tmp_path,
        [
            _sample_record(sequence=1, counts=10, monotonic_ns=1_000_000_000),
            _sample_record(sequence=2, counts=None, monotonic_ns=1_010_000_000),
            _sample_record(sequence=3, counts=30, monotonic_ns=1_020_000_000),
        ],
    )
    path = directory / "samples.jsonl"
    rows = _records(path)
    rows.append({"kind": "sample", "name": "encoder_0x35", "data": {"axis": 1}})
    _rewrite_jsonl(path, rows)
    _reseal(directory)
    lines = path.read_text(encoding="utf-8").splitlines()
    lines[-1] = "{not json"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    _reseal(directory)

    report = build_report(directory)
    axis = report["axes"]["1"]

    assert report["integrity"]["status"] == "partial"
    assert report["input"]["malformed_sample_rows"] == 1
    assert report["input"]["invalid_sample_rows"] == 1
    assert report["input"]["incomplete_sample_rows"] == 1
    assert axis["software_sequence"]["missing_sequence_count_in_archive"] == 0
    assert axis["receive_timing"]["archived_observation_rate_hz"]["status"] == "partial"
    assert axis["count_velocity"]["status"] == "unavailable"
    assert axis["count_velocity"]["counts_per_second"] is None


def test_duplicate_process_sequences_and_archive_sequence_holes_are_explicit(tmp_path: Path) -> None:
    directory = _archive_samples(
        tmp_path,
        [
            _sample_record(sequence=1, counts=10, monotonic_ns=1_000_000_000),
            _sample_record(sequence=1, counts=10, monotonic_ns=1_000_000_000),
            _sample_record(sequence=3, counts=30, monotonic_ns=1_020_000_000),
        ],
    )
    path = directory / "samples.jsonl"
    rows = _records(path)
    rows[1]["sequence"] = rows[0]["sequence"]
    rows[-1]["sequence"] = 19
    _rewrite_jsonl(path, rows)
    _reseal(directory)

    report = build_report(directory)

    axis = report["axes"]["1"]
    assert axis["software_sequence"]["duplicate_rows"] == 1
    assert axis["software_sequence"]["missing_sequence_count_in_archive"] == 1
    assert axis["receive_timing"]["archived_observation_rate_hz"]["status"] == "unavailable"
    assert report["gaps"]["archive_sequence"]["missing_sequence_count_between_archived_rows"] == 17
    assert report["gaps"]["archive_sequence"]["duplicate_archive_sequence_rows"] == 1


def test_conflicting_duplicate_process_sequence_degrades_neighbor_metrics(tmp_path: Path) -> None:
    directory = _archive_samples(
        tmp_path,
        [
            _sample_record(sequence=1, counts=0, monotonic_ns=1_000_000_000),
            _sample_record(sequence=2, counts=10, monotonic_ns=1_010_000_000),
            _sample_record(sequence=2, counts=30, monotonic_ns=1_012_000_000),
            _sample_record(sequence=3, counts=40, monotonic_ns=1_020_000_000),
        ],
    )

    axis = build_report(directory)["axes"]["1"]

    assert axis["software_sequence"]["conflicted_duplicate_sequences"] == 1
    assert axis["receive_timing"]["interval_seconds"]["ambiguous_duplicate_sequences_excluded"] == 1
    assert axis["receive_timing"]["interval_seconds"]["status"] == "partial"
    assert axis["receive_timing"]["interval_seconds"]["sequence_gap_spanning_intervals"] == 1
    assert axis["receive_timing"]["archived_observation_rate_hz"]["status"] == "unavailable"
    assert axis["count_velocity"]["status"] == "partial"
    assert axis["count_velocity"]["sequence_gap_spanning_intervals"] == 1


def test_bad_mks_checksum_invalidates_sample_counts_and_velocity(tmp_path: Path) -> None:
    directory = _archive_samples(
        tmp_path,
        [
            _sample_record(sequence=1, counts=0, monotonic_ns=1_000_000_000),
            _sample_record(sequence=2, counts=10, monotonic_ns=1_010_000_000),
            _sample_record(sequence=3, counts=20, monotonic_ns=1_020_000_000),
            _sample_record(sequence=4, counts=30, monotonic_ns=1_030_000_000),
        ],
    )
    path = directory / "samples.jsonl"
    rows = _records(path)
    frame = bytearray.fromhex(rows[1]["data"]["raw_frame_data_hex"])
    frame[-1] ^= 0x01
    rows[1]["data"]["raw_frame_data_hex"] = frame.hex()
    _rewrite_jsonl(path, rows)
    _reseal(directory)

    report = build_report(directory)
    axis = report["axes"]["1"]

    assert report["integrity"]["status"] == "verified"
    assert report["archive_evidence"]["status"] == "partial"
    assert report["input"]["incomplete_sample_rows"] == 1
    assert axis["count_velocity"]["status"] == "partial"
    assert axis["count_velocity"]["valid_intervals"] == 1
    assert axis["count_velocity"]["unavailable_intervals"] == 2
    assert axis["count_velocity"]["counts_per_second"]["mean"] == 1_000
    assert any("MKS checksum mismatch" in item["reason"] for item in report["diagnostics"])
    assert axis["frame_validation"]["counts_by_status"]["invalid"] == 1


def test_mks_frame_count_mismatch_invalidates_sample_counts_and_velocity(tmp_path: Path) -> None:
    directory = _archive_samples(
        tmp_path,
        [
            _sample_record(sequence=1, counts=0, monotonic_ns=1_000_000_000),
            _sample_record(sequence=2, counts=10, monotonic_ns=1_010_000_000),
            _sample_record(sequence=3, counts=20, monotonic_ns=1_020_000_000),
            _sample_record(sequence=4, counts=30, monotonic_ns=1_030_000_000),
        ],
    )
    path = directory / "samples.jsonl"
    rows = _records(path)
    rows[1]["data"]["raw_frame_data_hex"] = _raw_frame_hex(1, 99)
    _rewrite_jsonl(path, rows)
    _reseal(directory)

    report = build_report(directory)
    axis = report["axes"]["1"]

    assert report["integrity"]["status"] == "verified"
    assert report["archive_evidence"]["status"] == "partial"
    assert report["input"]["incomplete_sample_rows"] == 1
    assert axis["count_velocity"]["status"] == "partial"
    assert axis["count_velocity"]["valid_intervals"] == 1
    assert axis["count_velocity"]["unavailable_intervals"] == 2
    assert axis["count_velocity"]["counts_per_second"]["mean"] == 1_000
    assert any("do not match raw_counts" in item["reason"] for item in report["diagnostics"])
    assert axis["frame_validation"]["counts_by_status"]["count_mismatch"] == 1


def test_missing_archive_artifact_is_reported_and_metrics_remain_unavailable(tmp_path: Path) -> None:
    directory = _archive_samples(
        tmp_path,
        [_sample_record(sequence=1, monotonic_ns=1_000_000_000)],
    )
    (directory / "samples.jsonl").unlink()

    report = build_report(directory)

    assert report["integrity"]["status"] == "failed"
    assert report["axes"] == {}
    assert "archive artifact samples.jsonl is not readable after finalization" in report["integrity"]["issues"]


def test_unsealed_manifest_degrades_readable_metrics_to_partial(tmp_path: Path) -> None:
    directory = _archive_samples(
        tmp_path,
        [
            _sample_record(sequence=1, counts=10, monotonic_ns=1_000_000_000),
            _sample_record(sequence=2, counts=20, monotonic_ns=1_010_000_000),
        ],
    )
    (directory / "manifest.json").unlink()

    report = build_report(directory)

    axis = report["axes"]["1"]
    assert report["integrity"]["status"] == "unsealed"
    assert report["archive_evidence"]["status"] == "unverified"
    assert axis["receive_timing"]["archived_observation_rate_hz"]["status"] == "partial"
    assert axis["receive_timing"]["archived_observation_rate_hz"]["value_hz"] == 100
    assert axis["count_velocity"]["status"] == "partial"
    assert axis["count_velocity"]["counts_per_second"]["mean"] == 1_000
