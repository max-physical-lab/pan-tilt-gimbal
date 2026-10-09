from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest

from gimbalctl.phase1.archive.store import ClockAnchor, Phase1StudyArchive
from gimbalctl.encoder.feedback_models import EncoderAxisSampleWindow
from gimbalctl.phase1.evidence.session import Phase1StudyEvidenceFinalization
from gimbalctl.phase1.archive.evidence import (
    archive_phase1_evidence_window,
)
from gimbalctl.phase1.archive.evidence_reader import (
    WINDOW_RECORD_NAME,
    WINDOW_ROWS_RECORD_NAME,
    replay_phase1_evidence_window,
)
from gimbalctl.phase1.evidence.reducer import (
    Phase1AxisEvidenceWindow,
    reduce_axis_evidence,
)
from gimbalctl.phase1.evidence.window import (
    Phase1EvidenceWindowBuild,
    Phase1EvidenceWindowRequest,
    TraceProvenance,
)
from gimbalctl.phase1.motion_acceptance import MotionAxis
from tools.phase1_api import candidate_evidence as phase1_candidate_evidence
from tools.phase1_api.candidate_evidence import CandidateRingCursors, Phase1CandidateEvidence


class MemoryWriter:
    def __init__(self) -> None:
        self.records: list[dict[str, object]] = []

    def append_sample(self, name: str, *, monotonic_ns: int, data: dict[str, object]) -> int:
        self.records.append({"name": name, "monotonic_ns": monotonic_ns, "data": data})
        return len(self.records)


def _complete_build() -> Phase1EvidenceWindowBuild:
    window = Phase1AxisEvidenceWindow(
        axis=MotionAxis.PAN,
        target_rate_hz=100,
        maximum_absolute_target_offset_degrees=10.0,
        owner_instance_id="owner-1",
        expected_owner_instance_id="owner-1",
        path_id="path-1",
        expected_encoder_source="poll",
        f5_rows=tuple(
            {
                "sequence": sequence,
                "path_id": "path-1",
                "generation": 7,
                "stale_generation_at_completion": False,
                "hold": False,
                "velocity_degrees_per_second": 1.0,
                "write_status": "success",
                "write_timing_source": "can_tx_receipt",
                "write_completed_monotonic_seconds": 2.0 + (sequence - 1) * 0.01,
                "attempt_completed_monotonic_seconds": 2.0 + (sequence - 1) * 0.01,
            }
            for sequence in range(1, 4)
        ),
        encoder_0x35_rows=tuple(
            {
                "sample_kind": "raw_encoder_0x35_telemetry",
                "status": "ok",
                "planner_feedback": False,
                "position_metrics_available": False,
                "source_sequence": sequence,
                "stream_generation": 3,
                "source": "poll",
                "received_at_monotonic_seconds": 2.0 + (sequence - 1) * 0.01,
                "sample_age_seconds": 0.001,
                "raw_encoder_counts_0x35": 1000 + sequence,
                "raw_frame_data_hex": "3501000000",
            }
            for sequence in range(1, 4)
        ),
        settle_rows=tuple(
            {
                "sample_kind": "settle_feedback",
                "status": "ok",
                "read_cycle_id": cycle,
                "owner_instance_id": "owner-1",
                "is_fresh": True,
                "sample_age_seconds": 0.001,
                "monotonic": 3.0 + (cycle - 1) * 0.1,
                "tracking_error_degrees": 0.1,
                "coordinate_counts": 1000 + cycle,
                "received_monotonic_ns": int((3.0 + (cycle - 1) * 0.1) * 1e9),
            }
            for cycle in range(1, 4)
        ),
        speed_rows=tuple(
            {
                "sample_kind": "speed_feedback",
                "status": "ok",
                "read_cycle_id": cycle,
                "owner_instance_id": "owner-1",
                "velocity_degrees_per_second": 0.0,
                "speed_rpm": 0,
                "received_monotonic_ns": int((3.0 + (cycle - 1) * 0.1 + 0.001) * 1e9),
            }
            for cycle in range(1, 4)
        ),
        runtime_settled=True,
    )
    return Phase1EvidenceWindowBuild(
        window=window,
        policy_evidence=reduce_axis_evidence(window),
        integrity_gaps=(),
        request=Phase1EvidenceWindowRequest(
            axis=MotionAxis.PAN,
            target_rate_hz=100,
            path_id="path-1",
            expected_reference_generation=7,
            expected_owner_instance_id="owner-1",
            expected_encoder_source="poll",
            window_start_monotonic_seconds=2.0,
            window_end_monotonic_seconds=2.02,
            maximum_absolute_target_offset_degrees=10.0,
            runtime_settled=True,
        ),
        source_provenance=tuple(
            (
                name,
                TraceProvenance(
                    owner_start_instance_id="owner-1",
                    owner_end_instance_id="owner-1",
                    owner_pinned_for_window=True,
                    monotonic_clock_anchor_id="boot-1/monotonic",
                    path_id="path-1",
                    reference_generation=7,
                ),
            )
            for name in ("f5", "encoder_0x35", "settle")
        ),
    )


def _archive_in_memory(*, rows_per_chunk: int = 2) -> MemoryWriter:
    writer = MemoryWriter()
    archive_phase1_evidence_window(
        writer,
        _complete_build(),
        window_id="pan-rate-100-trial-1",
        archived_at_monotonic_ns=4_000_000_000,
        rows_per_chunk=rows_per_chunk,
    )
    return writer


def test_archive_writer_and_reader_round_trip_recompute_reducer(tmp_path: Path) -> None:
    build = _complete_build()
    anchor = ClockAnchor.capture()
    archive = Phase1StudyArchive.create(
        tmp_path,
        session_id="window-archive-roundtrip",
        anchor=anchor,
    )
    try:
        sequences = archive_phase1_evidence_window(
            archive,
            build,
            window_id="pan-rate-100-trial-1",
            archived_at_monotonic_ns=anchor.monotonic_ns,
            rows_per_chunk=2,
        )
        assert sequences
        archive.finalize(
            state="partial",
            reason="codec test fixture",
            session_metadata={},
            timeout_seconds=2.0,
        )
    finally:
        if archive.writer_running:
            archive.finalize(
                state="partial",
                reason="codec test fixture",
                session_metadata={},
                timeout_seconds=2.0,
            )

    records = [
        json.loads(line)
        for line in (archive.directory / "samples.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert any(record["name"] == WINDOW_RECORD_NAME for record in records)
    assert any(record["name"] == WINDOW_ROWS_RECORD_NAME for record in records)
    archived_window = next(
        record["data"] for record in records if record["name"] == WINDOW_RECORD_NAME
    )
    phase_timing = archived_window["phase_timing"]
    assert phase_timing["moving_f5_receipt_end_monotonic_seconds"] == max(
        row["write_completed_monotonic_seconds"] for row in build.window.f5_rows
    )
    assert phase_timing["post_motion_0x31_start_monotonic_seconds"] == min(
        row["monotonic"] for row in build.window.settle_rows
    )
    assert phase_timing["post_motion_0x31_start_monotonic_seconds"] > phase_timing[
        "moving_f5_receipt_end_monotonic_seconds"
    ]
    archive_reader_rows = list(enumerate(records, start=1))
    replayed = replay_phase1_evidence_window("pan-rate-100-trial-1", archive_reader_rows)

    assert replayed.window == build.window
    assert replayed.request == build.request
    assert replayed.source_provenance == build.source_provenance
    assert replayed.policy_evidence == reduce_axis_evidence(build.window)
    assert replayed.policy_evidence == build.policy_evidence
    assert replayed.integrity_gaps == ()
    assert replayed.complete


def test_legacy_v1_fixture_without_phase_timing_replays_unchanged() -> None:
    writer = _archive_in_memory()
    manifest = next(record["data"] for record in writer.records if record["name"] == WINDOW_RECORD_NAME)
    manifest.pop("phase_timing")

    replayed = replay_phase1_evidence_window("pan-rate-100-trial-1", list(enumerate(writer.records, 1)))

    assert replayed.complete
    assert replayed.window == _complete_build().window
    assert replayed.integrity_gaps == ()


def test_candidate_failure_seals_and_replays_buffered_partial_window(monkeypatch: pytest.MonkeyPatch) -> None:
    class _OwnerFeedback:
        def samples_since_sequences(self, _cursors):
            return (
                EncoderAxisSampleWindow(
                    axis=1,
                    node_id=1,
                    after_sequence=0,
                    oldest_sequence=None,
                    latest_sequence=0,
                    ring_overwrites=0,
                    missing_sequences=0,
                    samples=(),
                ),
            )

    class _Owner:
        instance_id = "owner-1"
        encoder_feedback = _OwnerFeedback()

    class _Runtime:
        def trace_snapshot(self, _axis, **_kwargs):
            return {"samples": [], "latest_sequence": 0, "dropped_samples": 0, "first_available_sequence": 1}

        def encoder_trace_snapshot(self, _axis, **_kwargs):
            return {"samples": [], "latest_sequence": 0, "dropped_samples": 0, "first_available_sequence": 1}

        def speed_trace_snapshot(self, _axis, **_kwargs):
            return {"samples": [], "latest_sequence": 0, "dropped_samples": 0, "first_available_sequence": 1}

        def feedback_cycle_snapshot(self, _axis, **_kwargs):
            return {"cycles": [], "latest_read_cycle_id": 0, "dropped_cycles": 0, "first_available_read_cycle_id": 1}

    class _State:
        _owner = _Owner()
        motion_runtime = _Runtime()

        @classmethod
        def current_can_owner(cls):
            return cls._owner

    class _CandidateControl:
        def owner_is_current(self, owner_instance_id):
            return owner_instance_id == _State.current_can_owner().instance_id

        def encoder_feedback_source(self, owner_instance_id):
            if not self.owner_is_current(owner_instance_id):
                return None
            return _State.current_can_owner().encoder_feedback

        def encoder_samples_since_sequences(self, owner_instance_id, cursors):
            source = self.encoder_feedback_source(owner_instance_id)
            if source is None:
                raise RuntimeError("owner changed")
            return source.samples_since_sequences(cursors)

        def f5_trace(self, axis, **kwargs):
            return _State.motion_runtime.trace_snapshot(axis, **kwargs)

        def encoder_trace(self, axis, **kwargs):
            return _State.motion_runtime.encoder_trace_snapshot(axis, **kwargs)

        def speed_trace(self, axis, **kwargs):
            return _State.motion_runtime.speed_trace_snapshot(axis, **kwargs)

        def feedback_cycles(self, axis, **kwargs):
            return _State.motion_runtime.feedback_cycle_snapshot(axis, **kwargs)

    class _CaptureResult:
        complete = False
        incomplete_reasons = ("synthetic encoder gap",)
        start_sequences = {1: 0, 2: 0}

    class _Session:
        def __init__(self):
            self.archive_directory = Path("/tmp/phase1-partial-fixture")
            self.writer = MemoryWriter()
            self.outcome = None

        def close_capture(self):
            return _CaptureResult()

        def append_evidence_window(self, build, *, window_id, archived_at_monotonic_ns):
            return archive_phase1_evidence_window(
                self.writer,
                build,
                window_id=window_id,
                archived_at_monotonic_ns=archived_at_monotonic_ns,
            )

        def finish(self, *, session_outcome, **_kwargs):
            self.outcome = session_outcome
            return Phase1StudyEvidenceFinalization(
                sealed=True,
                complete=False,
                manifest={"state": "partial"},
                capture=None,
                reasons=("candidate failed",),
            )

    monkeypatch.setattr(phase1_candidate_evidence, "build_phase1_evidence_window", lambda *_args, **_kwargs: _complete_build())
    evidence = Phase1CandidateEvidence(
        _CandidateControl(),
        type("Request", (), {"axis": 1, "update_rate_hz": 100, "target_degrees": 10.0})(),
        session_id="candidate-partial",
        archive_root=Path("/tmp"),
        owner_instance_id="owner-1",
        encoder_source="poll",
        encoder_sources_by_axis={1: "poll", 2: "auto_return"},
    )
    evidence.session = _Session()
    evidence.cursors = CandidateRingCursors(0, 0, 0, 0, 0, 0, 0, 0, 0)
    evidence.start_sequences = {1: 0, 2: 0}

    result = evidence.fail_and_seal("mid-motion failure", cleanup_confirmed=False)
    session = evidence.session
    assert result["partial_window_archived"] is True, result.get("partial_capture_reasons")
    replayed = replay_phase1_evidence_window(
        "candidate-partial-partial",
        list(enumerate(session.writer.records, 1)),
    )

    assert result["status"] == "failed"
    assert result["partial_window_archived"] is True
    assert session.outcome == "failed"
    assert replayed.window.f5_rows
    assert replayed.window.encoder_0x35_rows
    assert replayed.window.settle_rows


def test_missing_and_duplicate_chunks_fail_closed() -> None:
    missing_writer = _archive_in_memory(rows_per_chunk=1)
    missing_index = next(
        index
        for index, record in enumerate(missing_writer.records)
        if record["name"] == WINDOW_ROWS_RECORD_NAME
        and record["data"]["family"] == "f5_rows"
        and record["data"]["chunk_index"] == 0
    )
    del missing_writer.records[missing_index]
    missing = replay_phase1_evidence_window("pan-rate-100-trial-1", missing_writer.records)
    assert not missing.complete
    assert "archive_f5_rows_chunk_missing_or_unexpected" in missing.integrity_gaps
    assert missing.policy_evidence.rate.moving_f5_average_rate_hz is None

    duplicate_writer = _archive_in_memory(rows_per_chunk=1)
    first_f5_chunk = next(
        record
        for record in duplicate_writer.records
        if record["name"] == WINDOW_ROWS_RECORD_NAME
        and record["data"]["family"] == "f5_rows"
        and record["data"]["chunk_index"] == 0
    )
    duplicate_writer.records.append(first_f5_chunk)
    duplicate = replay_phase1_evidence_window("pan-rate-100-trial-1", duplicate_writer.records)
    assert not duplicate.complete
    assert "archive_f5_rows_duplicate_chunk" in duplicate.integrity_gaps
    assert duplicate.policy_evidence.rate.moving_f5_average_rate_hz is None


def test_out_of_order_chunks_replay_in_declared_row_order() -> None:
    writer = _archive_in_memory(rows_per_chunk=1)
    f5_chunk_indices = [
        index
        for index, record in enumerate(writer.records)
        if record["name"] == WINDOW_ROWS_RECORD_NAME
        and record["data"]["family"] == "f5_rows"
    ]
    writer.records[f5_chunk_indices[0]], writer.records[f5_chunk_indices[1]] = (
        writer.records[f5_chunk_indices[1]],
        writer.records[f5_chunk_indices[0]],
    )

    replayed = replay_phase1_evidence_window("pan-rate-100-trial-1", writer.records)

    assert replayed.window == _complete_build().window
    assert replayed.complete


def test_unknown_and_out_of_range_chunks_fail_closed() -> None:
    unknown_writer = _archive_in_memory(rows_per_chunk=1)
    unknown_chunk = next(
        record
        for record in unknown_writer.records
        if record["name"] == WINDOW_ROWS_RECORD_NAME
        and record["data"]["family"] == "f5_rows"
    )
    unknown_chunk["data"]["family"] = "unrecognized_rows"
    unknown = replay_phase1_evidence_window("pan-rate-100-trial-1", unknown_writer.records)
    assert not unknown.complete
    assert "archive_unknown_row_family" in unknown.integrity_gaps
    assert unknown.policy_evidence.rate.moving_f5_average_rate_hz is None

    out_of_range_writer = _archive_in_memory(rows_per_chunk=1)
    out_of_range_writer.records.append(
        {
            "name": WINDOW_ROWS_RECORD_NAME,
            "monotonic_ns": 4_000_000_000,
            "data": {
                "schema": "phase1.evidence-window-archive.v1",
                "window_id": "pan-rate-100-trial-1",
                "family": "f5_rows",
                "chunk_index": 3,
                "chunk_count": 3,
                "first_row_index": 3,
                "rows": [],
            },
        }
    )
    out_of_range = replay_phase1_evidence_window(
        "pan-rate-100-trial-1", out_of_range_writer.records
    )
    assert not out_of_range.complete
    assert "archive_f5_rows_chunk_missing_or_unexpected" in out_of_range.integrity_gaps
    assert out_of_range.policy_evidence.rate.moving_f5_average_rate_hz is None


def test_writer_mid_append_failure_leaves_detectable_partial_window() -> None:
    class FailAfterTwoWrites(MemoryWriter):
        def append_sample(self, name: str, *, monotonic_ns: int, data: dict[str, object]) -> int:
            if len(self.records) == 2:
                raise OSError("simulated archive queue failure")
            return super().append_sample(name, monotonic_ns=monotonic_ns, data=data)

    writer = FailAfterTwoWrites()
    with pytest.raises(OSError, match="simulated archive queue failure"):
        archive_phase1_evidence_window(
            writer,
            _complete_build(),
            window_id="partial-write-window",
            archived_at_monotonic_ns=4_000_000_000,
            rows_per_chunk=1,
        )

    replayed = replay_phase1_evidence_window("partial-write-window", writer.records)

    assert len(writer.records) == 2
    assert not replayed.complete
    assert "archive_f5_rows_chunk_missing_or_unexpected" in replayed.integrity_gaps
    assert replayed.policy_evidence.rate.moving_f5_average_rate_hz is None


@pytest.mark.parametrize(
    "corrupt",
    (
        lambda manifest: manifest.__setitem__("schema", "future.schema"),
        lambda manifest: manifest["window"].__setitem__("axis", "unknown"),
        lambda manifest: manifest["row_counts"].__setitem__("f5_rows", True),
        lambda manifest: manifest.pop("source_provenance"),
    ),
)
def test_invalid_archive_metadata_or_schema_is_rejected(corrupt: Any) -> None:
    writer = _archive_in_memory()
    manifest = next(
        record["data"] for record in writer.records if record["name"] == WINDOW_RECORD_NAME
    )
    corrupt(manifest)

    with pytest.raises(ValueError):
        replay_phase1_evidence_window("pan-rate-100-trial-1", writer.records)


@pytest.mark.parametrize(
    "corrupt",
    (
        lambda chunk: chunk.__setitem__("first_row_index", 99),
        lambda chunk: chunk.__setitem__("rows", []),
        lambda chunk: chunk.__setitem__("schema", "wrong"),
    ),
)
def test_invalid_chunk_schema_or_row_integrity_is_rejected(corrupt: Any) -> None:
    writer = _archive_in_memory()
    chunk = next(
        record["data"]
        for record in writer.records
        if record["name"] == WINDOW_ROWS_RECORD_NAME and record["data"]["family"] == "f5_rows"
    )
    corrupt(chunk)

    with pytest.raises(ValueError):
        replay_phase1_evidence_window("pan-rate-100-trial-1", writer.records)


def test_replay_recomputes_metrics_instead_of_using_recorded_verdict() -> None:
    writer = _archive_in_memory(rows_per_chunk=16)
    for record in writer.records:
        if record["name"] == WINDOW_ROWS_RECORD_NAME and record["data"]["family"] == "f5_rows":
            record["data"]["rows"][1]["write_status"] = "write_error"

    replayed = replay_phase1_evidence_window("pan-rate-100-trial-1", writer.records)

    assert replayed.policy_evidence.motion.f5_write_error_count == 1
    assert replayed.policy_evidence.rate.moving_f5_average_rate_hz == 50.0
    assert replayed.complete


def test_replay_preserves_mismatched_owner_and_capture_provenance_facts() -> None:
    build = _complete_build()
    provenance = dict(build.source_provenance)
    provenance["f5"] = replace(
        provenance["f5"],
        owner_end_instance_id="owner-2",
        owner_pinned_for_window=False,
        monotonic_clock_anchor_id="boot-2/monotonic",
        reference_generation=8,
    )
    mismatched = replace(
        build,
        source_provenance=tuple((name, provenance[name]) for name in ("f5", "encoder_0x35", "settle")),
        integrity_gaps=(),
    )
    writer = MemoryWriter()
    archive_phase1_evidence_window(
        writer,
        mismatched,
        window_id="owner-mismatch-window",
        archived_at_monotonic_ns=4_000_000_000,
    )

    replayed = replay_phase1_evidence_window("owner-mismatch-window", writer.records)

    assert replayed.source_provenance == mismatched.source_provenance
    assert replayed.source_provenance[0][1].owner_end_instance_id == "owner-2"
    assert replayed.source_provenance[0][1].owner_pinned_for_window is False
    assert replayed.source_provenance[0][1].monotonic_clock_anchor_id == "boot-2/monotonic"
    assert replayed.source_provenance[0][1].reference_generation == 8
    assert "f5_owner_provenance_unproven_or_changed" in replayed.integrity_gaps
    assert not replayed.complete
