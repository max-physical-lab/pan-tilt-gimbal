from __future__ import annotations

import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[2] / "tools"))

from reports.encoder_log_report import analyze_rows, build_report, main, render_markdown


def _sample(
    node_id: int,
    sequence: int,
    received_ns: int,
    observed_ns: int,
    age_seconds: float,
    *,
    source: str = "poll",
    counts: int | None = None,
) -> dict[str, object]:
    return {
        "node_id": node_id,
        "observed_monotonic_ns": observed_ns,
        "raw_encoder_sample_available": True,
        "raw_encoder_counts_0x35": sequence * 10 if counts is None else counts,
        "raw_encoder_sample_sequence": sequence,
        "raw_encoder_sample_source": source,
        "raw_encoder_received_monotonic_ns": received_ns,
        "raw_encoder_age_seconds": age_seconds,
    }


def test_analyzer_recomputes_observed_rates_age_and_node_sequence_semantics() -> None:
    rows = [
        _sample(1, 1, 1_000_000_000, 1_005_000_000, 0.004),
        _sample(1, 2, 1_020_000_000, 1_045_000_000, 0.020),
        _sample(1, 2, 1_020_000_000, 1_050_000_000, 0.030),
        _sample(1, 4, 1_070_000_000, 1_080_000_000, 0.009, source="auto_return"),
        _sample(1, 3, 1_060_000_000, 1_065_000_000, 0.004),
        _sample(1, 5, -1, -1, 0.002),
        _sample(2, 10, 2_000_000_000, 2_001_000_000, 0.001),
        _sample(2, 12, 2_040_000_000, 2_041_000_000, 0.001),
        {"node_id": 2, "raw_encoder_sample_available": False},
        {
            "node_id": 1,
            "raw_encoder_sample_available": True,
            "raw_encoder_sample_source": "poll",
        },
    ]

    report = analyze_rows(rows, stale_after_ms=22)
    groups = {(item["node_id"], item["source"]): item for item in report["node_source_summaries"]}
    poll = groups[(1, "poll")]
    auto_return = groups[(1, "auto_return")]
    unavailable = groups[(2, None)]

    assert report["input_rows"] == 10
    assert report["valid_sample_rows"] == 8
    assert report["incomplete_rows"] == 1
    assert report["unavailable_rows"] == 1
    assert report["timestamp_invalid_rows"] == 1
    assert poll["valid_sample_rows"] == 5
    assert poll["valid_unique_sequences"] == 4
    assert poll["repeated_observation_rows"] == 1
    assert poll["stale_observation_rows"] == 2
    assert poll["timed_unique_sequence_count"] == 3
    assert poll["missing_receive_timestamp_count"] == 1
    assert poll["missing_timestamp_interval_pair_count"] == 1
    assert poll["archived_observation_rate_hz"] is None
    assert poll["archived_observation_intervals_seconds"]["p50"] == pytest.approx(0.03)
    assert poll["sample_age_saved_seconds"]["count"] == 5
    assert poll["sample_age_recomputed_seconds"]["count"] == 4
    assert unavailable["unavailable_rows"] == 1
    assert auto_return["valid_sample_rows"] == 1
    assert auto_return["archived_observation_rate_hz"] is None

    nodes = {item["node_id"]: item for item in report["node_sequence_summaries"]}
    assert nodes[1]["backwards_sequence_rows"] == 1
    assert nodes[1]["archive_unrecorded_sequence_count"] == 0
    assert nodes[2]["archive_unrecorded_sequence_count"] == 1
    assert nodes[2]["archive_unrecorded_sequence_gaps"] == [
        {"after_sequence": 10, "before_sequence": 12, "unrecorded_count": 1}
    ]
    assert "not the true CAN RX rate" in report["interpretation"]["rate"]


def test_build_report_preserves_physical_line_numbers_and_input_bytes(tmp_path: Path) -> None:
    path = tmp_path / "encoder.jsonl"
    path.write_text(
        json.dumps(_sample(1, 1, 1_000_000_000, 1_001_000_000, 0.001))
        + "\nnot-json\n[]\n"
        + json.dumps(_sample(1, 2, 1_020_000_000, 1_021_000_000, 0.001))
        + "\n",
        encoding="utf-8",
    )
    original = path.read_bytes()

    report = build_report(path, stale_after_ms=100)

    assert path.read_bytes() == original
    assert report["input_rows"] == 4
    assert report["malformed_rows"] == 1
    assert report["non_object_rows"] == 1
    assert [item["line"] for item in report["diagnostics"]] == [2, 3]
    assert "archive-unrecorded" in render_markdown(report)


def test_invalid_stale_threshold_and_incomplete_timestamp_are_not_filled() -> None:
    with pytest.raises(ValueError, match="stale_after_ms"):
        analyze_rows([], stale_after_ms=float("nan"))

    report = analyze_rows(
        [_sample(1, 1, 0, -1, -1.0)],
        stale_after_ms=1,
    )
    group = report["node_source_summaries"][0]
    assert group["timestamp_invalid_rows"] == 1
    assert group["saved_age_invalid_rows"] == 1
    assert group["sample_age_saved_seconds"] is None
    assert group["sample_age_recomputed_seconds"] is None
    assert group["archived_observation_rate_hz"] is None


def test_read_report_handles_empty_archive_without_invented_rate(tmp_path: Path) -> None:
    path = tmp_path / "encoder.jsonl"
    path.write_text("\n", encoding="utf-8")

    report = build_report(path, stale_after_ms=50)

    assert report["input_rows"] == 0
    assert report["valid_sample_rows"] == 0
    assert report["node_source_summaries"] == []
    assert report["node_sequence_summaries"] == []
    assert "No valid sequenced raw samples" in render_markdown(report)


def test_build_report_rejects_0x31_motion_trace_jsonl(tmp_path: Path) -> None:
    path = tmp_path / "encoder-readbacks.jsonl"
    path.write_text(
        json.dumps({"sample_kind": "motion_encoder", "coordinate_counts": 123}) + "\n",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="0x31 motion-trace"):
        build_report(path, stale_after_ms=50)


def test_build_report_rejects_any_sample_kind_without_0x35_marker(tmp_path: Path) -> None:
    path = tmp_path / "settle-feedback.jsonl"
    path.write_text(
        json.dumps({"sample_kind": "settle_feedback", "coordinate_counts": 123}) + "\n",
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="0x31 motion-trace"):
        build_report(path, stale_after_ms=50)


def test_missing_receive_timestamp_does_not_bridge_sample_intervals() -> None:
    report = analyze_rows(
        [
            _sample(1, 100, 1_000_000_000, 1_010_000_000, 0.010),
            _sample(1, 101, -1, 1_020_000_000, 0.010),
            _sample(1, 102, 1_040_000_000, 1_050_000_000, 0.010),
        ],
        stale_after_ms=100,
    )
    group = report["node_source_summaries"][0]

    assert group["valid_unique_sequences"] == 3
    assert group["timed_unique_sequence_count"] == 2
    assert group["missing_receive_timestamp_count"] == 1
    assert group["missing_timestamp_interval_pair_count"] == 2
    assert group["invalid_receive_interval_count"] == 0
    assert group["archived_observation_rate_hz"] is None
    assert group["archived_observation_intervals_seconds"] is None


def test_cli_json_is_deterministic_and_keeps_report_outside_archive(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    path = tmp_path / "encoder.jsonl"
    path.write_text(
        json.dumps(_sample(1, 1, 1_000_000_000, 1_001_000_000, 0.001)) + "\n",
        encoding="utf-8",
    )
    original = path.read_bytes()

    assert main([str(path), "--stale-after-ms", "50", "--format", "json"]) == 0
    first = capsys.readouterr().out
    assert main([str(path), "--stale-after-ms", "50", "--format", "json"]) == 0
    second = capsys.readouterr().out

    assert json.loads(first)["schema"] == "pan-tilt-gimbal.encoder-observation-report.v1"
    assert first == second
    assert path.read_bytes() == original
    assert main([
        str(path),
        "--stale-after-ms",
        "50",
        "--output",
        str(tmp_path / "report.json"),
    ]) == 2
    assert "outside the source directory" in capsys.readouterr().err
