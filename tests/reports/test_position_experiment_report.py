from __future__ import annotations

import hashlib
import json
from pathlib import Path

import pytest

import sys

sys.path.insert(0, str(Path(__file__).parents[2] / "tools"))

from reports.position_experiment_report import build_report, render_markdown


def _write_json(path: Path, value: object) -> None:
    path.write_text(json.dumps(value), encoding="utf-8")


def _write_jsonl(path: Path, values: list[object]) -> None:
    path.write_text("".join(json.dumps(value) + "\n" for value in values), encoding="utf-8")


def _seal(root: Path, names: list[str]) -> None:
    entries = []
    for name in names:
        digest = hashlib.sha256((root / name).read_bytes()).hexdigest()
        entries.append(f"{digest}  ./{name}")
    (root / "SHA256SUMS-FINAL").write_text("\n".join(entries) + "\n", encoding="utf-8")


def _sample(sequence: int, monotonic: float, velocity: float) -> dict[str, object]:
    return {
        "sequence": sequence,
        "monotonic": monotonic,
        "velocity_degrees_per_second": velocity,
        "position_degrees": monotonic,
    }


def _fixture(root: Path) -> None:
    _write_json(
        root / "session-final.json",
        {
            "state": "complete",
            "seed": 1,
            "started_at_utc": "2026-09-30T00:00:00Z",
            "finished_at_utc": "2026-09-30T00:00:10Z",
            "individual_target_pair_count": 1,
            "route_waypoint_count": 1,
        },
    )
    _write_json(root / "plan.json", {"control_profile": {"requested_update_rate_hz": 100}})
    trace_rows = []
    for axis in (1, 2):
        trace_rows.append(
            {
                "axis": axis,
                "label": "random-01-outbound",
                "response": {
                    "samples": [
                        _sample(1, 10.0, 0.1),
                        _sample(2, 10.01, 1.0),
                        _sample(3, 10.02, 0.1),
                        _sample(4, 10.52, 0.0),
                    ]
                },
            }
        )
    _write_jsonl(root / "position-traces.jsonl", trace_rows)
    segment = {
        "event": "motion_settled",
        "label": "random-01-outbound",
        "duration_seconds": 1.5,
        "endpoint_error_degrees": {"1": 0.1, "2": -0.2},
    }
    _write_jsonl(
        root / "segments.jsonl",
        [
            segment,
            {
                "event": "motion_settled",
                "label": "route-return-origin",
                "duration_seconds": 2.0,
                "endpoint_error_degrees": {"1": 0.0, "2": 0.0},
            },
        ],
    )
    _write_jsonl(
        root / "imu-samples.jsonl",
        [
            {
                "received_monotonic": 1.0,
                "sequence_gap": 0,
                "payload": {
                    "sequence": 20,
                    "monotonic": 1.0,
                    "observed_rate_hz": 52.0,
                    "gyro_gap_estimate": 7,
                    "accel_gap_estimate": 0,
                },
            },
            {
                "received_monotonic": 1.02,
                "sequence_gap": 0,
                "payload": {
                    "sequence": 21,
                    "monotonic": 1.02,
                    "observed_rate_hz": 52.0,
                    "gyro_gap_estimate": 7,
                    "accel_gap_estimate": 0,
                },
            },
        ],
    )
    _seal(
        root,
        [
            "session-final.json",
            "plan.json",
            "position-traces.jsonl",
            "segments.jsonl",
            "imu-samples.jsonl",
        ],
    )


def test_report_uses_active_profile_and_cumulative_imu_gap_counter(tmp_path: Path) -> None:
    _fixture(tmp_path)

    report = build_report(tmp_path, "SHA256SUMS-FINAL")

    assert report["integrity"]["verified"] is True
    assert report["position_traces"]["axes"]["1"]["trace_count"] == 1
    assert report["position_traces"]["axes"]["1"]["rate_hz_by_trace"]["mean"] == pytest.approx(100.0)
    assert report["settled_segments"]["random_outbound_and_return"]["segment_count"] == 1
    assert report["imu"]["cumulative_sensor_gap_estimates"] == {"gyro": 7, "accel": 0}
    assert report["imu"]["sensor_sample_interval_ms"]["max"] == pytest.approx(20.0)
    assert "endpoint hold commands" in render_markdown(report)


def test_report_refuses_a_modified_source_file(tmp_path: Path) -> None:
    _fixture(tmp_path)
    with (tmp_path / "position-traces.jsonl").open("a", encoding="utf-8") as output:
        output.write("tampered\n")

    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        build_report(tmp_path, "SHA256SUMS-FINAL")
