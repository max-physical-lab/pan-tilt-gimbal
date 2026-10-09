"""Verify and summarize a saved Pan-Tilt position experiment directory.

The tool is read-only with respect to its input directory. It checks the
experiment's SHA-256 manifest before parsing traces and emits compact Markdown
or JSON suitable for a research report.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def verify_manifest(root: Path, manifest_name: str) -> dict[str, Any]:
    manifest = (root / manifest_name).resolve()
    if not manifest.is_file() or root.resolve() not in manifest.parents:
        raise ValueError(f"checksum manifest is missing or outside input directory: {manifest_name}")
    entries = []
    errors = []
    for line_number, raw_line in enumerate(manifest.read_text(encoding="utf-8").splitlines(), 1):
        if not raw_line.strip() or raw_line.startswith("#"):
            continue
        if "  " not in raw_line:
            errors.append(f"manifest line {line_number} has an invalid format")
            continue
        expected, relative_name = raw_line.split("  ", 1)
        relative_name = relative_name.removeprefix("*")
        candidate = (root / relative_name).resolve()
        if len(expected) != 64 or any(character not in "0123456789abcdefABCDEF" for character in expected):
            errors.append(f"manifest line {line_number} has an invalid SHA-256 digest")
            continue
        if root.resolve() not in candidate.parents or not candidate.is_file():
            errors.append(f"manifest input is missing or outside directory: {relative_name}")
            continue
        actual = _sha256_file(candidate)
        if actual.lower() != expected.lower():
            errors.append(f"SHA-256 mismatch: {relative_name}")
        entries.append(relative_name)
    if errors:
        raise ValueError("checksum verification failed: " + "; ".join(errors))
    if not entries:
        raise ValueError("checksum manifest contains no files")
    return {"manifest": manifest_name, "verified_file_count": len(entries), "verified": True}


def read_json(path: Path) -> Any:
    with path.open(encoding="utf-8") as source:
        return json.load(source)


def read_jsonl(path: Path):
    with path.open(encoding="utf-8") as source:
        for line_number, raw_line in enumerate(source, 1):
            if not raw_line.strip():
                continue
            try:
                yield json.loads(raw_line)
            except json.JSONDecodeError as error:
                raise ValueError(f"invalid JSON at {path.name}:{line_number}: {error}") from error


def percentile(values: list[float], quantile: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    location = (len(ordered) - 1) * quantile
    low = math.floor(location)
    high = math.ceil(location)
    if low == high:
        return ordered[low]
    return ordered[low] + (ordered[high] - ordered[low]) * (location - low)


def describe(values: list[float]) -> dict[str, float | int] | None:
    if not values:
        return None
    return {
        "count": len(values),
        "min": min(values),
        "mean": statistics.fmean(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "p99": percentile(values, 0.99),
        "max": max(values),
    }


def analyze_traces(root: Path) -> dict[str, Any]:
    grouped: dict[tuple[int, str], dict[int, dict[str, Any]]] = defaultdict(dict)
    conflicting_samples: list[str] = []
    for row in read_jsonl(root / "position-traces.jsonl"):
        axis = row.get("axis")
        label = row.get("label")
        response = row.get("response") or {}
        if axis not in (1, 2) or not isinstance(label, str):
            continue
        group_key = (axis, label)
        samples = response.get("samples") or []
        for sample in samples:
            sequence = sample.get("sequence")
            if not isinstance(sequence, int):
                continue
            prior = grouped[group_key].get(sequence)
            if prior is not None and prior != sample:
                conflicting_samples.append(f"axis {axis} {label} seq {sequence}")
            grouped[group_key][sequence] = sample

    per_axis: dict[str, Any] = {}
    for axis in (1, 2):
        rates = []
        p95_intervals = []
        trace_max_intervals = []
        total_samples = 0
        contiguous_traces = 0
        trace_summaries = []
        for (trace_axis, label), by_sequence in sorted(grouped.items(), key=lambda item: item[0][1]):
            if trace_axis != axis:
                continue
            samples = [by_sequence[key] for key in sorted(by_sequence)]
            if len(samples) < 2:
                continue
            sequences = [sample["sequence"] for sample in samples]
            contiguous = sequences[-1] - sequences[0] + 1 == len(sequences)
            contiguous_traces += int(contiguous)
            active = [
                sample
                for sample in samples
                if any(
                    isinstance(sample.get(field), (int, float))
                    and abs(float(sample[field])) > threshold
                    for field, threshold in (
                        ("velocity_degrees_per_second", 0.02),
                        ("acceleration_degrees_per_second_squared", 0.05),
                        ("jerk_degrees_per_second_cubed", 0.5),
                    )
                )
            ]
            monotonic = [float(sample["monotonic"]) for sample in active]
            intervals_ms = [
                (second - first) * 1000.0
                for first, second in zip(monotonic, monotonic[1:])
                if second > first
            ]
            if not intervals_ms:
                continue
            rate_hz = (len(monotonic) - 1) / (monotonic[-1] - monotonic[0])
            trace_rate_p95 = (
                statistics.quantiles(intervals_ms, n=20)[18]
                if len(intervals_ms) >= 2
                else intervals_ms[0]
            )
            rates.append(rate_hz)
            p95_intervals.append(float(trace_rate_p95))
            trace_max_intervals.append(max(intervals_ms))
            total_samples += len(samples)
            trace_summaries.append(
                {
                    "label": label,
                    "sample_count": len(samples),
                    "active_profile_sample_count": len(active),
                    "sequence_first": sequences[0],
                    "sequence_last": sequences[-1],
                    "sequence_contiguous": contiguous,
                    "rate_hz": rate_hz,
                    "interval_ms": describe(intervals_ms),
                }
            )
        per_axis[str(axis)] = {
            "trace_count": len(trace_summaries),
            "total_deduplicated_samples": total_samples,
            "sequence_contiguous_trace_count": contiguous_traces,
            "rate_hz_by_trace": describe(rates),
            "per_trace_p95_interval_ms": describe(p95_intervals),
            "per_trace_max_interval_ms": describe(trace_max_intervals),
            "traces": trace_summaries,
        }
    return {
        "axes": per_axis,
        "conflicting_duplicate_samples": conflicting_samples,
    }


def analyze_segments(root: Path) -> dict[str, Any]:
    settled = [
        row
        for row in read_jsonl(root / "segments.jsonl")
        if row.get("event") == "motion_settled"
    ]
    random_segments = [row for row in settled if str(row.get("label", "")).startswith("random-")]
    route_segments = [
        row
        for row in settled
        if str(row.get("label", "")).startswith("route-")
    ]

    def category_summary(rows: list[dict[str, Any]]) -> dict[str, Any]:
        errors = {"1": [], "2": []}
        for row in rows:
            for axis in (1, 2):
                error = (row.get("endpoint_error_degrees") or {}).get(str(axis))
                if isinstance(error, (int, float)):
                    errors[str(axis)].append(abs(float(error)))
        return {
            "segment_count": len(rows),
            "labels": [row.get("label") for row in rows],
            "settle_duration_sum_seconds": sum(
                float(row.get("duration_seconds") or 0.0) for row in rows
            ),
            "max_abs_endpoint_error_degrees_by_axis": {
                axis: max(values) if values else None for axis, values in errors.items()
            },
        }

    return {
        "settled_event_count": len(settled),
        "random_outbound_and_return": category_summary(random_segments),
        "route_waypoints_and_return": category_summary(route_segments),
        "other_settled_events": [
            row.get("label")
            for row in settled
            if row not in random_segments and row not in route_segments
        ],
    }


def analyze_imu(root: Path) -> dict[str, Any]:
    count = 0
    observed_rates = []
    host_arrival_seconds = []
    sensor_sample_seconds = []
    source_sequences = []
    source_gaps = 0
    sensor_gap_estimates = {"gyro": 0, "accel": 0}
    for row in read_jsonl(root / "imu-samples.jsonl"):
        payload = row.get("payload") or {}
        count += 1
        rate = payload.get("observed_rate_hz")
        if isinstance(rate, (int, float)) and math.isfinite(float(rate)):
            observed_rates.append(float(rate))
        arrival = row.get("received_monotonic")
        if isinstance(arrival, (int, float)):
            host_arrival_seconds.append(float(arrival))
        sensor_sample = payload.get("monotonic")
        if isinstance(sensor_sample, (int, float)):
            sensor_sample_seconds.append(float(sensor_sample))
        sequence = payload.get("sequence")
        if isinstance(sequence, int):
            source_sequences.append(sequence)
            sensor_gap_estimates["gyro"] = max(
                sensor_gap_estimates["gyro"], int(payload.get("gyro_gap_estimate") or 0)
            )
            sensor_gap_estimates["accel"] = max(
                sensor_gap_estimates["accel"], int(payload.get("accel_gap_estimate") or 0)
            )
        source_gaps += int(row.get("sequence_gap") or 0)
    intervals_ms = [
        (second - first) * 1000.0
        for first, second in zip(host_arrival_seconds, host_arrival_seconds[1:])
        if second > first
    ]
    sensor_intervals_ms = [
        (second - first) * 1000.0
        for first, second in zip(sensor_sample_seconds, sensor_sample_seconds[1:])
        if second > first
    ]
    return {
        "sample_count": count,
        "source_sequence_first": min(source_sequences) if source_sequences else None,
        "source_sequence_last": max(source_sequences) if source_sequences else None,
        "source_sequence_gaps_reported": source_gaps,
        "cumulative_sensor_gap_estimates": sensor_gap_estimates,
        "sensor_reported_rate_hz": describe(observed_rates),
        "host_arrival_interval_ms": describe(intervals_ms),
        "sensor_sample_interval_ms": describe(sensor_intervals_ms),
    }


def build_report(root: Path, manifest_name: str) -> dict[str, Any]:
    integrity = verify_manifest(root, manifest_name)
    final = read_json(root / "session-final.json")
    plan = read_json(root / "plan.json")
    start = final.get("started_at_utc")
    finish = final.get("finished_at_utc")
    return {
        "schema": "gimbal-position-experiment-reanalysis.v1",
        "source_directory": root.name,
        "integrity": integrity,
        "session": {
            "state": final.get("state"),
            "seed": final.get("seed"),
            "started_at_utc": start,
            "finished_at_utc": finish,
            "random_target_pairs": final.get("individual_target_pair_count"),
            "route_waypoints": final.get("route_waypoint_count"),
            "source_commit": final.get("source_commit"),
            "control_release_id": final.get("control_release_id"),
            "panel_release_id": final.get("panel_release_id"),
        },
        "plan": plan.get("control_profile", {}),
        "settled_segments": analyze_segments(root),
        "position_traces": analyze_traces(root),
        "imu": analyze_imu(root),
        "evidence_limits": [
            "Position trace samples are Pi-planned F5 setpoints, not encoder motion samples.",
            "Endpoint encoder readings establish final position only; they do not provide continuous velocity or acceleration measurements.",
            "This source set contains no microphone or high-frequency vibration measurement.",
            "The source path stops and waits for encoder settling at each listed route waypoint.",
        ],
    }


def render_markdown(report: dict[str, Any]) -> str:
    session = report["session"]
    lines = [
        f"# Position experiment reanalysis: {session.get('seed')}",
        "",
        f"- Source: `{report['source_directory']}`; checksum verification: `{report['integrity']['verified_file_count']}` files passed.",
        f"- Session: `{session.get('state')}`, seed `{session.get('seed')}`, {session.get('started_at_utc')} to {session.get('finished_at_utc')} UTC.",
        f"- Requested profile: {report['plan'].get('requested_update_rate_hz')} Hz, cap {report['plan'].get('max_velocity_degrees_per_second')}°/s, acceleration {report['plan'].get('max_acceleration_degrees_per_second_squared')}°/s², jerk {report['plan'].get('max_jerk_degrees_per_second_cubed')}°/s³.",
        "",
        "## Position command timing",
        "",
        "Rates below are recomputed from unique sequence numbers and the Pi monotonic timestamp on each F5 setpoint. To exclude endpoint hold commands, the report uses the same active-profile thresholds as the original runner: |velocity| > 0.02°/s, |acceleration| > 0.05°/s², or |jerk| > 0.5°/s³. The interval p95 summary is the distribution across per-segment p95 values.",
        "",
        "| Axis | Segments | Sampled rate min / mean / max (Hz) | Segment p95 interval min / mean / max (ms) | Largest adjacent interval (ms) | Sequence continuity |",
        "|---|---:|---:|---:|---:|---|",
    ]
    for axis in ("1", "2"):
        metrics = report["position_traces"]["axes"][axis]
        rate = metrics["rate_hz_by_trace"] or {}
        p95 = metrics["per_trace_p95_interval_ms"] or {}
        max_interval = metrics["per_trace_max_interval_ms"] or {}
        lines.append(
            f"| {'Pan' if axis == '1' else 'Tilt'} | {metrics['trace_count']} | "
            f"{rate.get('min', 0):.3f} / {rate.get('mean', 0):.3f} / {rate.get('max', 0):.3f} | "
            f"{p95.get('min', 0):.3f} / {p95.get('mean', 0):.3f} / {p95.get('max', 0):.3f} | "
            f"{max_interval.get('max', 0):.3f} | "
            f"{metrics['sequence_contiguous_trace_count']}/{metrics['trace_count']} traces contiguous |"
        )
    segments = report["settled_segments"]
    randoms = segments["random_outbound_and_return"]
    routes = segments["route_waypoints_and_return"]
    imu = report["imu"]
    rates = imu["sensor_reported_rate_hz"] or {}
    host_intervals = imu["host_arrival_interval_ms"] or {}
    sensor_intervals = imu["sensor_sample_interval_ms"] or {}
    lines.extend(
        [
            "",
            "## Segments and feedback",
            "",
            f"- Random outbound/return: {randoms['segment_count']} settled segments, {randoms['settle_duration_sum_seconds']:.1f} seconds summed; largest endpoint errors Pan {randoms['max_abs_endpoint_error_degrees_by_axis']['1']:.4f}°, Tilt {randoms['max_abs_endpoint_error_degrees_by_axis']['2']:.4f}°.",
            f"- Waypoint route plus return: {routes['segment_count']} settled segments, {routes['settle_duration_sum_seconds']:.1f} seconds summed; largest endpoint errors Pan {routes['max_abs_endpoint_error_degrees_by_axis']['1']:.4f}°, Tilt {routes['max_abs_endpoint_error_degrees_by_axis']['2']:.4f}°.",
            f"- IMU stream: {imu['sample_count']} samples; reported rate mean {rates.get('mean', 0):.2f} Hz; SSE sequence gaps {imu['source_sequence_gaps_reported']}; maximum SSE receive gap {host_intervals.get('max', 0):.1f} ms; maximum sensor timestamp gap {sensor_intervals.get('max', 0):.1f} ms; cumulative timing-based gap estimate gyro {imu['cumulative_sensor_gap_estimates']['gyro']}, accel {imu['cumulative_sensor_gap_estimates']['accel']}.",
            "- The route data waits for measured settling after each waypoint; it cannot establish uninterrupted waypoint traversal.",
            "- F5 trace is commanded trajectory data. Encoder samples establish final position only, so the source does not establish continuous mechanical speed/acceleration tracking.",
            "- No microphone or high-rate vibration sensor is present in this source set.",
            "",
        ]
    )
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment_dir", type=Path)
    parser.add_argument("--manifest", default="SHA256SUMS-FINAL")
    parser.add_argument("--format", choices=("markdown", "json"), default="markdown")
    parser.add_argument("--output", type=Path, help="write the report to a separate output path")
    args = parser.parse_args(argv)
    root = args.experiment_dir.resolve()
    if not root.is_dir():
        parser.error(f"experiment directory does not exist: {root}")
    try:
        report = build_report(root, args.manifest)
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    rendered = (
        render_markdown(report)
        if args.format == "markdown"
        else json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True)
    )
    if args.output:
        output = args.output.resolve()
        if output == root or root in output.parents:
            print("error: output must be outside the immutable experiment input directory", file=sys.stderr)
            return 2
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(rendered + "\n", encoding="utf-8")
    else:
        print(rendered)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
