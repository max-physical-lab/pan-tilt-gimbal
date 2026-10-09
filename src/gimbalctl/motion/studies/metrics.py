"""Pure recomputation for archived motion-duration-study moves.

This module deliberately accepts decoded records and raw samples. Filesystem
access, archive integrity, and presentation belong to the report adapter.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from typing import Any

from gimbalctl.motion.pointing_geometry import PanTiltPointing, pan_tilt_coordinate_path_length_radians


def unavailable(reason: str) -> dict[str, Any]:
    return {"status": "unavailable", "reason": reason}


def analyze_move(
    move: Mapping[str, Any],
    *,
    start_pose: Mapping[int, float] | None,
    position_samples: Mapping[str, Sequence[Mapping[str, Any]]],
    encoder_samples: Mapping[str, Sequence[Mapping[str, Any]]],
    t_ref_seconds: float | None = None,
) -> dict[str, Any]:
    """Recompute one move's geometry and telemetry metrics from archive rows."""

    destinations = _waypoints(move.get("waypoints"))
    path = _path_metrics(start_pose, destinations)
    plan = move.get("plan")
    plan = plan if isinstance(plan, Mapping) else {}
    planned_duration = _finite_number(plan.get("duration_seconds"))
    if planned_duration is None:
        planned_duration = _finite_number(move.get("duration_seconds"))

    path["planned_duration_seconds"] = (
        {"status": "available", "value": planned_duration, "source": "recorded_move_plan"}
        if planned_duration is not None
        else unavailable("archive has no finite planned duration")
    )
    path["t_ref"] = _t_ref_metrics(path, plan, planned_duration, t_ref_seconds)

    endpoint_monotonic = _endpoint_monotonic(move)
    endpoint_result = move.get("endpoint")
    endpoint_axes = endpoint_result.get("axes", {}) if isinstance(endpoint_result, Mapping) else {}
    motion_start = _finite_number(move.get("motion_started_monotonic"))
    axes: dict[str, Any] = {}
    for axis in ("1", "2"):
        positions = position_samples.get(axis, ())
        encoders = encoder_samples.get(axis, ())
        target = destinations[-1].get(int(axis)) if destinations else None
        axes[axis] = {
            "position_commands": _command_metrics(positions),
            "encoder": _encoder_metrics(
                encoders,
                target_degrees=target,
                endpoint_monotonic=endpoint_monotonic,
                motion_start_monotonic=motion_start,
            ),
            "recorded_settle_snapshot": _settle_snapshot(endpoint_axes, axis),
        }

    settle_elapsed = None
    if motion_start is not None and endpoint_monotonic is not None:
        settle_elapsed = endpoint_monotonic - motion_start
        if settle_elapsed < 0:
            settle_elapsed = None

    return {
        "move_index": move.get("move_index"),
        "path": path,
        "elapsed_to_encoder_settle_seconds": (
            {
                "status": "available",
                "value": settle_elapsed,
                "source": "recorded_motion_start_and_endpoint_monotonic",
            }
            if settle_elapsed is not None
            else unavailable("archive is missing compatible monotonic motion-start or endpoint timestamps")
        ),
        "axes": axes,
    }


def _path_metrics(
    start_pose: Mapping[int, float] | None,
    destinations: Sequence[Mapping[int, float]],
) -> dict[str, Any]:
    if start_pose is None:
        return {
            "length_radians": unavailable("captured-reference start pose is unavailable"),
            "coordinate_model": "captured_reference_unwrapped_pan_tilt",
            "destinations": list(destinations),
        }
    if not destinations:
        return {
            "length_radians": unavailable("archive has no valid move waypoints"),
            "coordinate_model": "captured_reference_unwrapped_pan_tilt",
            "destinations": [],
        }
    points = [
        PanTiltPointing(float(start_pose[1]), float(start_pose[2])),
        *(PanTiltPointing(float(point[1]), float(point[2])) for point in destinations),
    ]
    try:
        length = pan_tilt_coordinate_path_length_radians(points)
    except (OverflowError, ValueError) as exc:
        return {
            "length_radians": unavailable(f"path geometry could not be recomputed: {exc}"),
            "coordinate_model": "captured_reference_unwrapped_pan_tilt",
            "destinations": list(destinations),
        }
    return {
        "length_radians": {
            "status": "available",
            "value": length,
            "source": "archived_waypoints_and_captured_reference_origin",
        },
        "coordinate_model": "captured_reference_unwrapped_pan_tilt",
        "destinations": list(destinations),
    }


def _t_ref_metrics(
    path: Mapping[str, Any],
    plan: Mapping[str, Any],
    planned_duration: float | None,
    session_t_ref_seconds: float | None,
) -> dict[str, Any]:
    scaling = plan.get("time_scaling")
    scaling = scaling if isinstance(scaling, Mapping) else {}
    recorded = _finite_number(scaling.get("t_ref_seconds"))
    if recorded is None:
        recorded = session_t_ref_seconds
    if recorded is not None:
        return {
            "status": "available",
            "value_seconds": recorded,
            "kind": "recorded_t_ref",
            "source": "move_plan_time_scaling" if scaling.get("t_ref_seconds") is not None else "session_metadata",
        }

    length_record = path.get("length_radians")
    length = length_record.get("value") if isinstance(length_record, Mapping) else None
    length = _finite_number(length)
    if length is None:
        return unavailable("T_ref cannot be scaled because path angular length is unavailable")
    if length <= 0.0:
        return unavailable("T_ref is undefined for a zero-length path")
    if planned_duration is None or planned_duration <= 0.0:
        return unavailable("archive has no positive recorded planner duration to scale")
    value = planned_duration * math.pi / length
    if not math.isfinite(value):
        return unavailable("equivalent T_ref is outside the finite numeric range")
    return {
        "status": "available",
        "value_seconds": value,
        "kind": "derived_scale_equivalent",
        "source": "recorded_planner_duration_times_pi_over_path_length",
        "warning": "This is an equivalent scale derived from the recorded duration, not a recorded operator T_ref input.",
    }


def _command_metrics(samples: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
    active_sample_count = 0
    timestamps: list[float] = []
    write_durations_ms: list[float] = []
    for row in samples:
        if row.get("hold") is True or row.get("status") not in (None, "ok"):
            continue
        timestamp = _finite_number(row.get("monotonic"))
        if timestamp is not None:
            active_sample_count += 1
            write_duration = _finite_number(row.get("can_write_duration_ms"))
            if write_duration is not None and write_duration >= 0.0:
                write_durations_ms.append(write_duration)
            # Match the runtime's measurement rule: retain sample order and
            # count only strictly increasing monotonic timestamps.
            if not timestamps or timestamp > timestamps[-1]:
                timestamps.append(timestamp)
    intervals = [
        second - first
        for first, second in zip(timestamps, timestamps[1:])
        if second > first
    ]
    span = timestamps[-1] - timestamps[0] if len(timestamps) >= 2 else None
    rate = (len(timestamps) - 1) / span if span is not None and span > 0 else None
    return {
        "sample_count": active_sample_count,
        "timed_sample_count": len(timestamps),
        "stream_span_seconds": (
            {"status": "available", "value": span, "source": "raw_position_command_monotonic"}
            if span is not None
            else unavailable("fewer than two valid non-hold position-command timestamps")
        ),
        "measured_rate_hz": (
            {"status": "available", "value": rate, "source": "raw_position_command_monotonic"}
            if rate is not None
            else unavailable("fewer than two distinct valid non-hold position-command timestamps")
        ),
        "interval_seconds": _distribution(intervals),
        "can_write_duration_ms": _distribution(write_durations_ms),
    }


def _encoder_metrics(
    samples: Sequence[Mapping[str, Any]],
    *,
    target_degrees: float | None,
    endpoint_monotonic: float | None,
    motion_start_monotonic: float | None,
) -> dict[str, Any]:
    valid = [
        row
        for row in samples
        if row.get("sample_kind") == "motion_encoder"
        and row.get("status", "ok") == "ok"
        and _finite_number(row.get("monotonic")) is not None
    ]
    valid.sort(key=lambda row: float(row["monotonic"]))
    interval_samples = [
        row
        for row in valid
        if (motion_start_monotonic is None or float(row["monotonic"]) >= motion_start_monotonic)
        and (endpoint_monotonic is None or float(row["monotonic"]) <= endpoint_monotonic)
    ]
    tracking_errors = []
    for row in interval_samples:
        value, source = _tracking_error(row)
        if value is not None:
            tracking_errors.append((abs(value), source))

    endpoint_sample = next(
        (
            row
            for row in reversed(valid)
            if endpoint_monotonic is None or float(row["monotonic"]) <= endpoint_monotonic
            if motion_start_monotonic is None or float(row["monotonic"]) >= motion_start_monotonic
        ),
        None,
    )
    actual = (
        _finite_number(endpoint_sample.get("relative_position_degrees"))
        if endpoint_sample is not None
        else None
    )
    endpoint_error = None
    endpoint_sample_target = (
        _finite_number(endpoint_sample.get("planned_position_degrees"))
        if endpoint_sample is not None
        else None
    )
    if endpoint_sample_target is None and endpoint_sample is not None:
        endpoint_sample_target = _finite_number(endpoint_sample.get("target_degrees"))
    if (
        target_degrees is not None
        and actual is not None
        and endpoint_sample_target is not None
        and math.isclose(endpoint_sample_target, target_degrees, abs_tol=1e-5)
    ):
        endpoint_error = target_degrees - actual

    endpoint = (
        {
            "status": "available",
            "target_degrees": target_degrees,
            "actual_relative_position_degrees": actual,
            "error_degrees": endpoint_error,
            "sample_monotonic": float(endpoint_sample["monotonic"]),
            "source": "raw_motion_encoder_trace",
        }
        if endpoint_sample is not None and endpoint_error is not None
        else unavailable("raw trace has no compatible final Encoder position/error sample")
    )
    return {
        "sample_count": len(valid),
        "endpoint": endpoint,
        "peak_abs_tracking_error_degrees": (
            {
                "status": "available",
                "value": max(value for value, _source in tracking_errors),
                "source": (
                    "recomputed_planned_position_minus_encoder_position"
                    if all(source == "recomputed_from_positions" for _value, source in tracking_errors)
                    else "raw_encoder_trace_tracking_error"
                ),
            }
            if tracking_errors
            else unavailable("raw trace has no valid motion tracking-error samples in the move interval")
        ),
    }


def _settle_snapshot(endpoint_axes: Any, axis: str) -> dict[str, Any]:
    item = endpoint_axes.get(axis) if isinstance(endpoint_axes, Mapping) else None
    if not isinstance(item, Mapping):
        return unavailable("archive has no settle endpoint snapshot for this axis")
    error = _finite_number(item.get("tracking_error_degrees"))
    if error is None:
        return unavailable("settle endpoint snapshot has no finite Encoder tracking error")
    return {
        "status": "available",
        "tracking_error_degrees": error,
        "tracking_speed_degrees_per_second": _finite_number(item.get("tracking_speed_degrees_per_second")),
        "stationary_feedback_samples": item.get("stationary_feedback_samples"),
        "source": "recorded_endpoint_snapshot_not_raw_encoder_trace",
    }


def _endpoint_monotonic(move: Mapping[str, Any]) -> float | None:
    endpoint = move.get("endpoint")
    if not isinstance(endpoint, Mapping):
        return None
    return _finite_number(endpoint.get("monotonic"))


def _tracking_error(row: Mapping[str, Any]) -> tuple[float | None, str | None]:
    planned = _finite_number(row.get("planned_position_degrees"))
    actual = _finite_number(row.get("relative_position_degrees"))
    if planned is not None and actual is not None:
        return planned - actual, "recomputed_from_positions"
    recorded = _finite_number(row.get("tracking_error_degrees"))
    return (recorded, "archived_tracking_error") if recorded is not None else (None, None)


def _waypoints(value: Any) -> list[dict[int, float]]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        return []
    points = []
    for row in value:
        if not isinstance(row, Mapping):
            return []
        pan = _finite_number(row.get(1, row.get("1")))
        tilt = _finite_number(row.get(2, row.get("2")))
        if pan is None or tilt is None:
            return []
        points.append({1: pan, 2: tilt})
    return points


def _distribution(values: Sequence[float]) -> dict[str, Any]:
    if not values:
        return unavailable("no positive intervals between valid position-command samples")
    ordered = sorted(values)

    def nearest_rank(fraction: float) -> float:
        return ordered[max(0, min(len(ordered) - 1, math.ceil(len(ordered) * fraction) - 1))]

    return {
        "status": "available",
        "count": len(ordered),
        "min": ordered[0],
        "mean": math.fsum(ordered) / len(ordered),
        "p50": nearest_rank(0.50),
        "p95": nearest_rank(0.95),
        "p99": nearest_rank(0.99),
        "max": ordered[-1],
    }


def _finite_number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError("numeric value exceeds the supported floating-point range") from exc
    return result if math.isfinite(result) else None
