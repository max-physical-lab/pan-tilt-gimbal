"""Collect owner-bound, timestamped status reads for stationary capture admission."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import time
from typing import Any, Mapping, Protocol


class StatusBus(Protocol):
    def read_enable(self, node_id: int, *, timeout: float) -> bool: ...

    def read_speed(self, node_id: int, *, timeout: float, collect_window: float) -> Any: ...


class EncoderFeedback(Protocol):
    def metrics(self) -> Any: ...


@dataclass(frozen=True, slots=True)
class StationaryPreflightProbe:
    axes: dict[str, dict[str, Any]]
    auto_return: dict[str, Any]
    failure_reason: str | None
    failure_code: str | None


def collect_stationary_preflight_probe(
    bus: StatusBus,
    feedback: EncoderFeedback,
    axis_to_node: Mapping[int, int],
    *,
    status_timeout: float,
) -> StationaryPreflightProbe:
    """Read both status fields on every axis and preserve partial failures."""

    axis_state: dict[str, dict[str, Any]] = {}
    for axis, node_id in axis_to_node.items():
        state: dict[str, Any] = {
            "node_id": node_id,
            "can_enabled": None,
            "speed_rpm": None,
            "readbacks": [],
        }
        axis_state[str(axis)] = state
        for field, source, read in (
            ("can_enabled", "bus_session.read_enable", lambda: bus.read_enable(node_id, timeout=status_timeout)),
            (
                "speed_rpm",
                "bus_session.read_speed",
                lambda: int(bus.read_speed(node_id, timeout=status_timeout, collect_window=0.0).rpm),
            ),
        ):
            started_ns = time.monotonic_ns()
            started_utc = datetime.now(timezone.utc).isoformat()
            try:
                value = read()
                error = None
            except Exception as read_error:
                value = None
                error = f"{type(read_error).__name__}: {read_error}"
            finished_ns = time.monotonic_ns()
            finished_utc = datetime.now(timezone.utc).isoformat()
            state[field] = value
            state["readbacks"].append({
                "field": field,
                "value": value,
                "source": source,
                "started_at_utc": started_utc,
                "started_monotonic_ns": started_ns,
                "finished_at_utc": finished_utc,
                "finished_monotonic_ns": finished_ns,
                "error": error,
            })

    failed_axis_read = next(
        (
            axis
            for axis, state in axis_state.items()
            if any(row["error"] is not None for row in state["readbacks"])
        ),
        None,
    )
    unsafe_axis = next(
        (
            axis
            for axis, state in axis_state.items()
            if state["can_enabled"] is not False or state["speed_rpm"] != 0
        ),
        None,
    )

    metrics_started_ns = time.monotonic_ns()
    metrics_started_utc = datetime.now(timezone.utc).isoformat()
    try:
        metrics = feedback.metrics().axes
        metrics_error = None
    except Exception as error:
        metrics = {}
        metrics_error = f"{type(error).__name__}: {error}"
    metrics_finished_ns = time.monotonic_ns()
    metrics_finished_utc = datetime.now(timezone.utc).isoformat()
    auto_return: dict[str, Any] = {}
    missing_metrics_axis: int | None = None
    unknown_metrics_axis: int | None = None
    for axis in axis_to_node:
        metric = metrics.get(axis)
        missing_axis = metric is None
        value = {
            "state": None if metric is None else metric.auto_return_state,
            "uncertain": None if metric is None else metric.auto_return_uncertain,
            "period_ms": None if metric is None else metric.auto_return_period_ms,
        }
        readback_error = metrics_error
        if readback_error is None and missing_axis:
            readback_error = f"axis {axis} missing from Encoder feedback metrics"
            missing_metrics_axis = axis if missing_metrics_axis is None else missing_metrics_axis
        elif readback_error is None and (value["state"] is None or not isinstance(value["uncertain"], bool)):
            missing_fields = [
                field for field in ("state", "uncertain")
                if value[field] is None or (field == "uncertain" and not isinstance(value[field], bool))
            ]
            readback_error = "auto-return status fields unavailable: " + ", ".join(missing_fields)
            unknown_metrics_axis = axis if unknown_metrics_axis is None else unknown_metrics_axis
        auto_return[str(axis)] = value["state"]
        axis_state[str(axis)]["auto_return"] = value
        axis_state[str(axis)]["readbacks"].append({
            "field": "auto_return_status",
            "value": value,
            "source": "owner.encoder_feedback.metrics",
            "started_at_utc": metrics_started_utc,
            "started_monotonic_ns": metrics_started_ns,
            "finished_at_utc": metrics_finished_utc,
            "finished_monotonic_ns": metrics_finished_ns,
            "error": readback_error,
        })

    if failed_axis_read is not None:
        return StationaryPreflightProbe(
            axis_state,
            auto_return,
            f"axis_{failed_axis_read}_status_read_failed",
            "axis_status_read_failed",
        )
    if unsafe_axis is not None:
        return StationaryPreflightProbe(
            axis_state,
            auto_return,
            f"axis_{unsafe_axis}_must_be_disabled_and_stopped",
            "axis_must_be_disabled_and_stopped",
        )
    if metrics_error is not None:
        return StationaryPreflightProbe(
            axis_state,
            auto_return,
            "auto_return_status_read_failed",
            "auto_return_status_read_failed",
        )
    if missing_metrics_axis is not None:
        return StationaryPreflightProbe(
            axis_state,
            auto_return,
            f"axis_{missing_metrics_axis}_auto_return_status_unavailable",
            "auto_return_status_axis_unavailable",
        )
    if unknown_metrics_axis is not None:
        return StationaryPreflightProbe(
            axis_state,
            auto_return,
            f"axis_{unknown_metrics_axis}_auto_return_status_unknown",
            "auto_return_status_unknown",
        )
    if any(
        status["state"] != "disabled"
        or status["uncertain"] is not False
        or status["period_ms"] is not None
        for status in (axis["auto_return"] for axis in axis_state.values())
    ):
        return StationaryPreflightProbe(
            axis_state,
            auto_return,
            "auto_return_not_confirmed_disabled",
            "auto_return_not_confirmed_disabled",
        )
    return StationaryPreflightProbe(axis_state, auto_return, None, None)
