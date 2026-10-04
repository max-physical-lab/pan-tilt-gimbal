"""Typed, immutable evidence for a rejected stationary-capture preflight.

These records are intentionally separate from complete capture archives: a
preflight refusal has no Encoder stream and must not masquerade as a session.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import hashlib
import json
import os
import time
from copy import deepcopy
from pathlib import Path
from typing import Any, Mapping


class PreflightFailureCode(StrEnum):
    """Stable machine-readable reasons for refusing an auto-return capture."""

    REJECTED = "preflight_rejected"
    CALLBACK_FAILED = "preflight_callback_failed"
    MOTOR_POWER_OFF = "motor_power_gpio17_is_off"
    MOTION_ACTIVE = "planned_motion_or_reference_is_active"
    SPEED_LEASE_ACTIVE = "speed_control_lease_is_active"
    EXPERIMENT_ACTIVE = "another_experiment_owns_can"
    CAN_CHANNEL_BUSY = "can_control_channel_busy"
    OWNER_NOT_RUNNING = "existing_can_owner_not_running"
    OWNER_CHANGED = "can_owner_changed_during_preflight"
    AXES_UNAVAILABLE = "encoder_feedback_axes_unavailable"
    AXES_MISMATCH = "preflight_axes_do_not_match_encoder_feedback"
    AXIS_READBACK_FAILED = "axis_status_read_failed"
    AXIS_NOT_SAFE = "axis_must_be_disabled_and_stopped"
    AUTO_RETURN_STATUS_FAILED = "auto_return_status_read_failed"
    AUTO_RETURN_STATUS_UNAVAILABLE = "auto_return_status_axis_unavailable"
    AUTO_RETURN_STATUS_UNKNOWN = "auto_return_status_unknown"
    AUTO_RETURN_NOT_DISABLED = "auto_return_not_confirmed_disabled"


class AutoReturnPreflightError(RuntimeError):
    """Typed start refusal carrying stable evidence while preserving its message."""

    def __init__(self, *, legacy_message: str, evidence: "PreflightFailureEvidence") -> None:
        super().__init__(legacy_message)
        self.legacy_message = legacy_message
        self.error_code = evidence.reason_code.value
        self.preflight_failure = evidence.as_dict()


@dataclass(frozen=True, slots=True)
class PreflightReadbackEvidence:
    """One owner-bound read and its source/time provenance, including failures."""

    field: str
    value: Any
    source: str
    started_at_utc: str
    started_monotonic_ns: int
    finished_at_utc: str
    finished_monotonic_ns: int
    error: str | None = None

    def as_dict(self) -> dict[str, Any]:
        return {
            "field": self.field,
            "value": deepcopy(self.value),
            "source": self.source,
            "started_at_utc": self.started_at_utc,
            "started_monotonic_ns": self.started_monotonic_ns,
            "finished_at_utc": self.finished_at_utc,
            "finished_monotonic_ns": self.finished_monotonic_ns,
            "error": self.error,
        }


@dataclass(frozen=True, slots=True)
class PreflightAxisReadback:
    """Status values supplied by the owner-bound preflight callback."""

    axis: int
    node_id: int | None
    can_enabled: bool | None
    speed_rpm: int | None
    auto_return_state: str | None
    auto_return_uncertain: bool | None
    auto_return_period_ms: int | None
    readbacks: tuple[PreflightReadbackEvidence, ...]
    failed_conditions: tuple[str, ...]

    def as_dict(self) -> dict[str, Any]:
        return {
            "axis": self.axis,
            "node_id": self.node_id,
            "can_enabled": self.can_enabled,
            "speed_rpm": self.speed_rpm,
            "auto_return_state": self.auto_return_state,
            "auto_return_uncertain": self.auto_return_uncertain,
            "auto_return_period_ms": self.auto_return_period_ms,
            "readbacks": [readback.as_dict() for readback in self.readbacks],
            "failed_conditions": list(self.failed_conditions),
        }


@dataclass(frozen=True, slots=True)
class PreflightFailureEvidence:
    reason_code: PreflightFailureCode
    reason: str
    observation_started_at_utc: str
    observation_started_monotonic_ns: int
    observation_finished_monotonic_ns: int
    axes: tuple[PreflightAxisReadback, ...]
    raw_axes: Mapping[str, Any]
    evidence_path: str | None = None
    evidence_sha256: str | None = None
    evidence_error: str | None = None

    def as_dict(self) -> dict[str, Any]:
        return {
            "event_name": "auto_return_capture_preflight_failed",
            "schema": "auto-return-capture-preflight-failure.v2",
            "reason_code": self.reason_code.value,
            "reason": self.reason,
            "observation_started_at_utc": self.observation_started_at_utc,
            "observation_started_monotonic_ns": self.observation_started_monotonic_ns,
            "observation_finished_monotonic_ns": self.observation_finished_monotonic_ns,
            "axes": [axis.as_dict() for axis in self.axes],
            "raw_axes": deepcopy(dict(self.raw_axes)),
            "evidence_path": self.evidence_path,
            "evidence_sha256": self.evidence_sha256,
            "evidence_error": self.evidence_error,
        }


def record_preflight_failure(
    *,
    archive_root: Path,
    session_id: str,
    reason: str,
    reason_code: PreflightFailureCode = PreflightFailureCode.REJECTED,
    raw_axes: Any,
    observation_started_monotonic_ns: int,
    observation_started_at_utc: str,
    observation_finished_monotonic_ns: int | None = None,
) -> PreflightFailureEvidence:
    """Build and create an immutable standalone record without touching CAN."""

    finished_ns = time.monotonic_ns() if observation_finished_monotonic_ns is None else observation_finished_monotonic_ns
    if not isinstance(reason_code, PreflightFailureCode):
        raise TypeError("reason_code must be a PreflightFailureCode")
    copied_axes = deepcopy(dict(raw_axes)) if isinstance(raw_axes, Mapping) else {}
    evidence = PreflightFailureEvidence(
        reason_code=reason_code,
        reason=reason,
        observation_started_at_utc=observation_started_at_utc,
        observation_started_monotonic_ns=observation_started_monotonic_ns,
        observation_finished_monotonic_ns=finished_ns,
        axes=_typed_axes(copied_axes),
        raw_axes=copied_axes,
    )
    try:
        path, digest = _write_immutable_record(archive_root, session_id, evidence)
    except Exception as error:
        return PreflightFailureEvidence(
            reason_code=evidence.reason_code,
            reason=evidence.reason,
            observation_started_at_utc=evidence.observation_started_at_utc,
            observation_started_monotonic_ns=evidence.observation_started_monotonic_ns,
            observation_finished_monotonic_ns=evidence.observation_finished_monotonic_ns,
            axes=evidence.axes,
            raw_axes=evidence.raw_axes,
            evidence_error=f"{type(error).__name__}: {error}",
        )
    return PreflightFailureEvidence(
        reason_code=evidence.reason_code,
        reason=evidence.reason,
        observation_started_at_utc=evidence.observation_started_at_utc,
        observation_started_monotonic_ns=evidence.observation_started_monotonic_ns,
        observation_finished_monotonic_ns=evidence.observation_finished_monotonic_ns,
        axes=evidence.axes,
        raw_axes=evidence.raw_axes,
        evidence_path=path,
        evidence_sha256=digest,
    )


def _typed_axes(raw_axes: Mapping[str, Any]) -> tuple[PreflightAxisReadback, ...]:
    axes: list[PreflightAxisReadback] = []
    for raw_axis, raw_value in raw_axes.items():
        if not isinstance(raw_value, Mapping):
            continue
        try:
            axis = int(raw_axis)
        except (TypeError, ValueError):
            continue
        enabled = raw_value.get("can_enabled")
        speed = raw_value.get("speed_rpm")
        node_id = raw_value.get("node_id")
        auto_return = raw_value.get("auto_return")
        if not isinstance(auto_return, Mapping):
            auto_return = {}
        auto_return_recheck = raw_value.get("auto_return_recheck")
        if isinstance(auto_return_recheck, Mapping):
            auto_return = auto_return_recheck
        readback_rows = raw_value.get("readbacks")
        readbacks = tuple(
            PreflightReadbackEvidence(
                field=str(row.get("field", "unknown")),
                value=deepcopy(row.get("value")),
                source=str(row.get("source", "unknown")),
                started_at_utc=str(row.get("started_at_utc", "")),
                started_monotonic_ns=_integer_or_zero(row.get("started_monotonic_ns")),
                finished_at_utc=str(row.get("finished_at_utc", "")),
                finished_monotonic_ns=_integer_or_zero(row.get("finished_monotonic_ns")),
                error=None if row.get("error") is None else str(row.get("error")),
            )
            for row in readback_rows
            if isinstance(row, Mapping)
        ) if isinstance(readback_rows, (list, tuple)) else ()
        failed_conditions: list[str] = []
        if enabled is True:
            failed_conditions.append("must_be_disabled")
        elif enabled is not False:
            failed_conditions.append("enable_state_unknown")
        if isinstance(speed, int) and not isinstance(speed, bool) and speed != 0:
            failed_conditions.append("must_be_stopped")
        elif not isinstance(speed, int) or isinstance(speed, bool):
            failed_conditions.append("speed_state_unknown")
        auto_state = auto_return.get("state")
        auto_uncertain = auto_return.get("uncertain")
        auto_period = auto_return.get("period_ms")
        if auto_state is None or not isinstance(auto_uncertain, bool):
            failed_conditions.append("auto_return_state_unknown")
        if any(
            readback.error is not None and readback.field.startswith("auto_return")
            and "missing from" in readback.error
            for readback in readbacks
        ):
            failed_conditions.append("auto_return_status_unavailable")
        if auto_state is not None and auto_state != "disabled":
            failed_conditions.append("auto_return_not_disabled")
        if auto_uncertain is True:
            failed_conditions.append("auto_return_state_uncertain")
        if isinstance(auto_period, int) and not isinstance(auto_period, bool) and auto_period != 0:
            failed_conditions.append("auto_return_period_active")
        if any(readback.error is not None for readback in readbacks):
            failed_conditions.append("status_read_failed")
        axes.append(PreflightAxisReadback(
            axis=axis,
            node_id=node_id if isinstance(node_id, int) and not isinstance(node_id, bool) else None,
            can_enabled=enabled if isinstance(enabled, bool) else None,
            speed_rpm=speed if isinstance(speed, int) and not isinstance(speed, bool) else None,
            auto_return_state=auto_state if isinstance(auto_state, str) else None,
            auto_return_uncertain=auto_uncertain if isinstance(auto_uncertain, bool) else None,
            auto_return_period_ms=(
                auto_period if isinstance(auto_period, int) and not isinstance(auto_period, bool) else None
            ),
            readbacks=readbacks,
            failed_conditions=tuple(failed_conditions),
        ))
    return tuple(axes)


def _integer_or_zero(value: Any) -> int:
    return value if isinstance(value, int) and not isinstance(value, bool) else 0


def _write_immutable_record(
    archive_root: Path,
    session_id: str,
    evidence: PreflightFailureEvidence,
) -> tuple[str, str]:
    directory = Path(archive_root) / "auto-return-preflight-failures"
    directory.mkdir(parents=True, exist_ok=True)
    payload = evidence.as_dict()
    canonical = json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    digest = hashlib.sha256(canonical).hexdigest()
    envelope = json.dumps(
        {"record": payload, "record_sha256": digest},
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
    ).encode("utf-8") + b"\n"
    path = directory / f"{session_id}.json"
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(envelope)
            stream.flush()
            os.fsync(stream.fileno())
        directory_fd = os.open(directory, os.O_RDONLY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    except Exception:
        try:
            path.unlink(missing_ok=True)
        except OSError:
            pass
        raise
    return str(path), digest
