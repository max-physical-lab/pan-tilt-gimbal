"""Typed, immutable evidence for a rejected stationary-capture preflight.

These records are intentionally separate from complete capture archives: a
preflight refusal has no Encoder stream and must not masquerade as a session.
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import os
import time
from pathlib import Path
from typing import Any, Mapping


@dataclass(frozen=True, slots=True)
class PreflightAxisReadback:
    """Status values supplied by the owner-bound preflight callback."""

    axis: int
    node_id: int | None
    can_enabled: bool | None
    speed_rpm: int | None
    failed_conditions: tuple[str, ...]

    def as_dict(self) -> dict[str, Any]:
        return {
            "axis": self.axis,
            "node_id": self.node_id,
            "can_enabled": self.can_enabled,
            "speed_rpm": self.speed_rpm,
            "failed_conditions": list(self.failed_conditions),
        }


@dataclass(frozen=True, slots=True)
class PreflightFailureEvidence:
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
            "schema": "auto-return-capture-preflight-failure.v1",
            "reason": self.reason,
            "observation_started_at_utc": self.observation_started_at_utc,
            "observation_started_monotonic_ns": self.observation_started_monotonic_ns,
            "observation_finished_monotonic_ns": self.observation_finished_monotonic_ns,
            "axes": [axis.as_dict() for axis in self.axes],
            "raw_axes": dict(self.raw_axes),
            "evidence_path": self.evidence_path,
            "evidence_sha256": self.evidence_sha256,
            "evidence_error": self.evidence_error,
        }


def record_preflight_failure(
    *,
    archive_root: Path,
    session_id: str,
    reason: str,
    raw_axes: Any,
    observation_started_monotonic_ns: int,
    observation_started_at_utc: str,
    observation_finished_monotonic_ns: int | None = None,
) -> PreflightFailureEvidence:
    """Build and create an immutable standalone record without touching CAN."""

    finished_ns = time.monotonic_ns() if observation_finished_monotonic_ns is None else observation_finished_monotonic_ns
    copied_axes = dict(raw_axes) if isinstance(raw_axes, Mapping) else {}
    evidence = PreflightFailureEvidence(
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
            reason=evidence.reason,
            observation_started_at_utc=evidence.observation_started_at_utc,
            observation_started_monotonic_ns=evidence.observation_started_monotonic_ns,
            observation_finished_monotonic_ns=evidence.observation_finished_monotonic_ns,
            axes=evidence.axes,
            raw_axes=evidence.raw_axes,
            evidence_error=f"{type(error).__name__}: {error}",
        )
    return PreflightFailureEvidence(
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
        failed_conditions: list[str] = []
        if enabled is True:
            failed_conditions.append("must_be_disabled")
        elif enabled is not False:
            failed_conditions.append("enable_state_unknown")
        if isinstance(speed, int) and not isinstance(speed, bool) and speed != 0:
            failed_conditions.append("must_be_stopped")
        elif not isinstance(speed, int) or isinstance(speed, bool):
            failed_conditions.append("speed_state_unknown")
        axes.append(PreflightAxisReadback(
            axis=axis,
            node_id=node_id if isinstance(node_id, int) and not isinstance(node_id, bool) else None,
            can_enabled=enabled if isinstance(enabled, bool) else None,
            speed_rpm=speed if isinstance(speed, int) and not isinstance(speed, bool) else None,
            failed_conditions=tuple(failed_conditions),
        ))
    return tuple(axes)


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
