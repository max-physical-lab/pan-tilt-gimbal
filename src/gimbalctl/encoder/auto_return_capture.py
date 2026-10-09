"""Stationary capture of ACK-confirmed SERVO42D auto-return Encoder frames.

The coordinator borrows an already-running CAN owner. It does not create a bus,
move motors, or share raw polling with auto-return. Every configured stream is
ACK-disabled and read back before a session can be sealed complete.
"""

from __future__ import annotations

import threading
import time
import uuid
from copy import deepcopy
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Protocol

from gimbalctl.phase1.encoder.capture import EncoderSampleWindowSource
from gimbalctl.phase1.evidence.session import (
    Phase1StudyEvidenceFinalization,
    Phase1StudyEvidenceSession,
)
from gimbalctl.phase1.archive.sealing import STATIONARY_ENCODER_CAPTURE_COMPLETED
from gimbalctl.encoder.stationary_preflight_evidence import (
    AutoReturnPreflightError,
    PreflightFailureCode,
    PreflightFailureEvidence,
    record_preflight_failure,
)


class AutoReturnFeedback(EncoderSampleWindowSource, Protocol):
    def configure_auto_return(self, node_id: int, *, period_ms: int, timeout: float = 0.5) -> None: ...

    def metrics(self) -> Any: ...


class AutoReturnOwner(Protocol):
    @property
    def running(self) -> bool: ...

    @property
    def encoder_feedback(self) -> AutoReturnFeedback: ...


Preflight = Callable[[], Mapping[str, Any]]
CurrentOwner = Callable[[], AutoReturnOwner | None]


@dataclass(frozen=True, slots=True)
class AutoReturnCaptureSnapshot:
    session_id: str | None
    state: str
    period_ms: int | None
    owner_identity_stable: bool | None
    configuration_acknowledged: Mapping[int, bool]
    disable_acknowledged: Mapping[int, bool]
    evidence: Mapping[str, Any] | None
    finalization: Mapping[str, Any] | None
    error: str | None
    preflight_failure: Mapping[str, Any] | None = None

    def as_dict(self) -> dict[str, Any]:
        return {
            "session_id": self.session_id,
            "state": self.state,
            "period_ms": self.period_ms,
            "owner_identity_stable": self.owner_identity_stable,
            "configuration_acknowledged": {str(k): v for k, v in self.configuration_acknowledged.items()},
            "disable_acknowledged": {str(k): v for k, v in self.disable_acknowledged.items()},
            "evidence": None if self.evidence is None else dict(self.evidence),
            "finalization": None if self.finalization is None else dict(self.finalization),
            "error": self.error,
            "preflight_failure": None if self.preflight_failure is None else dict(self.preflight_failure),
        }


class AutoReturnEncoderCaptureSession:
    """Manage one relaxed-owner 0x01 auto-return observation window."""

    def __init__(
        self,
        *,
        archive_root: Path,
        preflight: Preflight,
        current_owner: CurrentOwner,
        period_ms: int = 50,
    ) -> None:
        if type(period_ms) is not int or not 1 <= period_ms <= 1000:
            raise ValueError("period_ms must be an integer from 1 to 1000")
        self.session_id = f"stationary-auto-return-{uuid.uuid4().hex}"
        self.archive_root = Path(archive_root)
        self.preflight = preflight
        self.current_owner = current_owner
        self.period_ms = period_ms
        self._lock = threading.RLock()
        self._finalize_lock = threading.Lock()
        self._state = "created"
        self._owner: AutoReturnOwner | None = None
        self._required_axes: tuple[int, ...] = ()
        self._nodes_by_axis: dict[int, int] = {}
        self._configuration_acknowledged: dict[int, bool] = {}
        self._disable_acknowledged: dict[int, bool] = {}
        self._evidence: Phase1StudyEvidenceSession | None = None
        self._finalization: Phase1StudyEvidenceFinalization | None = None
        self._error: str | None = None
        self._preflight_failure: PreflightFailureEvidence | None = None
        self._cancel_requested = False
        self._seal_cleanup_confirmed: bool | None = None
        self._seal_metadata: dict[str, Any] | None = None
        self._seal_additional_reasons: tuple[str, ...] | None = None

    def start(self) -> AutoReturnCaptureSnapshot:
        with self._lock:
            if self._state != "created":
                raise RuntimeError("auto-return Encoder capture can only start once")
        try:
            observation_started_ns = time.monotonic_ns()
            observed_at_utc = datetime.now(timezone.utc).isoformat()
            try:
                preflight = deepcopy(dict(self.preflight()))
            except Exception as error:
                reason = f"preflight callback failed: {type(error).__name__}: {error}"
                raise self._preflight_error(
                    reason_code=PreflightFailureCode.CALLBACK_FAILED,
                    reason=reason,
                    preflight={},
                    observation_started_ns=observation_started_ns,
                    observation_started_at_utc=observed_at_utc,
                )
            observation_finished_ns = time.monotonic_ns()
            if preflight.get("ready") is not True:
                reason = str(preflight.get("reason", "stationary capture preflight failed"))
                raise self._preflight_error(
                    reason_code=_preflight_code(preflight.get("reason_code")),
                    reason=reason,
                    preflight=preflight,
                    observation_started_ns=_observed_started_ns(preflight, observation_started_ns),
                    observation_finished_ns=observation_finished_ns,
                    observation_started_at_utc=_observed_started_utc(preflight, observed_at_utc),
                )
            owner = self.current_owner()
            if owner is None or not owner.running:
                raise self._preflight_error(
                    reason_code=PreflightFailureCode.OWNER_NOT_RUNNING,
                    reason="the existing CAN owner is not running",
                    preflight=preflight,
                    observation_started_ns=_observed_started_ns(preflight, observation_started_ns),
                    observation_started_at_utc=_observed_started_utc(preflight, observed_at_utc),
                )
            feedback = owner.encoder_feedback
            axis_to_node = dict(feedback.axis_to_node)
            if not axis_to_node or preflight.get("axes_to_node") != axis_to_node:
                raise self._preflight_error(
                    reason_code=(
                        PreflightFailureCode.AXES_UNAVAILABLE
                        if not axis_to_node
                        else PreflightFailureCode.AXES_MISMATCH
                    ),
                    reason="preflight axes do not match the live Encoder feedback source",
                    preflight=preflight,
                    observation_started_ns=_observed_started_ns(preflight, observation_started_ns),
                    observation_started_at_utc=_observed_started_utc(preflight, observed_at_utc),
                )
            if self.current_owner() is not owner:
                raise self._preflight_error(
                    reason_code=PreflightFailureCode.OWNER_CHANGED,
                    reason="CAN owner changed during auto-return capture preflight",
                    preflight=preflight,
                    observation_started_ns=_observed_started_ns(preflight, observation_started_ns),
                    observation_started_at_utc=_observed_started_utc(preflight, observed_at_utc),
                )
            recheck_started_ns = time.monotonic_ns()
            recheck_started_utc = datetime.now(timezone.utc).isoformat()
            try:
                metrics = feedback.metrics().axes
            except Exception as error:
                recheck_finished_ns = time.monotonic_ns()
                recheck_finished_utc = datetime.now(timezone.utc).isoformat()
                _append_auto_return_recheck(
                    preflight,
                    axis_to_node,
                    {},
                    error=f"{type(error).__name__}: {error}",
                    started_ns=recheck_started_ns,
                    started_utc=recheck_started_utc,
                    finished_ns=recheck_finished_ns,
                    finished_utc=recheck_finished_utc,
                )
                raise self._preflight_error(
                    reason_code=PreflightFailureCode.AUTO_RETURN_STATUS_FAILED,
                    reason=f"auto-return status read failed: {type(error).__name__}: {error}",
                    preflight=preflight,
                    observation_started_ns=_observed_started_ns(preflight, observation_started_ns),
                    observation_started_at_utc=_observed_started_utc(preflight, observed_at_utc),
                ) from error
            recheck_finished_ns = time.monotonic_ns()
            recheck_finished_utc = datetime.now(timezone.utc).isoformat()
            _append_auto_return_recheck(
                preflight,
                axis_to_node,
                metrics,
                error=None,
                started_ns=recheck_started_ns,
                started_utc=recheck_started_utc,
                finished_ns=recheck_finished_ns,
                finished_utc=recheck_finished_utc,
            )
            missing_metrics_axis = next((axis for axis in axis_to_node if axis not in metrics), None)
            unknown_metrics_axis = next(
                (
                    axis for axis in axis_to_node
                    if axis in metrics
                    and (
                        metrics[axis].auto_return_state is None
                        or not isinstance(metrics[axis].auto_return_uncertain, bool)
                    )
                ),
                None,
            )
            if missing_metrics_axis is not None:
                reason_code = PreflightFailureCode.AUTO_RETURN_STATUS_UNAVAILABLE
                reason = f"axis_{missing_metrics_axis}_auto_return_status_unavailable"
            elif unknown_metrics_axis is not None:
                reason_code = PreflightFailureCode.AUTO_RETURN_STATUS_UNKNOWN
                reason = f"axis_{unknown_metrics_axis}_auto_return_status_unknown"
            elif any(
                metrics[axis].auto_return_state != "disabled"
                or metrics[axis].auto_return_uncertain
                or metrics[axis].auto_return_period_ms is not None
                for axis in axis_to_node
            ):
                reason_code = PreflightFailureCode.AUTO_RETURN_NOT_DISABLED
                reason = "auto-return must be ACK-confirmed disabled on every axis before start"
            else:
                reason_code = None
                reason = None
            if reason is not None:
                raise self._preflight_error(
                    reason_code=reason_code,
                    reason=reason,
                    preflight=preflight,
                    observation_started_ns=_observed_started_ns(preflight, observation_started_ns),
                    observation_started_at_utc=_observed_started_utc(preflight, observed_at_utc),
                )
            self._owner = owner
            self._nodes_by_axis = axis_to_node
            self._required_axes = tuple(axis_to_node)
            self._configuration_acknowledged = {axis: False for axis in axis_to_node}
            self._disable_acknowledged = {axis: False for axis in axis_to_node}
            configured_axes: list[tuple[int, int, str, int | None]] = []

            def current_feedback() -> EncoderSampleWindowSource | None:
                active_owner = self.current_owner()
                if active_owner is not owner:
                    return None
                return active_owner.encoder_feedback

            with self._lock:
                self._state = "configuring"
            for axis, node_id in axis_to_node.items():
                self._require_pinned_owner()
                feedback.configure_auto_return(node_id, period_ms=self.period_ms)
                metric = feedback.metrics().axes[axis]
                if (
                    metric.auto_return_state != "enabled"
                    or metric.auto_return_uncertain
                    or metric.auto_return_period_ms != self.period_ms
                ):
                    raise RuntimeError(f"axis {axis} auto-return ACK/readback did not match requested period")
                self._configuration_acknowledged[axis] = True
                configured_axes.append((axis, node_id, metric.auto_return_state, metric.auto_return_period_ms))

            # Begin the evidence cursor only after every axis has ACK-confirmed
            # auto-return. Frames emitted while axes transition from unknown to
            # enabled stay outside the archive's required-source window.
            self._require_pinned_owner()
            self._evidence = Phase1StudyEvidenceSession(
                session_directory=self.archive_root / self.session_id,
                session_id=self.session_id,
                current_feedback=current_feedback,
                expected_encoder_source="auto_return",
            )
            self._evidence.start()
            self._append_event("stationary_auto_return_capture_starting", {
                "period_ms": self.period_ms,
                "axes_to_node": {str(axis): node for axis, node in axis_to_node.items()},
                "stationary_preflight": preflight,
                "motor_commands_sent": False,
            })
            for axis, node_id, readback_state, readback_period_ms in configured_axes:
                self._append_event("stationary_auto_return_axis_enabled", {
                    "axis": axis,
                    "node_id": node_id,
                    "period_ms": self.period_ms,
                    "acknowledged": True,
                    "readback_state": readback_state,
                    "readback_period_ms": readback_period_ms,
                })
            with self._lock:
                self._state = "capturing"
            return self.status()
        except AutoReturnPreflightError as error:
            self._set_error(error)
            if self._evidence is not None:
                try:
                    self._finish_serialized("failed")
                except Exception as finish_error:
                    self._set_error(finish_error)
            else:
                self._disable_before_evidence_start()
            raise
        except Exception as error:
            self._set_error(error)
            if self._evidence is not None:
                try:
                    self._finish_serialized("failed")
                except Exception as finish_error:
                    self._set_error(finish_error)
            else:
                self._disable_before_evidence_start()
            raise RuntimeError(self._error or str(error)) from error

    def _disable_before_evidence_start(self) -> None:
        """Clean up any possibly enabled stream when setup fails before archive start."""

        owner = self._owner
        if not self._nodes_by_axis:
            return
        if owner is None or self.current_owner() is not owner or not owner.running:
            self._set_error("CAN owner changed or stopped before auto-return setup cleanup")
            return
        feedback = owner.encoder_feedback
        for axis, node_id in self._nodes_by_axis.items():
            try:
                feedback.configure_auto_return(node_id, period_ms=0)
                metric = feedback.metrics().axes[axis]
                confirmed = (
                    metric.auto_return_state == "disabled"
                    and not metric.auto_return_uncertain
                    and metric.auto_return_period_ms is None
                )
                self._disable_acknowledged[axis] = confirmed
                if not confirmed:
                    raise RuntimeError("disable ACK/readback did not confirm disabled state")
            except Exception as error:
                self._set_error(f"axis {axis} auto-return setup cleanup unconfirmed: {type(error).__name__}: {error}")

    def status(self) -> AutoReturnCaptureSnapshot:
        with self._lock:
            evidence = self._evidence
            state = self._state
            finalization = self._finalization
            owner = self._owner
            error = self._error
            preflight_failure = self._preflight_failure
            config_ack = dict(self._configuration_acknowledged)
            disable_ack = dict(self._disable_acknowledged)
        evidence_payload: Mapping[str, Any] | None = None
        if evidence is not None:
            snapshot = evidence.snapshot()
            evidence_payload = {
                "started": snapshot.started,
                "capture_closed": snapshot.capture_closed,
                "archive_finalized": snapshot.archive_finalized,
                "workers_running": snapshot.workers_running,
                "complete": snapshot.complete,
                "accepted_encoder_samples": snapshot.accepted_encoder_samples,
                "written_encoder_samples": snapshot.written_encoder_samples,
                "manifest_state": snapshot.manifest_state,
                "reasons": list(snapshot.reasons),
                "archive_directory": str(self.archive_root / self.session_id / "encoder-evidence" / self.session_id),
            }
        return AutoReturnCaptureSnapshot(
            session_id=self.session_id,
            state=state,
            period_ms=self.period_ms,
            owner_identity_stable=None if owner is None else self.current_owner() is owner,
            configuration_acknowledged=config_ack,
            disable_acknowledged=disable_ack,
            evidence=evidence_payload,
            finalization=None if finalization is None else _finalization_dict(finalization),
            error=error,
            preflight_failure=None if preflight_failure is None else preflight_failure.as_dict(),
        )

    def _record_preflight_failure(
        self,
        *,
        reason_code: PreflightFailureCode,
        reason: str,
        raw_axes: Any,
        observation_started_ns: int,
        observation_started_at_utc: str,
        observation_finished_ns: int | None = None,
    ) -> None:
        record = record_preflight_failure(
            archive_root=self.archive_root,
            session_id=self.session_id,
            reason=reason,
            reason_code=reason_code,
            raw_axes=raw_axes,
            observation_started_monotonic_ns=observation_started_ns,
            observation_started_at_utc=observation_started_at_utc,
            observation_finished_monotonic_ns=observation_finished_ns,
        )
        with self._lock:
            self._preflight_failure = record

    def _preflight_error(
        self,
        *,
        reason_code: PreflightFailureCode,
        reason: str,
        preflight: Mapping[str, Any],
        observation_started_ns: int,
        observation_started_at_utc: str,
        observation_finished_ns: int | None = None,
    ) -> AutoReturnPreflightError:
        self._record_preflight_failure(
            reason_code=reason_code,
            reason=reason,
            raw_axes=preflight.get("axes", {}),
            observation_started_ns=observation_started_ns,
            observation_started_at_utc=observation_started_at_utc,
            observation_finished_ns=_observed_finished_ns(
                preflight,
                time.monotonic_ns() if observation_finished_ns is None else observation_finished_ns,
            ),
        )
        with self._lock:
            evidence = self._preflight_failure
        assert evidence is not None
        return AutoReturnPreflightError(
            legacy_message=reason,
            evidence=evidence,
        )

    def cancel(self) -> AutoReturnCaptureSnapshot:
        return self._finish("cancelled")

    def request_cancel_for_control_stop(self) -> AutoReturnCaptureSnapshot:
        """Mark the run partial immediately; finalizer performs bounded I/O later."""

        with self._lock:
            if self._finalization is not None:
                return self.status()
            if self._state == "created":
                raise RuntimeError("auto-return Encoder capture has not started")
            self._cancel_requested = True
            self._state = "finalizing"
        return self.status()

    def finalize(self) -> AutoReturnCaptureSnapshot:
        return self._finish(STATIONARY_ENCODER_CAPTURE_COMPLETED)

    def _finish(self, outcome: str) -> AutoReturnCaptureSnapshot:
        with self._finalize_lock:
            return self._finish_serialized(outcome)

    def _finish_serialized(self, outcome: str) -> AutoReturnCaptureSnapshot:
        with self._lock:
            if self._finalization is not None:
                already_sealed = self._finalization.sealed
                cleanup_pending = not all(self._disable_acknowledged.values())
            else:
                already_sealed = False
                cleanup_pending = False
        if already_sealed:
            if cleanup_pending:
                self._retry_disable_after_partial_seal()
            return self.status()
        with self._lock:
            if self._cancel_requested:
                outcome = "cancelled"
            evidence = self._evidence
            owner = self._owner
            if evidence is None:
                raise RuntimeError("auto-return Encoder capture has not started")
            self._state = "finalizing"
        with self._lock:
            prior_error = self._error
        failures: list[str] = [] if prior_error is None else [prior_error]
        cleanup_failures: list[str] = []
        try:
            evidence.close_capture()
        except Exception as error:
            reason = f"Encoder capture close failed: {type(error).__name__}: {error}"
            failures.append(reason)
            cleanup_failures.append(reason)
        if owner is None or self.current_owner() is not owner or not owner.running:
            reason = "CAN owner changed or stopped before auto-return cleanup"
            failures.append(reason)
            cleanup_failures.append(reason)
        else:
            feedback = owner.encoder_feedback
            for axis, node_id in self._nodes_by_axis.items():
                try:
                    feedback.configure_auto_return(node_id, period_ms=0)
                    metric = feedback.metrics().axes[axis]
                    confirmed = (
                        metric.auto_return_state == "disabled"
                        and not metric.auto_return_uncertain
                        and metric.auto_return_period_ms is None
                    )
                    self._disable_acknowledged[axis] = confirmed
                    if not confirmed:
                        raise RuntimeError("disable ACK/readback did not confirm disabled state")
                    self._append_event_best_effort("stationary_auto_return_axis_disabled", {
                        "axis": axis,
                        "node_id": node_id,
                        "acknowledged": True,
                        "readback_state": metric.auto_return_state,
                        "readback_period_ms": metric.auto_return_period_ms,
                    })
                except Exception as error:
                    reason = f"axis {axis} auto-return disable unconfirmed: {type(error).__name__}: {error}"
                    failures.append(reason)
                    cleanup_failures.append(reason)
        with self._lock:
            current_error = self._error
        if current_error is not None and current_error not in failures:
            failures.append(f"capture/archive error: {current_error}")
        if failures:
            outcome = "failed"
            self._append_event_best_effort("stationary_auto_return_cleanup_failed", {"reasons": failures})
        else:
            self._append_event_best_effort("stationary_auto_return_cleanup_confirmed", {
                "disable_acknowledged": {str(axis): value for axis, value in self._disable_acknowledged.items()},
            })
        with self._lock:
            if self._seal_cleanup_confirmed is None:
                self._seal_cleanup_confirmed = not cleanup_failures
                self._seal_metadata = {
                    "capture_mode": "acknowledged_auto_return",
                    "period_ms": self.period_ms,
                    "cleanup_confirmed": self._seal_cleanup_confirmed,
                    "configuration_acknowledged": {str(k): v for k, v in self._configuration_acknowledged.items()},
                    "disable_acknowledged": {str(k): v for k, v in self._disable_acknowledged.items()},
                    "failure_reasons": list(failures),
                }
                self._seal_additional_reasons = tuple(failures)
            seal_cleanup_confirmed = self._seal_cleanup_confirmed
            seal_metadata = self._seal_metadata
            additional_reasons = self._seal_additional_reasons
        assert seal_metadata is not None and additional_reasons is not None
        try:
            result = evidence.finish(
                session_outcome=outcome,
                # Motor axes were preflight-confirmed disabled/zero; the auto-return cleanup
                # was attempted above and any unconfirmed state forces a partial archive.
                cleanup_confirmed=seal_cleanup_confirmed,
                allow_partial_cleanup_failure=True,
                session_metadata=seal_metadata,
                additional_reasons=additional_reasons,
                stationary_encoder_capture=outcome == STATIONARY_ENCODER_CAPTURE_COMPLETED,
                stationary_encoder_capture_required_axes=self._required_axes,
            )
        except Exception as error:
            failures.append(f"evidence finalization failed: {type(error).__name__}: {error}")
            result = None
        with self._lock:
            self._finalization = result if result is not None and result.sealed else None
            if failures:
                self._state = "failed"
                self._error = "; ".join(failures)
            elif result is not None and result.sealed:
                self._state = (
                    "completed"
                    if outcome == STATIONARY_ENCODER_CAPTURE_COMPLETED and result.complete
                    else "cancelled" if outcome == "cancelled" and result.sealed else "partial"
                )
                if result.reasons:
                    self._error = "; ".join(result.reasons)
            else:
                self._state = "finalization_pending"
                self._error = "; ".join(result.reasons) if result is not None else "archive did not seal"
        return self.status()

    def _retry_disable_after_partial_seal(self) -> None:
        """Retry only failed 0x01 disables; keep the original archive partial."""

        owner = self._owner
        if owner is None or self.current_owner() is not owner or not owner.running:
            self._set_error("cannot retry auto-return disable: pinned CAN owner is unavailable")
            return
        feedback = owner.encoder_feedback
        for axis, node_id in self._nodes_by_axis.items():
            if self._disable_acknowledged.get(axis):
                continue
            try:
                feedback.configure_auto_return(node_id, period_ms=0)
                metric = feedback.metrics().axes[axis]
                confirmed = (
                    metric.auto_return_state == "disabled"
                    and not metric.auto_return_uncertain
                    and metric.auto_return_period_ms is None
                )
                self._disable_acknowledged[axis] = confirmed
                if not confirmed:
                    raise RuntimeError("disable ACK/readback did not confirm disabled state")
            except Exception as error:
                self._set_error(f"axis {axis} auto-return disable retry failed: {type(error).__name__}: {error}")

    def _require_pinned_owner(self) -> None:
        owner = self._owner
        if owner is None or self.current_owner() is not owner or not owner.running:
            raise RuntimeError("CAN owner changed or stopped during auto-return capture")

    def _append_event(self, name: str, data: dict[str, Any]) -> None:
        if self._evidence is not None:
            self._evidence.append_event(name, monotonic_ns=time.monotonic_ns(), data=data)

    def _append_event_best_effort(self, name: str, data: dict[str, Any]) -> None:
        try:
            self._append_event(name, data)
        except Exception as error:
            self._set_error(error)

    def _set_error(self, error: Exception | str) -> None:
        if isinstance(error, AutoReturnPreflightError):
            text = error.legacy_message
        else:
            text = error if isinstance(error, str) else f"{type(error).__name__}: {error}"
        with self._lock:
            self._error = text if self._error is None else f"{self._error}; {text}"
            self._state = "failed"


def _finalization_dict(finalization: Phase1StudyEvidenceFinalization) -> dict[str, Any]:
    manifest = finalization.manifest
    return {
        "sealed": finalization.sealed,
        "complete": finalization.complete,
        "manifest_state": None if manifest is None else manifest.get("state"),
        "manifest": None if manifest is None else dict(manifest),
        "reasons": list(finalization.reasons),
    }


class AutoReturnEncoderCaptureService:
    """Single-session HTTP-facing use-case manager."""

    def __init__(self, *, archive_root: Path, preflight: Preflight, current_owner: CurrentOwner) -> None:
        self.archive_root = Path(archive_root)
        self.preflight = preflight
        self.current_owner = current_owner
        self._lock = threading.RLock()
        self._session: AutoReturnEncoderCaptureSession | None = None

    def start(self, *, period_ms: int = 50) -> AutoReturnCaptureSnapshot:
        with self._lock:
            if self._session is not None:
                prior = self._session.status()
                prior_archive_exists = bool(
                    prior.session_id is not None
                    and (self.archive_root / prior.session_id).exists()
                )
                retryable_preflight_failure = (
                    prior.state == "failed"
                    and prior.evidence is None
                    and prior.finalization is None
                    and not prior_archive_exists
                    and not any(prior.configuration_acknowledged.values())
                    and not prior.disable_acknowledged
                )
                cleanup_unconfirmed = prior.session_id is not None and not all(
                    prior.disable_acknowledged.values()
                )
                if prior.state in {"created", "configuring", "capturing", "finalizing", "finalization_pending"} or (
                    prior.state == "failed" and not retryable_preflight_failure
                ) or cleanup_unconfirmed:
                    raise RuntimeError("an auto-return Encoder capture session is already active")
            session = AutoReturnEncoderCaptureSession(
                archive_root=self.archive_root,
                preflight=self.preflight,
                current_owner=self.current_owner,
                period_ms=period_ms,
            )
            self._session = session
        return session.start()

    def cancel(self) -> AutoReturnCaptureSnapshot:
        return self._required_session().cancel()

    def finalize(self) -> AutoReturnCaptureSnapshot:
        return self._required_session().finalize()

    def status(self) -> AutoReturnCaptureSnapshot:
        with self._lock:
            session = self._session
        return StationaryAutoReturnEmptySnapshot().snapshot if session is None else session.status()

    def _required_session(self) -> AutoReturnEncoderCaptureSession:
        with self._lock:
            if self._session is None:
                raise RuntimeError("no auto-return Encoder capture session exists")
            return self._session


class StationaryAutoReturnEmptySnapshot:
    """Stable status shape before the first session begins."""

    snapshot = AutoReturnCaptureSnapshot(
        session_id=None,
        state="idle",
        period_ms=None,
        owner_identity_stable=None,
        configuration_acknowledged={},
        disable_acknowledged={},
        evidence=None,
        finalization=None,
        error=None,
    )


def _preflight_code(value: Any) -> PreflightFailureCode:
    if isinstance(value, str):
        try:
            return PreflightFailureCode(value)
        except ValueError:
            pass
    return PreflightFailureCode.REJECTED


def _observed_started_ns(preflight: Mapping[str, Any], fallback: int) -> int:
    value = preflight.get("observation_started_monotonic_ns")
    return value if isinstance(value, int) and not isinstance(value, bool) else fallback


def _observed_finished_ns(preflight: Mapping[str, Any], fallback: int) -> int:
    value = preflight.get("observation_finished_monotonic_ns")
    return value if isinstance(value, int) and not isinstance(value, bool) else fallback


def _observed_started_utc(preflight: Mapping[str, Any], fallback: str) -> str:
    value = preflight.get("observation_started_at_utc")
    return value if isinstance(value, str) and value else fallback


def _append_auto_return_recheck(
    preflight: dict[str, Any],
    axis_to_node: Mapping[int, int],
    metrics: Mapping[int, Any],
    *,
    error: str | None,
    started_ns: int,
    started_utc: str,
    finished_ns: int,
    finished_utc: str,
) -> None:
    raw_axes = preflight.get("axes")
    axes = raw_axes if isinstance(raw_axes, dict) else {}
    preflight["axes"] = axes
    for axis in axis_to_node:
        raw_axis = axes.get(str(axis))
        state = raw_axis if isinstance(raw_axis, dict) else {"node_id": axis_to_node[axis]}
        axes[str(axis)] = state
        metric = metrics.get(axis)
        value = None if metric is None else {
            "state": metric.auto_return_state,
            "uncertain": metric.auto_return_uncertain,
            "period_ms": metric.auto_return_period_ms,
        }
        missing_fields = []
        if metric is not None and metric.auto_return_state is None:
            missing_fields.append("state")
        if metric is not None and not isinstance(metric.auto_return_uncertain, bool):
            missing_fields.append("uncertain")
        axis_error = error or (
            f"axis {axis} missing from Encoder feedback metrics"
            if metric is None
            else "auto-return status fields unavailable: " + ", ".join(missing_fields)
            if missing_fields
            else None
        )
        state["auto_return_recheck"] = value
        rows = state.get("readbacks")
        if not isinstance(rows, list):
            rows = []
            state["readbacks"] = rows
        rows.append({
            "field": "auto_return_status_recheck",
            "value": value,
            "source": "owner.encoder_feedback.metrics.recheck",
            "started_at_utc": started_utc,
            "started_monotonic_ns": started_ns,
            "finished_at_utc": finished_utc,
            "finished_monotonic_ns": finished_ns,
            "error": axis_error,
        })
