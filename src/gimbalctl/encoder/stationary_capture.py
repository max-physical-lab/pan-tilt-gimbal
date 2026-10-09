"""Owner-backed stationary polling and raw Encoder evidence capture.

The service coordinates an existing CAN owner's 0x35 poll scheduler and the
Phase 1 append-only evidence pipeline. It never opens CAN or changes motor
state. A caller supplies the live owner, stationary preflight, and archive
root.
"""

from __future__ import annotations

from dataclasses import dataclass
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Callable, Mapping, Protocol

from gimbalctl.encoder.feedback_models import PollAttempt
from gimbalctl.phase1.encoder.capture import EncoderSampleWindowSource
from gimbalctl.phase1.evidence.session import (
    Phase1StudyEvidenceFinalization,
    Phase1StudyEvidenceSession,
)
from gimbalctl.phase1.archive.sealing import STATIONARY_ENCODER_CAPTURE_COMPLETED


class PollingOwner(Protocol):
    """The minimal already-running CAN owner boundary needed for polling."""

    @property
    def running(self) -> bool: ...

    @property
    def encoder_feedback(self) -> EncoderSampleWindowSource: ...

    def request_encoder_poll_if_due(
        self, node_id: int, *, interval_seconds: float, write_timeout: float
    ) -> object | None: ...

    def request_encoder_poll_attempt(
        self, node_id: int, *, interval_seconds: float, write_timeout: float
    ) -> PollAttempt: ...


Preflight = Callable[[], Mapping[str, Any]]
CurrentOwner = Callable[[], PollingOwner | None]
DEFAULT_POLL_INTERVAL_US = 50_000
MIN_POLL_INTERVAL_US = 1_000
MAX_POLL_INTERVAL_US = 1_000_000


def _resolve_poll_interval_us(*, poll_interval_ms: int | None, poll_interval_us: int | None) -> int:
    if poll_interval_ms is not None and poll_interval_us is not None:
        raise ValueError("provide only one of poll_interval_ms or poll_interval_us")
    if poll_interval_ms is None and poll_interval_us is None:
        return DEFAULT_POLL_INTERVAL_US
    if poll_interval_us is not None:
        if type(poll_interval_us) is not int or not MIN_POLL_INTERVAL_US <= poll_interval_us <= MAX_POLL_INTERVAL_US:
            raise ValueError(
                f"poll_interval_us must be an integer from {MIN_POLL_INTERVAL_US} to {MAX_POLL_INTERVAL_US}"
            )
        return poll_interval_us
    if type(poll_interval_ms) is not int or not 20 <= poll_interval_ms <= 1000:
        raise ValueError("poll_interval_ms must be an integer from 20 to 1000")
    return poll_interval_ms * 1000


@dataclass(frozen=True, slots=True)
class _PollDeadline:
    should_poll: bool
    missed_slots: int
    deadline_us: int
    late_by_us: int


class _PerAxisPollSchedule:
    """Keep absolute poll deadlines independent for every CAN node."""

    def __init__(self, node_ids: tuple[int, ...], *, interval_us: int, started_us: int) -> None:
        self.interval_us = interval_us
        self._deadline_us = {node_id: started_us + interval_us for node_id in node_ids}

    def inspect(self, node_id: int, *, now_us: int) -> _PollDeadline | None:
        deadline_us = self._deadline_us[node_id]
        if now_us < deadline_us:
            return None
        late_by_us = now_us - deadline_us
        if late_by_us >= self.interval_us:
            # Drop every elapsed slot, including one due at `now_us`, and move
            # strictly into the future. Never issue catch-up polls.
            missed_slots = late_by_us // self.interval_us + 1
            next_deadline_us = deadline_us + missed_slots * self.interval_us
            self._deadline_us[node_id] = next_deadline_us
            return _PollDeadline(False, missed_slots, next_deadline_us, late_by_us)
        return _PollDeadline(True, 0, deadline_us, late_by_us)

    def complete_attempt(self, node_id: int, *, attempted_at_us: int) -> None:
        # Anchor only this axis to the actual owner attempt time. This absorbs
        # ordinary scheduler lateness without allowing an early next request.
        self._deadline_us[node_id] = max(self._deadline_us[node_id], attempted_at_us) + self.interval_us

    def next_deadline_us(self) -> int:
        return min(self._deadline_us.values())


@dataclass(frozen=True, slots=True)
class StationaryCaptureSnapshot:
    session_id: str | None
    state: str
    poll_interval_ms: int | None
    poll_interval_us: int | None
    poll_requests_accepted: Mapping[int, int]
    poll_request_skips: Mapping[int, int]
    poll_deadline_misses: Mapping[int, int]
    poll_attempt_outcomes: Mapping[int, Mapping[str, int]]
    owner_identity_stable: bool | None
    evidence: Mapping[str, Any] | None
    finalization: Mapping[str, Any] | None
    error: str | None

    def as_dict(self) -> dict[str, Any]:
        return {
            "session_id": self.session_id,
            "state": self.state,
            "poll_interval_ms": self.poll_interval_ms,
            "poll_interval_us": self.poll_interval_us,
            "poll_requests_accepted": {str(k): v for k, v in self.poll_requests_accepted.items()},
            "poll_request_skips": {str(k): v for k, v in self.poll_request_skips.items()},
            "poll_deadline_misses": {str(k): v for k, v in self.poll_deadline_misses.items()},
            "poll_attempt_outcomes": {
                str(node): dict(outcomes) for node, outcomes in self.poll_attempt_outcomes.items()
            },
            "owner_identity_stable": self.owner_identity_stable,
            "evidence": None if self.evidence is None else dict(self.evidence),
            "finalization": None if self.finalization is None else dict(self.finalization),
            "error": self.error,
        }


class StationaryEncoderCaptureSession:
    """Poll and archive every ring sample while pinned to one relaxed owner."""

    def __init__(
        self,
        *,
        archive_root: Path,
        preflight: Preflight,
        current_owner: CurrentOwner,
        poll_interval_ms: int | None = None,
        poll_interval_us: int | None = None,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        self.poll_interval_us = _resolve_poll_interval_us(
            poll_interval_ms=poll_interval_ms,
            poll_interval_us=poll_interval_us,
        )
        self.session_id = f"stationary-encoder-{uuid.uuid4().hex}"
        self.archive_root = Path(archive_root)
        self.preflight = preflight
        self.current_owner = current_owner
        self._monotonic_ns = monotonic_ns
        self._lock = threading.RLock()
        self._finalize_lock = threading.Lock()
        self._stop = threading.Event()
        self._worker: threading.Thread | None = None
        self._owner: PollingOwner | None = None
        self._state = "created"
        self._error: str | None = None
        self._poll_error: str | None = None
        self._invalidation_requested = False
        self._invalidation_source: str | None = None
        self._invalidation_reason: str | None = None
        self._outcome_decided = False
        self._accepted: dict[int, int] = {}
        self._skipped: dict[int, int] = {}
        self._deadline_misses: dict[int, int] = {}
        self._attempt_outcomes: dict[int, dict[str, int]] = {}
        self._required_axes: tuple[int, ...] = ()
        self._evidence: Phase1StudyEvidenceSession | None = None
        self._finalization: Phase1StudyEvidenceFinalization | None = None
        self._finish_outcome: str | None = None

    def start(self) -> StationaryCaptureSnapshot:
        with self._lock:
            if self._state != "created":
                raise RuntimeError("stationary Encoder capture can only start once")
        try:
            result = dict(self.preflight())
            if result.get("ready") is not True:
                raise RuntimeError(str(result.get("reason", "stationary capture preflight failed")))
            owner = self.current_owner()
            if owner is None or not owner.running:
                raise RuntimeError("the existing CAN owner is not running")
            feedback = owner.encoder_feedback
            axes_to_node = dict(feedback.axis_to_node)
            if not axes_to_node:
                raise RuntimeError("the existing CAN owner has no configured Encoder axes")
            if result.get("axes_to_node") != axes_to_node:
                raise RuntimeError("preflight axes do not match the live Encoder feedback source")
            self._owner = owner
            self._required_axes = tuple(axes_to_node)
            self._accepted = {node: 0 for node in axes_to_node.values()}
            self._skipped = {node: 0 for node in axes_to_node.values()}
            self._deadline_misses = {node: 0 for node in axes_to_node.values()}
            self._attempt_outcomes = {node: {} for node in axes_to_node.values()}

            def current_feedback() -> EncoderSampleWindowSource | None:
                active_owner = self.current_owner()
                return None if active_owner is None else active_owner.encoder_feedback

            self._evidence = Phase1StudyEvidenceSession(
                session_directory=self.archive_root / self.session_id,
                session_id=self.session_id,
                current_feedback=current_feedback,
            )
            self._evidence.start()
            self._append_event(
                "stationary_polling_started",
                {
                    "poll_interval_ms": self._legacy_poll_interval_ms(),
                    "poll_interval_us": self.poll_interval_us,
                    "axes_to_node": {str(axis): node for axis, node in axes_to_node.items()},
                    "stationary_preflight": dict(result),
                },
            )
            with self._lock:
                self._state = "capturing"
                self._worker = threading.Thread(
                    target=self._poll_loop,
                    name=f"stationary-encoder-{self.session_id[-12:]}",
                    daemon=False,
                )
                self._worker.start()
            return self.status()
        except Exception as error:
            with self._lock:
                self._state = "failed"
                self._error = f"{type(error).__name__}: {error}"
            if self._evidence is not None:
                try:
                    self._finish("failed")
                except Exception as finalize_error:
                    self._error = f"{self._error}; finalize: {type(finalize_error).__name__}: {finalize_error}"
            raise

    def cancel(self) -> StationaryCaptureSnapshot:
        return self._finish("cancelled")

    def finalize(self) -> StationaryCaptureSnapshot:
        return self._finish(STATIONARY_ENCODER_CAPTURE_COMPLETED)

    def status(self) -> StationaryCaptureSnapshot:
        with self._lock:
            evidence_session = self._evidence
            owner = self._owner
            state = self._state
            error = self._error
            finalization = self._finalization
            accepted = dict(self._accepted)
            skipped = dict(self._skipped)
            deadline_misses = dict(self._deadline_misses)
            outcomes = {node: dict(values) for node, values in self._attempt_outcomes.items()}
        evidence_snapshot: Mapping[str, Any] | None = None
        if evidence_session is not None:
            snapshot = evidence_session.snapshot()
            evidence_snapshot = {
                "started": snapshot.started,
                "capture_closed": snapshot.capture_closed,
                "archive_finalized": snapshot.archive_finalized,
                "workers_running": snapshot.workers_running,
                "poll_worker_running": self._worker is not None and self._worker.is_alive(),
                "complete": snapshot.complete,
                "accepted_encoder_samples": snapshot.accepted_encoder_samples,
                "written_encoder_samples": snapshot.written_encoder_samples,
                "manifest_state": snapshot.manifest_state,
                "reasons": list(snapshot.reasons),
                "archive_directory": str(evidence_session.archive_root / self.session_id),
            }
        owner_stable = None if owner is None else self.current_owner() is owner
        return StationaryCaptureSnapshot(
            session_id=self.session_id,
            state=state,
            poll_interval_ms=self._legacy_poll_interval_ms(),
            poll_interval_us=self.poll_interval_us,
            poll_requests_accepted=accepted,
            poll_request_skips=skipped,
            poll_deadline_misses=deadline_misses,
            poll_attempt_outcomes=outcomes,
            owner_identity_stable=owner_stable,
            evidence=evidence_snapshot,
            finalization=None if finalization is None else _finalization_dict(finalization),
            error=error,
        )

    def _poll_loop(self) -> None:
        assert self._owner is not None
        interval_seconds = self.poll_interval_us / 1_000_000
        nodes = tuple(self._owner.encoder_feedback.axis_to_node.values())
        schedule = _PerAxisPollSchedule(
            nodes,
            interval_us=self.poll_interval_us,
            started_us=self._monotonic_ns() // 1000,
        )
        try:
            while not self._stop.is_set():
                if self.current_owner() is not self._owner:
                    raise RuntimeError("CAN owner was replaced during stationary Encoder capture")
                assert self._evidence is not None
                self._evidence.assert_healthy()
                for node_id in nodes:
                    if self._stop.is_set():
                        break
                    now_us = self._monotonic_ns() // 1000
                    deadline = schedule.inspect(node_id, now_us=now_us)
                    if deadline is None:
                        continue
                    if not deadline.should_poll:
                        with self._lock:
                            self._deadline_misses[node_id] = (
                                self._deadline_misses.get(node_id, 0) + deadline.missed_slots
                            )
                        self._append_event(
                            "stationary_encoder_poll_deadline_missed",
                            {
                                "node_id": node_id,
                                "missed_slots": deadline.missed_slots,
                                "late_by_us": deadline.late_by_us,
                                "observed_at_monotonic_us": now_us,
                                "next_deadline_monotonic_us": deadline.deadline_us,
                            },
                        )
                        continue
                    write_timeout = min(0.02, interval_seconds / 2)
                    detailed_request = getattr(self._owner, "request_encoder_poll_attempt", None)
                    if callable(detailed_request):
                        attempt = detailed_request(
                            node_id,
                            interval_seconds=interval_seconds,
                            write_timeout=write_timeout,
                        )
                        ticket = attempt.ticket
                        reason = attempt.reason
                        detail = attempt.detail
                        attempted_at_ns = attempt.attempted_at_monotonic_ns
                    else:
                        ticket = self._owner.request_encoder_poll_if_due(
                            node_id,
                            interval_seconds=interval_seconds,
                            write_timeout=write_timeout,
                        )
                        reason = None if ticket is not None else "legacy_none_unattributed"
                        detail = None
                        attempted_at_ns = self._monotonic_ns()
                    schedule.complete_attempt(
                        node_id,
                        attempted_at_us=attempted_at_ns // 1000,
                    )
                    outcome = "ticket_returned" if ticket is not None else str(reason)
                    with self._lock:
                        target = self._accepted if ticket is not None else self._skipped
                        target[node_id] = target.get(node_id, 0) + 1
                        counts = self._attempt_outcomes.setdefault(node_id, {})
                        counts[outcome] = counts.get(outcome, 0) + 1
                    self._append_event(
                        "stationary_encoder_poll_attempt",
                        {
                            "node_id": node_id,
                            "attempted_at_monotonic_ns": attempted_at_ns,
                            "outcome": "ticket_returned" if ticket is not None else "skipped",
                            "reason": reason,
                            "detail": detail,
                            "request_sequence": None if ticket is None else getattr(ticket, "request_sequence", None),
                            "ticket_requested_at_monotonic_ns": (
                                None if ticket is None else getattr(ticket, "requested_at_monotonic_ns", None)
                            ),
                            "poll_interval_us": self.poll_interval_us,
                        },
                    )
                wait_us = schedule.next_deadline_us() - self._monotonic_ns() // 1000
                self._stop.wait(max(0.0001, wait_us / 1_000_000))
        except Exception as error:
            poll_error = f"{type(error).__name__}: {error}"
            with self._lock:
                self._poll_error = poll_error
                self._error = poll_error
                self._state = "failed"
            self._stop.set()

    def _finish(self, outcome: str) -> StationaryCaptureSnapshot:
        with self._finalize_lock:
            return self._finish_serialized(outcome)

    def _finish_serialized(self, outcome: str) -> StationaryCaptureSnapshot:
        with self._lock:
            if self._finalization is not None:
                return self.status()
            if self._state == "created":
                raise RuntimeError("stationary Encoder capture has not started")
            if self._state not in {"failed", "completed", "cancelled"}:
                self._state = "finalizing"
            if self._finish_outcome is None:
                self._finish_outcome = outcome
            outcome = self._finish_outcome
            self._stop.set()
            worker = self._worker
        if worker is not None:
            worker.join(timeout=5.0)
            if worker.is_alive():
                with self._lock:
                    self._state = "finalization_pending"
                    self._error = "poll worker did not stop within 5 seconds; archive remains partial"
                return self.status()
        with self._lock:
            poll_error = self._poll_error
        evidence = self._evidence
        if evidence is None:
            raise RuntimeError("stationary Encoder capture has no evidence session")
        event_errors: list[str] = []
        if poll_error is not None:
            error = self._try_append_event("stationary_polling_failed", {"reason": poll_error})
            if error is not None:
                event_errors.append(error)
        with self._lock:
            accepted = dict(self._accepted)
            skipped = dict(self._skipped)
            deadline_misses = dict(self._deadline_misses)
        error = self._try_append_event(
            "stationary_polling_finished",
            {
                "poll_requests_accepted": {str(k): v for k, v in accepted.items()},
                "poll_request_skips": {str(k): v for k, v in skipped.items()},
                "poll_deadline_misses": {str(k): v for k, v in deadline_misses.items()},
                "poll_attempt_outcomes": {str(node): dict(values) for node, values in self._attempt_outcomes.items()},
            },
        )
        if error is not None:
            event_errors.append(error)
        if event_errors:
            outcome = "failed"
            with self._lock:
                self._finish_outcome = outcome
                self._error = "; ".join(event_errors)
        # This lock-protected outcome decision is the session's seal boundary.
        # Emergency cancellation only mutates in-memory state under the same
        # lock and never waits for archive I/O; whichever operation acquires
        # the lock first determines whether this evidence is complete. Keep it
        # immediately before evidence.finish(), which performs archive sealing.
        outcome, _, _ = self._decide_finish_outcome(outcome)
        with self._lock:
            invalidation_requested = self._invalidation_requested
            invalidation_source = self._invalidation_source
            invalidation_reason = self._invalidation_reason
        if invalidation_requested:
            event_name = (
                "stationary_capture_invalidated_by_emergency_stop"
                if invalidation_source == "emergency_stop"
                else "stationary_capture_cancelled_by_service_shutdown"
            )
            error = self._try_append_event(event_name, {
                "source": invalidation_source,
                "reason": invalidation_reason,
            })
            if error is not None:
                outcome = "failed"
                with self._lock:
                    self._finish_outcome = outcome
                    self._error = error
        result = evidence.finish(
            session_outcome=outcome,
            cleanup_confirmed=True,
            stationary_encoder_capture=outcome == STATIONARY_ENCODER_CAPTURE_COMPLETED,
            stationary_encoder_capture_required_axes=self._required_axes,
        )
        with self._lock:
            self._finalization = result
            if poll_error is not None or event_errors:
                self._state = "failed"
            elif self._state != "failed":
                self._state = (
                    "completed"
                    if outcome == STATIONARY_ENCODER_CAPTURE_COMPLETED and result.sealed
                    else outcome if result.sealed else "finalization_pending"
                )
            if result.reasons and self._error is None:
                self._error = "; ".join(result.reasons)
        return self.status()

    def _decide_finish_outcome(
        self, requested_outcome: str
    ) -> tuple[str, dict[int, int], dict[int, int]]:
        """Atomically choose the terminal outcome before evidence sealing."""

        with self._lock:
            outcome = self._finish_outcome or requested_outcome
            if self._poll_error is not None:
                outcome = "failed"
                self._finish_outcome = outcome
            self._outcome_decided = True
            return outcome, dict(self._accepted), dict(self._skipped)

    def invalidate_for_control_stop(self) -> StationaryCaptureSnapshot:
        """Best-effort partial finalization before an emergency stop."""
        self.request_cancel_for_control_stop()
        return self.cancel()

    def request_cancel_for_control_stop(self) -> StationaryCaptureSnapshot:
        """Stop new polls immediately; a caller can finalize evidence in background."""
        return self._request_cancel(
            source="emergency_stop",
            reason="motor stop command interrupted stationary capture conditions",
        )

    def request_cancel_for_shutdown(self) -> StationaryCaptureSnapshot:
        """Stop new polls and mark the sample partial during service shutdown."""
        return self._request_cancel(
            source="service_shutdown",
            reason="API shutdown ended the stationary Encoder capture",
        )

    def _request_cancel(self, *, source: str, reason: str) -> StationaryCaptureSnapshot:
        with self._lock:
            if self._finalization is not None:
                return self.status()
            if self._state == "created":
                raise RuntimeError("stationary Encoder capture has not started")
            if self._outcome_decided:
                return self.status()
            self._finish_outcome = "failed" if self._poll_error is not None else "cancelled"
            self._invalidation_requested = True
            self._invalidation_source = source
            self._invalidation_reason = reason
            if self._state not in {"failed", "completed", "cancelled"}:
                self._state = "finalizing"
            self._stop.set()
        return self.status()

    def _append_event(self, name: str, data: dict[str, Any]) -> None:
        if self._evidence is not None:
            self._evidence.append_event(name, monotonic_ns=time.monotonic_ns(), data=data)

    def _try_append_event(self, name: str, data: dict[str, Any]) -> str | None:
        try:
            self._append_event(name, data)
        except Exception as error:
            return f"{name} archive event failed: {type(error).__name__}: {error}"
        return None

    def _legacy_poll_interval_ms(self) -> int | None:
        return self.poll_interval_us // 1000 if self.poll_interval_us % 1000 == 0 else None


class StationaryEncoderCaptureService:
    """Single-active-session manager for the API boundary."""

    def __init__(
        self,
        *,
        archive_root: Path,
        preflight: Preflight,
        current_owner: CurrentOwner,
    ) -> None:
        self.archive_root = Path(archive_root)
        self.preflight = preflight
        self.current_owner = current_owner
        self._lock = threading.RLock()
        self._session: StationaryEncoderCaptureSession | None = None

    def start(
        self,
        *,
        poll_interval_ms: int | None = None,
        poll_interval_us: int | None = None,
    ) -> StationaryCaptureSnapshot:
        with self._lock:
            if self._session is not None:
                prior = self._session.status()
                sealed = bool(prior.finalization and prior.finalization.get("sealed") is True)
                prior_archive_exists = bool(
                    prior.session_id is not None
                    and (self.archive_root / prior.session_id).exists()
                )
                failed_before_evidence = (
                    prior.state == "failed"
                    and prior.evidence is None
                    and prior.finalization is None
                    and not prior_archive_exists
                )
                if prior.state in {"created", "capturing", "finalizing", "finalization_pending"} or (
                    prior.state == "failed" and not sealed and not failed_before_evidence
                ):
                    raise RuntimeError("a stationary Encoder capture session is already active")
            session = StationaryEncoderCaptureSession(
                archive_root=self.archive_root,
                preflight=self.preflight,
                current_owner=self.current_owner,
                poll_interval_ms=poll_interval_ms,
                poll_interval_us=poll_interval_us,
            )
            self._session = session
        return session.start()

    def cancel(self) -> StationaryCaptureSnapshot:
        return self._required_session().cancel()

    def finalize(self) -> StationaryCaptureSnapshot:
        return self._required_session().finalize()

    def invalidate_for_control_stop(self) -> StationaryCaptureSnapshot:
        return self._required_session().invalidate_for_control_stop()

    def request_cancel_for_control_stop(self) -> StationaryCaptureSnapshot:
        return self._required_session().request_cancel_for_control_stop()

    def request_cancel_for_shutdown(self) -> StationaryCaptureSnapshot:
        return self._required_session().request_cancel_for_shutdown()

    def status(self) -> StationaryCaptureSnapshot:
        with self._lock:
            session = self._session
        return StationaryCaptureSnapshot(
            session_id=None,
            state="idle",
            poll_interval_ms=None,
            poll_interval_us=None,
            poll_requests_accepted={},
            poll_request_skips={},
            poll_deadline_misses={},
            poll_attempt_outcomes={},
            owner_identity_stable=None,
            evidence=None,
            finalization=None,
            error=None,
        ) if session is None else session.status()

    def _required_session(self) -> StationaryEncoderCaptureSession:
        with self._lock:
            session = self._session
        if session is None:
            raise RuntimeError("no stationary Encoder capture session exists")
        return session


def _finalization_dict(result: Phase1StudyEvidenceFinalization) -> dict[str, Any]:
    manifest = result.manifest
    return {
        "sealed": result.sealed,
        "complete": result.complete,
        "manifest_state": None if manifest is None else manifest.get("state"),
        "reasons": list(result.reasons),
    }
