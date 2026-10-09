"""Finalize and verify one Phase 1 archive after its producers have stopped."""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
import threading
import time
from typing import Any, Literal, Mapping

from gimbalctl.phase1.archive.store import Phase1StudyArchive
from gimbalctl.phase1.archive.verification import verify_phase1_study_archive
from gimbalctl.phase1.encoder.capture import EncoderCaptureResult


# These are completed study verdicts from the frozen Phase 1 contract. They
# describe what the search established, not whether the evidence archive is
# durable and loss-free.
COMPLETED_STUDY_OUTCOMES = frozenset(
    {
        "fastest_reproducible_t_ref",
        "fastest_within_tested_floor",
        "candidate_limit_reached",
        "no_qualified_update_rate",
        "insufficient_feedback",
        "insufficient_command_samples",
        "phase1_single_candidate_completed",
        "rate_qualification_completed",
    }
)
STATIONARY_ENCODER_CAPTURE_COMPLETED = "stationary_encoder_capture_completed"


@dataclass(frozen=True, slots=True)
class Phase1StudyArchiveSeal:
    sealed: bool
    complete: bool
    manifest: Mapping[str, Any] | None
    reasons: tuple[str, ...]


class Phase1StudyArchiveSealer:
    """Own archive finalization, persisted readback, and integrity checks.

    The sealer never starts or waits for a capture producer. Callers must first
    close capture and confirm motion cleanup. If the archive writer misses its
    deadline, ``seal`` returns unsealed and can be retried after it drains.
    """

    def __init__(
        self,
        archive: Phase1StudyArchive,
        *,
        session_id: str,
        finalize_timeout_seconds: float = 10.0,
    ) -> None:
        self.archive = archive
        self.session_id = session_id
        self.finalize_timeout_seconds = finalize_timeout_seconds
        self._lock = threading.Lock()
        self._close_event_attempted = False
        self._requested_outcome: str | None = None
        self._requested_state: Literal["complete", "partial"] | None = None
        self._requested_reason: str | None = None
        self._requested_reasons: tuple[str, ...] = ()
        self._requested_metadata: dict[str, object] | None = None
        self._result: Phase1StudyArchiveSeal | None = None

    def seal(
        self,
        *,
        session_outcome: str,
        capture_result: EncoderCaptureResult | None,
        capture_reasons: tuple[str, ...] = (),
        stationary_encoder_capture: bool = False,
        stationary_encoder_capture_required_axes: tuple[int, ...] = (),
        session_metadata: Mapping[str, object] | None = None,
    ) -> Phase1StudyArchiveSeal:
        """Seal evidence, returning incomplete until all durable checks pass."""

        if not isinstance(session_outcome, str) or not session_outcome:
            raise ValueError("session_outcome must be a non-empty string")
        if stationary_encoder_capture and session_outcome != STATIONARY_ENCODER_CAPTURE_COMPLETED:
            raise ValueError("stationary evidence completion requires its explicit outcome")
        if stationary_encoder_capture and not stationary_encoder_capture_required_axes:
            raise ValueError("stationary evidence completion requires configured axes")
        with self._lock:
            if self._result is not None:
                return self._result
            if self._requested_state is None:
                self._requested_outcome = session_outcome
                self._requested_metadata = None if session_metadata is None else dict(session_metadata)
                reasons = list(capture_reasons)
                if capture_result is None:
                    reasons.append("Encoder capture did not start or has no close result")
                else:
                    reasons.extend(capture_result.incomplete_reasons)
                    if stationary_encoder_capture:
                        samples_by_axis = capture_result.samples_accepted_by_axis
                        for axis in stationary_encoder_capture_required_axes:
                            if samples_by_axis.get(axis, 0) < 1:
                                reasons.append(
                                    f"no archived 0x35 response sample for configured axis {axis}"
                                )
                    if capture_result.fatal_error is not None:
                        reasons.append(capture_result.fatal_error)
                    if not capture_result.closed:
                        reasons.append("Encoder capture was not closed before archive sealing")
                reasons = list(dict.fromkeys(reasons))
                complete_requested = (
                    (
                        session_outcome in COMPLETED_STUDY_OUTCOMES
                        or (
                            stationary_encoder_capture
                            and session_outcome == STATIONARY_ENCODER_CAPTURE_COMPLETED
                        )
                    )
                    and capture_result is not None
                    and capture_result.complete
                    and not reasons
                )
                self._requested_state = "complete" if complete_requested else "partial"
                if not complete_requested and not reasons:
                    reasons.append(f"motion study ended with outcome {session_outcome}")
                self._requested_reasons = tuple(reasons)
                self._requested_reason = "; ".join(self._requested_reasons) if reasons else None
            elif session_outcome != self._requested_outcome:
                raise RuntimeError("archive finalization retry must preserve its original session outcome")
            elif (None if session_metadata is None else dict(session_metadata)) != self._requested_metadata:
                raise RuntimeError("archive finalization retry must preserve its original session metadata")

            if not self._close_event_attempted:
                try:
                    self.archive.append_event(
                        "encoder_capture_closed",
                        monotonic_ns=time.monotonic_ns(),
                        data={
                            "schema": "phase1.encoder_capture_closed.v1",
                            "session_outcome": self._requested_outcome,
                            "capture_started": capture_result is not None and capture_result.started,
                            "capture_closed": capture_result is not None and capture_result.closed,
                            "samples_accepted_by_archive": (
                                0 if capture_result is None else capture_result.samples_accepted_by_archive
                            ),
                        },
                    )
                except Exception:
                    # Queue loss is reflected by archive counters; this session
                    # must remain partial even if the writer accepts no marker.
                    self._requested_state = "partial"
                    marker_reason = "could not queue Encoder capture close event"
                    self._requested_reasons = tuple(dict.fromkeys((*self._requested_reasons, marker_reason)))
                    self._requested_reason = "; ".join(
                        self._requested_reasons
                    )
                self._close_event_attempted = True

            try:
                finalize_kwargs: dict[str, Any] = {
                    "state": self._requested_state,
                    "reason": self._requested_reason,
                    "timeout_seconds": self.finalize_timeout_seconds,
                }
                if self._requested_metadata is not None:
                    finalize_kwargs["session_metadata"] = self._requested_metadata
                returned = self.archive.finalize(**finalize_kwargs)
            except TimeoutError as error:
                return Phase1StudyArchiveSeal(
                    sealed=False,
                    complete=False,
                    manifest=None,
                    reasons=(f"archive finalization timed out: {error}",),
                )
            except Exception as error:
                returned = None
                failure = f"archive finalization failed: {type(error).__name__}: {error}"
            else:
                failure = None

            persisted = self._read_manifest(self.archive.directory / "manifest.json")
            reasons = list(self._requested_reasons)
            if failure is not None:
                reasons.append(failure)
            if returned is not None and persisted is None:
                reasons.append("archive finalize returned without a readable persisted manifest")
            elif returned is not None and persisted is not None and dict(returned) != dict(persisted):
                reasons.append("archive finalize result differs from the persisted manifest")
            actual_state = self._requested_state
            reasons.extend(verify_phase1_study_archive(
                persisted,
                session_id=self.session_id,
                directory=self.archive.directory,
                capture_result=capture_result,
                expected_state=actual_state,
            ))
            sealed = (
                persisted is not None
                and not self.archive.writer_running
                and not self.archive.finalization_failed
            )
            if self.archive.finalization_failed and not reasons:
                reasons.append("archive reports a terminal metadata I/O failure")
            complete = (
                sealed
                and self._requested_state == "complete"
                and failure is None
                and returned is not None
                and not reasons
            )
            result = Phase1StudyArchiveSeal(
                sealed=sealed,
                complete=complete,
                manifest=persisted,
                reasons=tuple(dict.fromkeys(reasons)),
            )
            if sealed:
                self._result = result
            return result

    @staticmethod
    def _read_manifest(path: Path) -> Mapping[str, Any] | None:
        try:
            value = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return None
        return value if isinstance(value, Mapping) else None
