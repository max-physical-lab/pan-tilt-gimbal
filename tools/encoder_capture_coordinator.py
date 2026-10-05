"""Coordinate admission and cleanup across stationary Encoder capture modes.

The polling and auto-return capture engines own sampling and evidence. This
coordinator owns their shared reservation and ensures the existing CAN owner
stays available until workers, archive sealing, and auto-return cleanup finish.
"""

from __future__ import annotations

from contextlib import AbstractContextManager
from dataclasses import dataclass
import threading
from typing import Any, Callable, Mapping, Protocol


class CaptureSnapshot(Protocol):
    def as_dict(self) -> dict[str, Any]: ...


class PollCapturePort(Protocol):
    def start(
        self,
        poll_interval_ms: int | None = None,
        *,
        poll_interval_us: int | None = None,
    ) -> CaptureSnapshot: ...

    def status(self) -> CaptureSnapshot: ...
    def cancel(self) -> CaptureSnapshot: ...
    def finalize(self) -> CaptureSnapshot: ...
    def request_cancel_for_control_stop(self) -> CaptureSnapshot: ...
    def request_cancel_for_shutdown(self) -> CaptureSnapshot: ...


class AutoReturnCapturePort(Protocol):
    def start(self, *, period_ms: int) -> CaptureSnapshot: ...
    def status(self) -> CaptureSnapshot: ...
    def cancel(self) -> CaptureSnapshot: ...
    def finalize(self) -> CaptureSnapshot: ...
    def request_cancel_for_control_stop(self) -> CaptureSnapshot: ...


class CommandGate(Protocol):
    def __enter__(self) -> object: ...
    def __exit__(self, exc_type: object, exc: object, traceback: object) -> bool | None: ...


EventRecorder = Callable[..., Any]


@dataclass(frozen=True, slots=True)
class EncoderCaptureCoordinatorPorts:
    """Narrow collaborators for cross-mode capture coordination."""

    motor_command_gate: AbstractContextManager[Any]
    polling_capture: Callable[[], PollCapturePort]
    auto_return_capture: Callable[[], AutoReturnCapturePort]
    record_event: EventRecorder


class EncoderCaptureCoordinator:
    """Own the shared reservation and finalization boundary for Encoder capture."""

    def __init__(self, ports: EncoderCaptureCoordinatorPorts) -> None:
        self._ports = ports
        self._state_lock = threading.Lock()
        self._reserved = False
        self._mode: str | None = None
        self._finalizer_lock = threading.Lock()
        self._finalizer_thread: threading.Thread | None = None
        self._finalizer_source = "emergency_stop"
        self._finalizer_request_error: str | None = None

    @property
    def finalizer_thread(self) -> threading.Thread | None:
        """Expose the archival worker for bounded shutdown coordination."""

        with self._finalizer_lock:
            return self._finalizer_thread

    def is_reserved(self) -> bool:
        with self._state_lock:
            return self._reserved

    def set_reservation_for_compatibility(self, reserved: bool) -> None:
        """Keep the old ApiState private field as a thin compatibility view."""

        with self._state_lock:
            self._reserved = bool(reserved)
            self._mode = None if not reserved else self._mode

    def start_polling(
        self,
        poll_interval_ms: int | None = None,
        *,
        poll_interval_us: int | None = None,
    ) -> dict[str, Any]:
        if poll_interval_ms is not None and poll_interval_us is not None:
            raise ValueError("provide only one of poll_interval_ms or poll_interval_us")
        with self._ports.motor_command_gate:
            capture = self._claim("polling")
            try:
                if poll_interval_us is not None:
                    snapshot = capture.start(poll_interval_us=poll_interval_us)
                elif poll_interval_ms is not None:
                    snapshot = capture.start(poll_interval_ms=poll_interval_ms)
                else:
                    snapshot = capture.start()
                return snapshot.as_dict()
            except Exception:
                self._release_if_safe("polling", capture, allow_no_evidence=True)
                raise

    def start_auto_return(self, period_ms: int = 50) -> dict[str, Any]:
        with self._ports.motor_command_gate:
            capture = self._claim("auto_return")
            try:
                return capture.start(period_ms=period_ms).as_dict()
            except Exception:
                self._release_if_safe("auto_return", capture, allow_no_evidence=True)
                raise

    def finish_polling(
        self,
        *,
        cancel: bool,
        emergency_stop: bool = False,
    ) -> dict[str, Any]:
        with self._ports.motor_command_gate:
            capture = self._ports.polling_capture()
            if emergency_stop:
                capture.request_cancel_for_control_stop()
        snapshot = capture.cancel() if cancel or emergency_stop else capture.finalize()
        result = snapshot.as_dict()
        self._release_if_safe("polling", capture, result)
        return result

    def finish_auto_return(self, *, cancel: bool) -> dict[str, Any]:
        capture = self._ports.auto_return_capture()
        snapshot = capture.cancel() if cancel else capture.finalize()
        result = snapshot.as_dict()
        self._release_if_safe("auto_return", capture, result)
        return result

    def experiment_conflict(self) -> dict[str, str] | None:
        with self._ports.motor_command_gate:
            if self.is_reserved():
                return {
                    "status": "error",
                    "message": (
                        "stationary Encoder capture owns CAN polling; finish or cancel it "
                        "before starting a motion experiment"
                    ),
                }
        return None

    def request_cancel_for_stop(self, *, source: str = "emergency_stop") -> None:
        """Request capture stop promptly, then archive on a separate worker."""

        request_error: str | None = None
        with self._ports.motor_command_gate:
            if not self.is_reserved():
                return
            mode = self._active_mode()
            capture = (
                self._ports.auto_return_capture()
                if mode == "auto_return"
                else self._ports.polling_capture()
            )
            try:
                if source == "service_shutdown" and mode == "polling":
                    capture.request_cancel_for_shutdown()
                else:
                    capture.request_cancel_for_control_stop()
            except Exception as error:
                request_error = f"{type(error).__name__}: {error}"

        with self._finalizer_lock:
            self._finalizer_request_error = request_error
            self._finalizer_source = source
            worker = self._finalizer_thread
            if worker is not None and worker.is_alive():
                return
            self._finalizer_thread = threading.Thread(
                target=self._finalize_after_stop,
                name="stationary-encoder-emergency-finalizer",
                daemon=False,
            )
            self._finalizer_thread.start()

    def owner_close_blocked(self) -> bool:
        """Keep the CAN owner until an owned capture is safe to tear down."""

        worker = self.finalizer_thread
        if worker is not None and worker.is_alive():
            return True
        with self._state_lock:
            reserved = self._reserved
            reserved_mode = self._mode
        if reserved and reserved_mode is None:
            return True
        try:
            captures = (
                ("polling", self._ports.polling_capture()),
                ("auto_return", self._ports.auto_return_capture()),
            )
        except Exception:
            return True
        for mode, capture in captures:
            try:
                state = capture.status().as_dict()
            except Exception:
                return True
            evidence = state.get("evidence")
            is_reserved_capture = reserved and reserved_mode == mode
            if is_reserved_capture:
                if not isinstance(evidence, Mapping):
                    return True
                if evidence.get("workers_running") is not False:
                    return True
                if mode == "polling" and evidence.get("poll_worker_running") is not False:
                    return True
                finalization = state.get("finalization")
                if not isinstance(finalization, Mapping) or finalization.get("sealed") is not True:
                    return True
                if mode == "auto_return":
                    acknowledged = state.get("disable_acknowledged")
                    if (
                        not isinstance(acknowledged, Mapping)
                        or not acknowledged
                        or not all(value is True for value in acknowledged.values())
                    ):
                        return True
                continue
            if evidence is None:
                continue
            if not isinstance(evidence, Mapping) or evidence.get("workers_running") is not False:
                return True
            if mode == "polling" and evidence.get("poll_worker_running") is not False:
                return True
        return False

    def _claim(self, mode: str) -> PollCapturePort | AutoReturnCapturePort:
        with self._state_lock:
            if self._reserved:
                raise RuntimeError(f"a stationary Encoder capture already owns {self._resource(mode)}")
            # Resolve the dynamic port before publishing ownership. A getter may
            # fail during composition/reload; that must not strand admission.
            capture = (
                self._ports.polling_capture()
                if mode == "polling"
                else self._ports.auto_return_capture()
            )
            self._reserved = True
            self._mode = mode
        return capture

    def _active_mode(self) -> str | None:
        with self._state_lock:
            mode = self._mode
        if mode is not None:
            return mode
        try:
            auto = self._ports.auto_return_capture().status().as_dict()
            if _auto_return_requires_finish(auto):
                return "auto_return"
        except Exception:
            return "auto_return"
        return "polling"

    def _release_if_safe(
        self,
        mode: str,
        capture: PollCapturePort | AutoReturnCapturePort,
        result: Mapping[str, Any] | None = None,
        *,
        allow_no_evidence: bool = False,
    ) -> None:
        if result is None:
            try:
                result = capture.status().as_dict()
            except Exception:
                return
        if not _capture_cleanup_confirmed(
            mode, result, allow_no_evidence=allow_no_evidence
        ):
            return
        with self._ports.motor_command_gate:
            with self._state_lock:
                if self._mode not in {None, mode}:
                    return
                self._reserved = False
                self._mode = None

    def _finalize_after_stop(self) -> None:
        source = self._finalizer_source
        mode: str | None = None
        try:
            mode = self._active_mode()
            if mode == "auto_return":
                capture = self.finish_auto_return(cancel=True)
            else:
                capture = self.finish_polling(cancel=True)
            request_error = self._finalizer_request_error
            if request_error is not None:
                self._record_finalizer_event(
                    "stationary_capture_cancel_request_failed",
                    source=f"{source}_background_finalizer",
                    reason=request_error,
                    details={"capture": capture, "motor_stop_will_continue": True},
                )
        except Exception as error:
            self._record_finalizer_event(
                "stationary_capture_cancel_finalize_failed",
                source=f"{source}_background_finalizer",
                reason=f"{type(error).__name__}: {error}",
                details={
                    "capture": self._capture_status_snapshot(mode),
                    "owner_retained": self.is_reserved(),
                },
            )

    def _capture_status_snapshot(self, mode: str | None) -> dict[str, Any]:
        """Preserve the failing capture's latest status in the event journal."""

        try:
            active_mode = mode or self._active_mode()
            capture = (
                self._ports.auto_return_capture()
                if active_mode == "auto_return"
                else self._ports.polling_capture()
            )
            return capture.status().as_dict()
        except Exception as error:
            return {
                "status_error": f"{type(error).__name__}: {error}",
                "capture_mode": mode,
            }

    def _record_finalizer_event(self, event: str, **kwargs: Any) -> None:
        try:
            self._ports.record_event(event, **kwargs)
        except Exception:
            pass

    @staticmethod
    def _resource(mode: str) -> str:
        return "CAN polling" if mode == "polling" else "CAN feedback"


def _auto_return_requires_finish(capture: Mapping[str, Any]) -> bool:
    return capture.get("state") in {
        "configuring", "capturing", "finalizing", "finalization_pending"
    } or (
        capture.get("session_id") is not None
        and not all(capture.get("disable_acknowledged", {}).values())
    )


def _capture_cleanup_confirmed(
    mode: str,
    capture: Mapping[str, Any],
    *,
    allow_no_evidence: bool = False,
) -> bool:
    evidence = capture.get("evidence")
    if evidence is None:
        if not allow_no_evidence:
            return False
        if mode == "polling":
            return True
        configured = capture.get("configuration_acknowledged")
        disabled = capture.get("disable_acknowledged")
        if (
            (not isinstance(configured, Mapping) or not configured)
            and (not isinstance(disabled, Mapping) or not disabled)
        ):
            return True
        return (
            isinstance(disabled, Mapping)
            and bool(disabled)
            and all(value is True for value in disabled.values())
        )
    if not isinstance(evidence, Mapping):
        return False
    finalization = capture.get("finalization")
    if not isinstance(finalization, Mapping) or finalization.get("sealed") is not True:
        return False
    if evidence.get("workers_running") is not False:
        return False
    if mode == "polling" and evidence.get("poll_worker_running") is not False:
        return False
    if mode == "auto_return":
        acknowledged = capture.get("disable_acknowledged")
        return (
            isinstance(acknowledged, Mapping)
            and bool(acknowledged)
            and all(value is True for value in acknowledged.values())
        )
    return True
