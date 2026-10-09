"""Single-reader CAN response routing for the existing SLCAN owner."""

from __future__ import annotations

from collections import defaultdict, deque
from dataclasses import dataclass, field, replace
import math
import threading
import time
from typing import Callable

from gimbalctl.can.bus import SlcanBus
from gimbalctl.can.clock import MonotonicClock, SYSTEM_MONOTONIC_CLOCK
from gimbalctl.can.codec import decode_encoder, decode_speed, mks_command, validate_mks_reply
from gimbalctl.can.errors import CanProtocolError, CanReceiveOwnershipError, CanTimeout, GimbalCanError
from gimbalctl.can.frames import CanFrame, EncoderReading, SpeedReading


FrameSubscriber = Callable[[CanFrame, float], None]
FrameSender = Callable[[CanFrame, float], None]
DEFAULT_ONEWAY_READBACK_TIMEOUT_SECONDS = 0.25
DEFAULT_RESPONSE_QUARANTINE_SECONDS = 0.25


@dataclass(frozen=True)
class CanRxMetrics:
    running: bool
    received_frames: int
    invalid_frames: int
    unrelated_frames: int
    receive_errors: int
    transaction_errors: int
    subscriber_errors: int
    inbox_overwrites: int
    quarantined_frames: int
    active_quarantines: int
    last_receive_error: str | None


@dataclass
class _Transaction:
    node_id: int
    expected_code: int
    replies: list[CanFrame] = field(default_factory=list)
    first_reply_at: float | None = None
    request_started_at: float | None = None
    error: Exception | None = None


class CanRxDispatcher:
    """Own CAN reads once and route replies to transactions and subscribers.

    Synchronous ``SlcanBus`` read APIs delegate to this dispatcher while it
    runs. The dispatcher does not interpret encoder units or configure motor
    behavior; domain services subscribe to response frames.
    """

    def __init__(
        self,
        bus: SlcanBus,
        *,
        receive_timeout: float = 0.02,
        inbox_capacity: int = 256,
        response_quarantine_seconds: float = DEFAULT_RESPONSE_QUARANTINE_SECONDS,
        oneway_readback_timeout_seconds: float = DEFAULT_ONEWAY_READBACK_TIMEOUT_SECONDS,
        clock: MonotonicClock = SYSTEM_MONOTONIC_CLOCK,
        wait_timeout: Callable[[float], None] | None = None,
    ) -> None:
        if not math.isfinite(receive_timeout) or receive_timeout <= 0:
            raise ValueError("receive_timeout must be positive and finite")
        if isinstance(inbox_capacity, bool) or not isinstance(inbox_capacity, int) or inbox_capacity < 1:
            raise ValueError("inbox_capacity must be a positive integer")
        if not math.isfinite(response_quarantine_seconds) or response_quarantine_seconds <= 0:
            raise ValueError("response_quarantine_seconds must be positive and finite")
        if not math.isfinite(oneway_readback_timeout_seconds) or oneway_readback_timeout_seconds <= 0:
            raise ValueError("oneway_readback_timeout_seconds must be positive and finite")
        self.bus = bus
        self.receive_timeout = receive_timeout
        self.inbox_capacity = inbox_capacity
        self.response_quarantine_seconds = response_quarantine_seconds
        self.oneway_readback_timeout_seconds = oneway_readback_timeout_seconds
        self._clock = clock
        self._wait_timeout = wait_timeout
        self._condition = threading.Condition()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._started = False
        self._closing = False
        self._transactions: dict[tuple[int, int], _Transaction] = {}
        self._subscribers: dict[int, tuple[int | None, int | None, FrameSubscriber]] = {}
        self._next_subscriber_token = 1
        self._reserved_keys: dict[tuple[int, int], object] = {}
        self._frame_inboxes: dict[tuple[int, int], deque[CanFrame]] = defaultdict(
            lambda: deque(maxlen=inbox_capacity)
        )
        self._oneway_pending: dict[tuple[int, int], float] = {}
        # SERVO42D replies carry no request sequence. After an ambiguous
        # failure, keep the key unavailable long enough to discard delayed
        # replies instead of assigning them to a retry.
        self._response_quarantines: dict[tuple[int, int], float] = {}
        self._received_frames = 0
        self._invalid_frames = 0
        self._unrelated_frames = 0
        self._receive_errors = 0
        self._transaction_errors = 0
        self._subscriber_errors = 0
        self._inbox_overwrites = 0
        self._quarantined_frames = 0
        self._last_receive_error: str | None = None

    def __enter__(self) -> "CanRxDispatcher":
        self.start()
        return self

    def __exit__(self, exc_type: object, exc: object, _traceback: object) -> None:
        self.close()

    @property
    def running(self) -> bool:
        with self._condition:
            return self._started and self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        with self._condition:
            if self._started:
                return
            if self._closing:
                raise GimbalCanError("CAN RX dispatcher has already been closed")
            self.bus.claim_receive_owner(self)
            self._stop_event.clear()
            self._thread = threading.Thread(
                target=self._receive_loop,
                name="gimbal-can-rx",
                daemon=True,
            )
            self._started = True
            try:
                self._thread.start()
            except Exception:
                self._started = False
                self._thread = None
                self.bus.release_receive_owner(self)
                raise

    def close(self) -> None:
        with self._condition:
            if not self._started:
                self._closing = True
                return
            self._closing = True
            for transaction in self._transactions.values():
                transaction.error = CanReceiveOwnershipError("CAN RX dispatcher is closing")
            self._condition.notify_all()
        self._stop_event.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=max(0.5, self.receive_timeout * 4))
        if thread is not None and thread.is_alive():
            raise GimbalCanError("CAN RX dispatcher thread did not stop before the cleanup deadline")
        self.bus.release_receive_owner(self)
        with self._condition:
            self._started = False
            self._thread = None

    def subscribe(
        self,
        callback: FrameSubscriber,
        *,
        node_id: int | None = None,
        response_code: int | None = None,
    ) -> int:
        if node_id is not None and not 0 <= node_id <= 0x7FF:
            raise ValueError("node_id must be a standard 11-bit CAN ID")
        if response_code is not None and not 0 <= response_code <= 0xFF:
            raise ValueError("response_code must be an unsigned byte")
        with self._condition:
            token = self._next_subscriber_token
            self._next_subscriber_token += 1
            self._subscribers[token] = (node_id, response_code, callback)
            return token

    def unsubscribe(self, token: int) -> None:
        with self._condition:
            self._subscribers.pop(token, None)

    def reserve_response_key(self, node_id: int, response_code: int, owner: object) -> None:
        """Reserve an unsequenced stream key against synchronous transactions."""

        key = (node_id, response_code)
        with self._condition:
            if key in self._transactions:
                raise GimbalCanError(
                    f"CAN response transaction already pending for ID 0x{node_id:03x}, "
                    f"code 0x{response_code:02x}"
                )
            current = self._reserved_keys.get(key)
            if current is not None and current is not owner:
                raise CanReceiveOwnershipError(
                    f"CAN response ID 0x{node_id:03x} code 0x{response_code:02x} is already reserved"
                )
            self._reserved_keys[key] = owner

    def release_response_key(self, node_id: int, response_code: int, owner: object) -> None:
        key = (node_id, response_code)
        with self._condition:
            if self._reserved_keys.get(key) is not owner:
                raise CanReceiveOwnershipError("only the response-key owner may release it")
            del self._reserved_keys[key]

    def quarantine_response_key(self, node_id: int, response_code: int) -> None:
        """Quarantine a key after its caller rejects a semantically malformed reply.

        The dispatcher validates the common MKS envelope, while the command
        owner validates command-specific payload shape and meaning. This hook
        carries those later validation failures back into response routing.
        """

        if not 0 <= node_id <= 0x7FF:
            raise ValueError("node_id must be a standard 11-bit CAN ID")
        if not 0 <= response_code <= 0xFF:
            raise ValueError("response_code must be an unsigned byte")
        with self._condition:
            self._quarantine_key_locked((node_id, response_code), self._clock.monotonic(), 0.0)

    def request_many(
        self,
        frame: CanFrame,
        *,
        expected_code: int,
        timeout: float = 0.25,
        collect_window: float = 0.0,
        wait_for_quarantine: bool = False,
        send_frame: FrameSender | None = None,
    ) -> list[CanFrame]:
        """Send one query and await its responses without reading CAN here."""

        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("CAN response timeout must be positive and finite")
        if not math.isfinite(collect_window) or collect_window < 0:
            raise ValueError("CAN collect window must be finite and non-negative")
        self._require_running()
        key = (frame.arbitration_id, expected_code)
        with self._condition:
            self._wait_or_reject_quarantine_locked(
                key,
                timeout=timeout,
                wait=wait_for_quarantine,
            )
            if key in self._reserved_keys:
                raise GimbalCanError(
                    f"CAN response ID 0x{frame.arbitration_id:03x} code 0x{expected_code:02x} "
                    "is reserved for an unsequenced telemetry stream"
                )
            if key in self._transactions:
                raise GimbalCanError(
                    f"CAN response transaction already pending for ID 0x{frame.arbitration_id:03x}, "
                    f"code 0x{expected_code:02x}"
                )
            if key in self._oneway_pending:
                raise GimbalCanError(
                    f"a one-way CAN readback is already pending for ID 0x{frame.arbitration_id:03x}, "
                    f"code 0x{expected_code:02x}"
                )
            transaction = _Transaction(
                frame.arbitration_id,
                expected_code,
                request_started_at=self._clock.monotonic(),
            )
            self._transactions[key] = transaction

        send_attempted = False
        completed = False
        try:
            send_attempted = True
            if send_frame is None:
                self.bus.send(frame, timeout=min(timeout, 1.0))
            else:
                send_frame(frame, min(timeout, 1.0))
            deadline = self._clock.monotonic() + timeout
            with self._condition:
                while True:
                    if transaction.error is not None:
                        raise transaction.error
                    if transaction.replies:
                        if collect_window <= 0:
                            completed = True
                            return list(transaction.replies)
                        assert transaction.first_reply_at is not None
                        remaining = transaction.first_reply_at + collect_window - self._clock.monotonic()
                        if remaining <= 0:
                            completed = True
                            return list(transaction.replies)
                    else:
                        remaining = deadline - self._clock.monotonic()
                        if remaining <= 0:
                            raise CanTimeout(
                                f"no CAN response 0x{expected_code:02x} from ID 0x{frame.arbitration_id:03x}"
                            )
                    self._wait_for_timeout_locked(remaining)
                    if transaction.replies and collect_window <= 0:
                        completed = True
                        return list(transaction.replies)
        except Exception:
            with self._condition:
                self._transaction_errors += 1
            raise
        finally:
            with self._condition:
                self._transactions.pop(key, None)
                if send_attempted and not completed:
                    self._quarantine_key_locked(key, self._clock.monotonic(), timeout)

    def start_readback(self, node_id: int, *, expected_code: int, write_timeout: float) -> float:
        """Start the legacy one-way 0x31/0x32 query through the dispatcher."""

        if expected_code not in {0x31, 0x32}:
            raise ValueError("legacy asynchronous readback supports 0x31 and 0x32 only")
        self._require_running()
        key = (node_id, expected_code)
        with self._condition:
            now = self._clock.monotonic()
            self._expire_quarantine_locked(key, now)
            quarantine_until = self._response_quarantines.get(key)
            if quarantine_until is not None:
                remaining = quarantine_until - now
                raise CanTimeout(
                    f"CAN response ID 0x{node_id:03x} code 0x{expected_code:02x} is quarantined "
                    f"for {remaining:.3f}s after an ambiguous request"
                )
            if key in self._reserved_keys:
                raise GimbalCanError("response key is reserved by an active telemetry stream")
            pending_at = self._oneway_pending.get(key)
            if pending_at is not None:
                if self._frame_inboxes[key]:
                    return pending_at
                if now - pending_at < self.oneway_readback_timeout_seconds:
                    return pending_at
                self._oneway_pending.pop(key, None)
                self._quarantine_key_locked(key, now, self.oneway_readback_timeout_seconds)
                remaining = self._response_quarantines[key] - now
                raise CanTimeout(
                    f"one-way CAN readback ID 0x{node_id:03x} code 0x{expected_code:02x} "
                    f"timed out and is quarantined for {remaining:.3f}s"
                )
            if key in self._transactions:
                raise GimbalCanError("a synchronous CAN transaction is already using this response code")
            self._frame_inboxes[key].clear()
            requested_at = self._clock.monotonic()
            self._oneway_pending[key] = requested_at
        try:
            self.bus.send(CanFrame(node_id, mks_command(node_id, expected_code)), timeout=write_timeout)
        except Exception:
            with self._condition:
                self._oneway_pending.pop(key, None)
                self._quarantine_key_locked(key, self._clock.monotonic(), write_timeout)
            raise
        return requested_at

    def poll_speed_readback(self, node_id: int) -> SpeedReading | None:
        frame = self._pop_readback(node_id, 0x32)
        if frame is None:
            return None
        try:
            rpm = decode_speed(frame)
        except CanProtocolError:
            self.quarantine_response_key(node_id, 0x32)
            raise
        return SpeedReading(node_id, rpm, frame, time.time())

    def poll_encoder_readback(self, node_id: int) -> EncoderReading | None:
        frame = self._pop_readback(node_id, 0x31)
        if frame is None:
            return None
        try:
            axis = decode_encoder(frame)
        except CanProtocolError:
            self.quarantine_response_key(node_id, 0x31)
            raise
        return EncoderReading(node_id, axis, frame, time.time())

    def metrics(self) -> CanRxMetrics:
        with self._condition:
            now = self._clock.monotonic()
            for key in tuple(self._response_quarantines):
                self._expire_quarantine_locked(key, now)
            return CanRxMetrics(
                running=self._started and self._thread is not None and self._thread.is_alive(),
                received_frames=self._received_frames,
                invalid_frames=self._invalid_frames,
                unrelated_frames=self._unrelated_frames,
                receive_errors=self._receive_errors,
                transaction_errors=self._transaction_errors,
                subscriber_errors=self._subscriber_errors,
                inbox_overwrites=self._inbox_overwrites,
                quarantined_frames=self._quarantined_frames,
                active_quarantines=len(self._response_quarantines),
                last_receive_error=self._last_receive_error,
            )

    def _receive_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                frame = self.bus.receive(self.receive_timeout, owner=self)
            except Exception as error:
                with self._condition:
                    self._receive_errors += 1
                    self._last_receive_error = str(error)
                if self._stop_event.wait(min(0.1, self.receive_timeout)):
                    break
                continue
            if frame is None:
                continue
            received_at = self._clock.monotonic()
            with self._condition:
                self._received_frames += 1
            self._dispatch(frame, received_at)

    def _dispatch(self, frame: CanFrame, received_at: float) -> None:
        code = frame.data[0] if frame.data else None
        if code is None:
            self._record_invalid(frame, CanProtocolError("empty CAN payload"))
            return
        try:
            validate_mks_reply(frame, code)
        except CanProtocolError as error:
            self._record_invalid(frame, error)
            return

        key = (frame.arbitration_id, code)
        callbacks: list[FrameSubscriber] = []
        with self._condition:
            self._expire_quarantine_locked(key, received_at)
            quarantined = key in self._response_quarantines
            transaction = None if quarantined else self._transactions.get(key)
            if transaction is not None:
                transaction.replies.append(replace(
                    frame,
                    received_at_monotonic=received_at,
                    request_started_at_monotonic=transaction.request_started_at,
                ))
                if transaction.first_reply_at is None:
                    transaction.first_reply_at = received_at
            if quarantined:
                self._quarantined_frames += 1
            if not quarantined and code in {0x31, 0x32} and key in self._oneway_pending:
                if received_at - self._oneway_pending[key] >= self.oneway_readback_timeout_seconds:
                    self._oneway_pending.pop(key, None)
                    self._quarantine_key_locked(key, received_at, self.oneway_readback_timeout_seconds)
                    self._quarantined_frames += 1
                    quarantined = True
                else:
                    inbox = self._frame_inboxes[key]
                    before = len(inbox)
                    inbox.append(replace(
                        frame,
                        received_at_monotonic=received_at,
                        request_started_at_monotonic=self._oneway_pending[key],
                    ))
                    if len(inbox) == inbox.maxlen and before == inbox.maxlen:
                        self._inbox_overwrites += 1

            if not quarantined:
                callbacks = [
                    callback
                    for node_id, response_code, callback in self._subscribers.values()
                    if (node_id is None or node_id == frame.arbitration_id)
                    and (response_code is None or response_code == code)
                ]
            if transaction is None and not callbacks and not quarantined:
                self._unrelated_frames += 1
            self._condition.notify_all()

        for callback in callbacks:
            try:
                callback(frame, received_at)
            except Exception as error:
                with self._condition:
                    self._subscriber_errors += 1
                    self._last_receive_error = f"subscriber failed: {error}"

    def _record_invalid(self, frame: CanFrame, error: Exception) -> None:
        with self._condition:
            self._invalid_frames += 1
            self._last_receive_error = str(error)
            transaction = self._transactions.get(
                (frame.arbitration_id, frame.data[0] if frame.data else -1)
            )
            if transaction is not None:
                transaction.error = error
            self._condition.notify_all()

    def _pop_readback(self, node_id: int, code: int) -> CanFrame | None:
        key = (node_id, code)
        with self._condition:
            inbox = self._frame_inboxes[key]
            if not inbox:
                pending_at = self._oneway_pending.get(key)
                if (
                    pending_at is not None
                    and self._clock.monotonic() - pending_at >= self.oneway_readback_timeout_seconds
                ):
                    self._oneway_pending.pop(key, None)
                    self._quarantine_key_locked(key, self._clock.monotonic(), self.oneway_readback_timeout_seconds)
                return None
            frame = inbox.popleft()
            self._oneway_pending.pop(key, None)
            return frame

    def _wait_or_reject_quarantine_locked(
        self,
        key: tuple[int, int],
        *,
        timeout: float,
        wait: bool,
    ) -> None:
        deadline = self._clock.monotonic() + timeout
        while True:
            now = self._clock.monotonic()
            self._expire_quarantine_locked(key, now)
            quarantine_until = self._response_quarantines.get(key)
            if quarantine_until is None:
                return
            remaining = quarantine_until - now
            if not wait:
                raise CanTimeout(
                    f"CAN response ID 0x{key[0]:03x} code 0x{key[1]:02x} is quarantined "
                    f"for {remaining:.3f}s after an ambiguous request"
                )
            wait_remaining = deadline - now
            if wait_remaining <= 0:
                raise CanTimeout(
                    f"timed out waiting for CAN response ID 0x{key[0]:03x} "
                    f"code 0x{key[1]:02x} quarantine to expire"
                )
            self._wait_for_timeout_locked(min(remaining, wait_remaining))

    def _wait_for_timeout_locked(self, timeout: float) -> None:
        """Block until notified/timeout, independently of the logical clock.

        Production uses Condition.wait so RX notifications wake a transaction
        immediately. Tests may inject a waiter that advances a fake monotonic
        clock; it is invoked with the dispatcher condition held and must return
        after the requested logical wait interval.
        """

        if self._wait_timeout is None:
            self._condition.wait(timeout)
        else:
            self._wait_timeout(timeout)

    def _quarantine_key_locked(
        self,
        key: tuple[int, int],
        now: float,
        request_timeout: float,
    ) -> None:
        duration = max(self.response_quarantine_seconds, request_timeout)
        self._response_quarantines[key] = max(
            self._response_quarantines.get(key, 0.0),
            now + duration,
        )
        self._frame_inboxes[key].clear()
        self._condition.notify_all()

    def _expire_quarantine_locked(self, key: tuple[int, int], now: float) -> None:
        quarantine_until = self._response_quarantines.get(key)
        if quarantine_until is not None and now >= quarantine_until:
            self._response_quarantines.pop(key, None)

    def _require_running(self) -> None:
        with self._condition:
            closing = self._closing
        if closing or not self.running:
            raise GimbalCanError("CAN RX dispatcher is not running")
