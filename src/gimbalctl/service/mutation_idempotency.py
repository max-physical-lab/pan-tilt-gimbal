"""Owner-bound idempotency for motor-control mutations.

The HTTP API and local control RPC share this gate so both transports apply
the same owner epoch, timestamp, payload fingerprint, replay cache, and
in-flight request rules.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass
from typing import Any, Callable


REQUEST_ID_PATTERN = re.compile(r"^[A-Za-z0-9._:-]{8,128}$")
MUTATION_REQUEST_ID_PATTERN = re.compile(
    r"^([a-f0-9]{32})\.([0-9a-z]{8,12})\.([a-f0-9]{32}|[a-f0-9]{8}-[a-f0-9]{4}-[a-f0-9]{4}-[a-f0-9]{4}-[a-f0-9]{12})$"
)
IDEMPOTENCY_CACHE_LIMIT = 512
IDEMPOTENCY_CACHE_TTL_SECONDS = 16 * 60.0
IDEMPOTENCY_INFLIGHT_WAIT_SECONDS = 30.0
IDEMPOTENCY_MAX_KEY_AGE_MS = 15 * 60 * 1000
IDEMPOTENCY_MAX_FUTURE_SKEW_MS = 2 * 60 * 1000
MAX_REQUEST_WAIT_SECONDS = 60.0  # refuses milliseconds sent as seconds, which would switch the deadline off
IDEMPOTENCY_SEEN_BUCKET_MS = 5 * 60 * 1000
IDEMPOTENCY_SEEN_BUCKETS = 5
IDEMPOTENCY_SEEN_FILTER_BITS_PER_BUCKET = 2 * 1024 * 1024 * 8
IDEMPOTENCY_SEEN_FILTER_HASHES = 7


@dataclass
class _InflightMutation:
    fingerprint: str
    completed: threading.Event
    response: Any | None = None


@dataclass(frozen=True)
class MutationClaim:
    """Reservation for one new operation; callers must complete it once."""

    request_id: str
    fingerprint: str


@dataclass(frozen=True)
class MutationDecision:
    """Either an owner claim or a response that must be replayed as-is."""

    claim: MutationClaim | None = None
    response: Any | None = None


class _SeenMutationIds:
    """Bounded-memory, fail-closed record of IDs seen during their key window."""

    def __init__(
        self,
        *,
        bit_count: int = IDEMPOTENCY_SEEN_FILTER_BITS_PER_BUCKET,
        hash_count: int = IDEMPOTENCY_SEEN_FILTER_HASHES,
        bucket_ms: int = IDEMPOTENCY_SEEN_BUCKET_MS,
        retained_buckets: int = IDEMPOTENCY_SEEN_BUCKETS,
    ) -> None:
        if bit_count < 8 or hash_count < 1:
            raise ValueError("seen-ID filter dimensions must be positive")
        if bucket_ms < 1 or retained_buckets < 1:
            raise ValueError("seen-ID filter window must be positive")
        self._bit_count = bit_count
        self._hash_count = hash_count
        self._bucket_ms = bucket_ms
        self._retained_buckets = retained_buckets
        self._filters: dict[int, bytearray] = {}

    def contains(self, request_id: str, request_timestamp_ms: int, now_ms: int) -> bool:
        self._prune(now_ms // self._bucket_ms)
        bits = self._filters.get(request_timestamp_ms // self._bucket_ms)
        if bits is None:
            return False
        return all(self._get(bits, index) for index in self._indices(request_id))

    def add(self, request_id: str, request_timestamp_ms: int, now_ms: int) -> None:
        current_bucket = now_ms // self._bucket_ms
        self._prune(current_bucket)
        key_bucket = request_timestamp_ms // self._bucket_ms
        bits = self._filters.setdefault(key_bucket, bytearray((self._bit_count + 7) // 8))
        for index in self._indices(request_id):
            bits[index >> 3] |= 1 << (index & 7)

    def _prune(self, current_bucket: int) -> None:
        oldest = current_bucket - self._retained_buckets + 1
        for bucket in tuple(self._filters):
            if bucket < oldest or bucket > current_bucket + 1:
                del self._filters[bucket]

    @staticmethod
    def _get(bits: bytearray, index: int) -> bool:
        return bool(bits[index >> 3] & (1 << (index & 7)))

    def _indices(self, request_id: str):
        digest = hashlib.blake2b(request_id.encode("ascii"), digest_size=16).digest()
        first = int.from_bytes(digest[:8], "big")
        second = int.from_bytes(digest[8:], "big") | 1
        for ordinal in range(self._hash_count):
            yield (first + ordinal * second) % self._bit_count


def _parse_mutation_request_id(request_id: str) -> tuple[str, int] | None:
    match = MUTATION_REQUEST_ID_PATTERN.fullmatch(request_id)
    if match is None:
        return None
    try:
        timestamp_ms = int(match.group(2), 36)
    except ValueError:
        return None
    return match.group(1), timestamp_ms


def validate_request_id(request_id: object) -> str:
    if not isinstance(request_id, str) or not REQUEST_ID_PATTERN.fullmatch(request_id):
        raise ValueError("request_id must contain 8-128 safe characters")
    return request_id


def validate_idempotency_key(key: object) -> str:
    if not isinstance(key, str) or not REQUEST_ID_PATTERN.fullmatch(key):
        raise ValueError("Idempotency-Key must contain 8-128 safe characters")
    return key


def request_wait_seconds(payload: dict[str, Any]) -> float:
    """How long the sender of a command that can start motion waits for the answer."""

    wait = payload.get("wait_seconds")
    if isinstance(wait, bool) or not isinstance(wait, (int, float)) or not math.isfinite(wait) or not 0 < wait <= MAX_REQUEST_WAIT_SECONDS:
        raise ValueError(
            f"wait_seconds must say how long the sender waits for the answer: above 0, at most {MAX_REQUEST_WAIT_SECONDS:g}"
        )
    return float(wait)


def request_deadline(request_id: str, payload: dict[str, Any]) -> float:
    """The moment on this process's monotonic clock at which the sender gives the request up.

    The time already spent on the way comes from the stamp in the mutation key, which senders take from this
    process's own clock; a stamp from the future counts as sent just now.
    """

    wait = request_wait_seconds(payload)
    parsed = _parse_mutation_request_id(request_id)
    if parsed is None:
        raise ValueError("a command that can start motion needs a mutation key with its timestamp")
    return time.monotonic() + wait - max(0.0, time.time() - parsed[1] / 1000.0)


def canonical_request_fingerprint(
    operation: str,
    payload: dict[str, Any],
    *,
    payload_label: str = "mutation payload",
) -> str:
    try:
        canonical = json.dumps(
            {"operation": operation, "payload": payload},
            ensure_ascii=False,
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
        ).encode("utf-8")
    except (TypeError, ValueError) as error:
        raise ValueError(f"{payload_label} must be finite JSON data") from error
    return hashlib.sha256(canonical).hexdigest()


class MutationIdempotencyGate:
    """Validate keys and serialize/replay one mutation per owner epoch."""

    def __init__(
        self,
        owner_instance_id: str,
        *,
        seen_mutations: _SeenMutationIds | None = None,
        monotonic: Callable[[], float] = time.monotonic,
        epoch_milliseconds: Callable[[], int] | None = None,
    ) -> None:
        if not isinstance(owner_instance_id, str) or not re.fullmatch(r"[0-9a-f]{32}", owner_instance_id):
            raise ValueError("mutation gate owner must be a 32-character process instance ID")
        self.owner_instance_id = owner_instance_id
        self._monotonic = monotonic
        self._epoch_milliseconds = epoch_milliseconds or (lambda: time.time_ns() // 1_000_000)
        self.cache: OrderedDict[str, tuple[float, str, Any]] = OrderedDict()
        self.inflight: dict[str, _InflightMutation] = {}
        self.seen_mutations = seen_mutations or _SeenMutationIds()
        self.dedupe_lock = threading.Lock()

    def begin(
        self,
        request_id: str,
        operation: str,
        payload: dict[str, Any],
        response_factory: Callable[[int, dict[str, Any]], Any],
    ) -> MutationDecision:
        validate_idempotency_key(request_id)
        parsed = _parse_mutation_request_id(request_id)
        if parsed is None:
            return MutationDecision(
                response=response_factory(
                    400,
                    {
                        "status": "error",
                        "message": "mutation Idempotency-Key must bind a control-owner epoch, timestamp, and unique nonce",
                    },
                )
            )
        request_owner_id, request_timestamp_ms = parsed
        if request_owner_id != self.owner_instance_id:
            return MutationDecision(
                response=response_factory(
                    409,
                    {
                        "status": "error",
                        "error": "stale_control_owner",
                        "outcome_unknown": True,
                        "retry_requires_new_key": True,
                        "control_owner_instance_id": self.owner_instance_id,
                        "message": "this mutation key belongs to a different control-owner process; inspect current state before issuing a new action",
                    },
                )
            )
        now_epoch_ms = self._epoch_milliseconds()
        key_age_ms = now_epoch_ms - request_timestamp_ms
        if key_age_ms > IDEMPOTENCY_MAX_KEY_AGE_MS:
            return MutationDecision(
                response=response_factory(
                    409,
                    {
                        "status": "unknown",
                        "error": "expired_mutation_key",
                        "outcome_unknown": True,
                        "retry_requires_new_key": True,
                        "message": "this mutation key is older than the reconciliation window; inspect current state before issuing a new action",
                    },
                )
            )
        if key_age_ms < -IDEMPOTENCY_MAX_FUTURE_SKEW_MS:
            return MutationDecision(
                response=response_factory(
                    400,
                    {"status": "error", "message": "mutation key timestamp is too far in the future"},
                )
            )

        fingerprint = canonical_request_fingerprint(operation, payload)
        claim, response = self._begin_fingerprint(
            request_id,
            fingerprint,
            request_timestamp_ms,
            now_epoch_ms,
            response_factory,
        )
        return MutationDecision(claim=claim, response=response)

    def _begin_fingerprint(
        self,
        request_id: str,
        fingerprint: str,
        request_timestamp_ms: int,
        now_epoch_ms: int,
        response_factory: Callable[[int, dict[str, Any]], Any],
    ) -> tuple[MutationClaim | None, Any | None]:
        while True:
            with self.dedupe_lock:
                self.expire_cache(self._monotonic())
                cached = self.cache.get(request_id)
                if cached is not None:
                    _, previous_fingerprint, response = cached
                    if previous_fingerprint != fingerprint:
                        return None, self._conflicting_key_response(request_id, response_factory)
                    self.cache.move_to_end(request_id)
                    return None, response
                inflight = self.inflight.get(request_id)
                if inflight is None:
                    if self.seen_mutations.contains(request_id, request_timestamp_ms, now_epoch_ms):
                        return None, response_factory(
                            409,
                            {
                                "status": "unknown",
                                "outcome_unknown": True,
                                "retry_requires_new_key": True,
                                "message": "this mutation key was already submitted but its cached result is unavailable; inspect current state before issuing a new action",
                            },
                        )
                    self.seen_mutations.add(request_id, request_timestamp_ms, now_epoch_ms)
                    self.inflight[request_id] = _InflightMutation(
                        fingerprint=fingerprint,
                        completed=threading.Event(),
                    )
                    return MutationClaim(request_id, fingerprint), None
                if inflight.fingerprint != fingerprint:
                    return None, self._conflicting_key_response(request_id, response_factory)

            if not inflight.completed.wait(IDEMPOTENCY_INFLIGHT_WAIT_SECONDS):
                return None, response_factory(
                    409,
                    {
                        "status": "pending",
                        "message": "the original operation is still in progress; reuse this key to reconcile",
                    },
                )
            if inflight.response is not None:
                return None, inflight.response
            return None, response_factory(
                503,
                {
                    "status": "error",
                    "outcome_unknown": True,
                    "message": "the original operation ended without a cached result; inspect state before retrying",
                },
            )

    @staticmethod
    def _conflicting_key_response(
        request_id: str,
        response_factory: Callable[[int, dict[str, Any]], Any],
    ) -> Any:
        del request_id
        return response_factory(
            409,
            {
                "status": "error",
                "message": "Idempotency-Key was already used for a different operation or payload",
            },
        )

    def finish(self, claim: MutationClaim, response: Any) -> None:
        with self.dedupe_lock:
            inflight = self.inflight.get(claim.request_id)
            if inflight is not None and inflight.fingerprint == claim.fingerprint:
                inflight.response = response
                self.inflight.pop(claim.request_id, None)
            self.cache[claim.request_id] = (self._monotonic(), claim.fingerprint, response)
            self.cache.move_to_end(claim.request_id)
            while len(self.cache) > IDEMPOTENCY_CACHE_LIMIT:
                self.cache.popitem(last=False)
            if inflight is not None and inflight.fingerprint == claim.fingerprint:
                inflight.completed.set()

    def expire_cache(self, now: float) -> None:
        expired = [
            request_id
            for request_id, (created_at, _, _) in self.cache.items()
            if now - created_at > IDEMPOTENCY_CACHE_TTL_SECONDS
        ]
        for request_id in expired:
            self.cache.pop(request_id, None)

    def begin_fingerprint(
        self,
        request_id: str,
        fingerprint: str,
        request_timestamp_ms: int,
        now_epoch_ms: int,
        response_factory: Callable[[int, dict[str, Any]], Any],
    ) -> tuple[MutationClaim | None, Any | None]:
        """Compatibility helper for focused RPC cache tests and adapters."""

        return self._begin_fingerprint(
            request_id,
            fingerprint,
            request_timestamp_ms,
            now_epoch_ms,
            response_factory,
        )
