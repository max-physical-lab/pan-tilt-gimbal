"""Versioned, local-only JSON RPC for the gimbal control owner.

The public HTTP process uses this protocol to ask the single CAN-owning
process for a bounded set of operations. Each call is sent once; the client
never retries a request whose outcome may be unknown.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import socket
import socketserver
import stat
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable


RPC_SCHEMA = "pan-tilt-gimbal.control-rpc.v1"
MAX_REQUEST_BYTES = 64 * 1024
MAX_RESPONSE_BYTES = 1024 * 1024
REQUEST_ID_PATTERN = re.compile(r"^[A-Za-z0-9._:-]{8,128}$")
MUTATING_OPERATIONS = frozenset(
    {
        "motor.speed",
        "motor.speed_heartbeat",
        "motor.stop",
        "motor.zero",
        "motor.enable",
        "motor.power",
        "motion.reference",
        "motion.target",
        "motion.stop",
        "motion.release",
        "motion.path",
        "experiment.start",
        "experiment.cancel",
    }
)
ALLOWED_OPERATIONS = MUTATING_OPERATIONS | frozenset(
    {
        "health.snapshot",
        "health.refresh",
        "events.snapshot",
        "motion_trace.snapshot",
        "motion_path.snapshot",
        "experiment.snapshot",
        "release.snapshot",
    }
)
IDEMPOTENCY_CACHE_LIMIT = 512
IDEMPOTENCY_CACHE_TTL_SECONDS = 16 * 60.0
IDEMPOTENCY_INFLIGHT_WAIT_SECONDS = 30.0
IDEMPOTENCY_MAX_KEY_AGE_MS = 15 * 60 * 1000
IDEMPOTENCY_MAX_FUTURE_SKEW_MS = 2 * 60 * 1000
IDEMPOTENCY_SEEN_BUCKET_MS = 5 * 60 * 1000
IDEMPOTENCY_SEEN_BUCKETS = 5
IDEMPOTENCY_SEEN_FILTER_BITS_PER_BUCKET = 2 * 1024 * 1024 * 8
IDEMPOTENCY_SEEN_FILTER_HASHES = 7
MUTATION_REQUEST_ID_PATTERN = re.compile(
    r"^([a-f0-9]{32})\.([0-9a-z]{8,12})\.([a-f0-9]{32}|[a-f0-9]{8}-[a-f0-9]{4}-[a-f0-9]{4}-[a-f0-9]{4}-[a-f0-9]{12})$"
)


class ControlRpcError(RuntimeError):
    """The local control service did not return a valid RPC response."""

    def __init__(
        self,
        message: str,
        *,
        request_id: str | None = None,
        outcome_unknown: bool = False,
        not_sent: bool = False,
    ) -> None:
        self.request_id = request_id
        self.outcome_unknown = outcome_unknown
        self.not_sent = not_sent
        super().__init__(message)


class ControlRpcUnavailable(ControlRpcError):
    """The local control socket could not be reached."""


class ControlRpcNotSent(ControlRpcUnavailable):
    """The RPC connection failed before any request bytes were submitted."""

    def __init__(self, request_id: str, detail: str) -> None:
        super().__init__(
            f"control RPC request {request_id} was not sent: {detail}",
            request_id=request_id,
            not_sent=True,
        )


class ControlRpcOutcomeUnknown(ControlRpcError):
    """A request may have reached the control owner, but no valid reply arrived."""

    def __init__(self, request_id: str, detail: str) -> None:
        super().__init__(
            f"control RPC request {request_id} outcome is unknown: {detail}",
            request_id=request_id,
            outcome_unknown=True,
        )


class ControlRpcTimeout(ControlRpcOutcomeUnknown):
    """The call timed out; a submitted control action may still be running."""

    def __init__(self, request_id: str, *, may_have_run: bool) -> None:
        self.may_have_run = may_have_run
        super().__init__(request_id, "timed out after request submission")


@dataclass(frozen=True)
class RpcReply:
    http_status: int
    body: dict[str, Any]


RpcHandler = Callable[[str, dict[str, Any], str], RpcReply]


@dataclass
class _InflightMutation:
    fingerprint: str
    completed: threading.Event
    response: dict[str, Any] | None = None


class _SeenMutationIds:
    """Bounded-memory, fail-closed record of mutation IDs seen this process.

    A Bloom filter can reject an unseen ID by false positive, but it never
    forgets a submitted mutation during the key's validity window. Timestamp
    buckets bound both memory and false-positive growth over a long-lived core.
    """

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


def _canonical_request(operation: str, payload: dict[str, Any]) -> bytes:
    try:
        return json.dumps(
            {"operation": operation, "payload": payload},
            ensure_ascii=False,
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
        ).encode("utf-8")
    except (TypeError, ValueError) as error:
        raise ValueError("RPC payload must be finite JSON data") from error


class UnixJsonRpcServer:
    """Serve one bounded JSON request per local Unix-domain connection."""

    def __init__(
        self,
        socket_path: Path,
        handler: RpcHandler,
        *,
        runtime_identity: dict[str, Any] | None = None,
    ) -> None:
        self.socket_path = socket_path
        self.handler = handler
        self.runtime_identity = dict(runtime_identity or {})
        self.runtime_identity.setdefault("process_instance_id", os.urandom(16).hex())
        if not re.fullmatch(r"[0-9a-f]{32}", str(self.runtime_identity["process_instance_id"])):
            raise ValueError("runtime identity must contain a 32-character process instance ID")
        self._cache: OrderedDict[str, tuple[float, str, dict[str, Any]]] = OrderedDict()
        self._inflight: dict[str, _InflightMutation] = {}
        self._seen_mutations = _SeenMutationIds()
        self._dedupe_lock = threading.Lock()
        self._server: socketserver.ThreadingUnixStreamServer | None = None

    def serve_forever(self) -> None:
        self.socket_path.parent.mkdir(mode=0o750, parents=True, exist_ok=True)
        directory_info = self.socket_path.parent.stat()
        if directory_info.st_uid != os.geteuid() or stat.S_IMODE(directory_info.st_mode) & 0o022:
            raise RuntimeError(
                "RPC socket directory must be owned by this user and not group/world writable: "
                f"{self.socket_path.parent}"
            )
        self._remove_stale_socket()
        owner = self

        class RequestHandler(socketserver.StreamRequestHandler):
            def handle(self) -> None:
                self.request.settimeout(2.0)
                owner._handle_connection(self.rfile, self.wfile)

        class UnixServer(socketserver.ThreadingUnixStreamServer):
            address_family = socket.AF_UNIX
            daemon_threads = True
            allow_reuse_address = False
            block_on_close = False

        server = UnixServer(str(self.socket_path), RequestHandler)
        self._server = server
        os.chmod(self.socket_path, 0o600)
        try:
            server.serve_forever(poll_interval=0.2)
        finally:
            server.server_close()
            self._server = None
            self._remove_stale_socket()

    def shutdown(self) -> None:
        server = self._server
        if server is not None:
            server.shutdown()

    def _remove_stale_socket(self) -> None:
        try:
            info = self.socket_path.lstat()
        except FileNotFoundError:
            return
        if not stat.S_ISSOCK(info.st_mode) or info.st_uid != os.geteuid():
            raise RuntimeError(f"refusing to replace an unowned RPC path: {self.socket_path}")
        self.socket_path.unlink()

    def _handle_connection(self, reader: Any, writer: Any) -> None:
        request_id: str | None = None
        operation: str | None = None
        fingerprint: str | None = None
        try:
            raw = reader.readline(MAX_REQUEST_BYTES + 1)
            if not raw or len(raw) > MAX_REQUEST_BYTES or not raw.endswith(b"\n"):
                raise ValueError("RPC request is empty, oversized, or not newline terminated")
            request = json.loads(raw.decode("utf-8"))
            if not isinstance(request, dict) or set(request) != {
                "schema",
                "request_id",
                "operation",
                "payload",
            }:
                raise ValueError("RPC request fields do not match the v1 schema")
            if request["schema"] != RPC_SCHEMA:
                raise ValueError("unsupported RPC schema")
            request_id = validate_request_id(request["request_id"])
            operation = request["operation"]
            payload = request["payload"]
            if not isinstance(operation, str) or operation not in ALLOWED_OPERATIONS:
                raise ValueError("RPC operation is not allowed")
            if not isinstance(payload, dict):
                raise ValueError("RPC payload must be an object")
            fingerprint = hashlib.sha256(_canonical_request(operation, payload)).hexdigest()
            if operation in MUTATING_OPERATIONS:
                owner_instance_id = self.runtime_identity.get("process_instance_id")
                parsed_request_id = _parse_mutation_request_id(request_id)
                if parsed_request_id is None:
                    self._write_response(
                        writer,
                        self._response(request_id, 400, {"status": "error", "message": "mutation Idempotency-Key must bind a control-owner epoch, timestamp, and unique nonce"}),
                    )
                    return
                request_owner_id, request_timestamp_ms = parsed_request_id
                if request_owner_id != owner_instance_id:
                    self._write_response(
                        writer,
                        self._response(
                            request_id,
                            409,
                            {
                                "status": "error",
                                "error": "stale_control_owner",
                                "outcome_unknown": True,
                                "retry_requires_new_key": True,
                                "control_owner_instance_id": owner_instance_id,
                                "message": "this mutation key belongs to a different control-owner process; inspect current state before issuing a new action",
                            },
                        ),
                    )
                    return
                now_epoch_ms = time.time_ns() // 1_000_000
                key_age_ms = now_epoch_ms - request_timestamp_ms
                if key_age_ms > IDEMPOTENCY_MAX_KEY_AGE_MS:
                    self._write_response(
                        writer,
                        self._response(
                            request_id,
                            409,
                            {
                                "status": "unknown",
                                "error": "expired_mutation_key",
                                "outcome_unknown": True,
                                "retry_requires_new_key": True,
                                "message": "this mutation key is older than the reconciliation window; inspect current state before issuing a new action",
                            },
                        ),
                    )
                    return
                if key_age_ms < -IDEMPOTENCY_MAX_FUTURE_SKEW_MS:
                    self._write_response(
                        writer,
                        self._response(request_id, 400, {"status": "error", "message": "mutation key timestamp is too far in the future"}),
                    )
                    return
                prior_response = self._begin_mutation(request_id, fingerprint, request_timestamp_ms, now_epoch_ms)
                if prior_response is not None:
                    self._write_response(writer, prior_response)
                    return
            reply = self.handler(operation, payload, request_id)
            response = self._response(request_id, reply.http_status, reply.body)
            if operation in MUTATING_OPERATIONS:
                self._finish_mutation(request_id, fingerprint, response)
            self._write_response(writer, response)
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as error:
            response = self._response(
                request_id or "rpc-invalid",
                400,
                {"status": "error", "error": type(error).__name__, "message": str(error)},
            )
            self._write_response(writer, response)
        except Exception as error:  # noqa: BLE001 - contain failures at the RPC boundary.
            if request_id and operation in MUTATING_OPERATIONS and fingerprint:
                response = self._response(
                    request_id,
                    500,
                    {"status": "error", "error": type(error).__name__, "message": str(error)},
                )
                self._finish_mutation(request_id, fingerprint, response)
            else:
                response = self._response(
                    request_id or "rpc-error",
                    500,
                    {"status": "error", "error": type(error).__name__, "message": str(error)},
                )
            self._write_response(writer, response)

    def _begin_mutation(
        self,
        request_id: str,
        fingerprint: str,
        request_timestamp_ms: int,
        now_epoch_ms: int,
    ) -> dict[str, Any] | None:
        while True:
            with self._dedupe_lock:
                self._expire_cache(time.monotonic())
                cached = self._cache.get(request_id)
                if cached is not None:
                    _, previous_fingerprint, response = cached
                    if previous_fingerprint != fingerprint:
                        return self._conflicting_key_response(request_id)
                    self._cache.move_to_end(request_id)
                    return response
                inflight = self._inflight.get(request_id)
                if inflight is None:
                    if self._seen_mutations.contains(request_id, request_timestamp_ms, now_epoch_ms):
                        return self._response(
                            request_id,
                            409,
                            {
                                "status": "unknown",
                                "outcome_unknown": True,
                                "retry_requires_new_key": True,
                                "message": "this mutation key was already submitted but its cached result is unavailable; inspect current state before issuing a new action",
                            },
                        )
                    self._seen_mutations.add(request_id, request_timestamp_ms, now_epoch_ms)
                    self._inflight[request_id] = _InflightMutation(
                        fingerprint=fingerprint,
                        completed=threading.Event(),
                    )
                    return None
                if inflight.fingerprint != fingerprint:
                    return self._conflicting_key_response(request_id)

            # A repeated key with the same operation and payload receives the
            # owner's first result. It never becomes a second command owner.
            if not inflight.completed.wait(IDEMPOTENCY_INFLIGHT_WAIT_SECONDS):
                return self._response(
                    request_id,
                    409,
                    {
                        "status": "pending",
                        "message": "the original operation is still in progress; reuse this key to reconcile",
                    },
                )
            if inflight.response is not None:
                return inflight.response
            return self._response(
                request_id,
                503,
                {
                    "status": "error",
                    "outcome_unknown": True,
                    "message": "the original operation ended without a cached result; inspect state before retrying",
                },
            )

    def _conflicting_key_response(self, request_id: str) -> dict[str, Any]:
        return self._response(
            request_id,
            409,
            {
                "status": "error",
                "message": "Idempotency-Key was already used for a different operation or payload",
            },
        )

    def _finish_mutation(self, request_id: str, fingerprint: str, response: dict[str, Any]) -> None:
        with self._dedupe_lock:
            inflight = self._inflight.get(request_id)
            if inflight is not None and inflight.fingerprint == fingerprint:
                inflight.response = response
                self._inflight.pop(request_id, None)
            self._cache[request_id] = (time.monotonic(), fingerprint, response)
            self._cache.move_to_end(request_id)
            while len(self._cache) > IDEMPOTENCY_CACHE_LIMIT:
                self._cache.popitem(last=False)
            if inflight is not None and inflight.fingerprint == fingerprint:
                inflight.completed.set()

    def _expire_cache(self, now: float) -> None:
        expired = [
            request_id
            for request_id, (created_at, _, _) in self._cache.items()
            if now - created_at > IDEMPOTENCY_CACHE_TTL_SECONDS
        ]
        for request_id in expired:
            self._cache.pop(request_id, None)

    def _response(self, request_id: str, http_status: int, body: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(http_status, int) or not 100 <= http_status <= 599:
            http_status = 500
            body = {"status": "error", "message": "invalid status from control handler"}
        return {
            "schema": RPC_SCHEMA,
            "request_id": request_id,
            "http_status": http_status,
            "body": body,
            "runtime": self.runtime_identity,
        }

    @staticmethod
    def _write_response(writer: Any, response: dict[str, Any]) -> None:
        try:
            raw = json.dumps(response, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode("utf-8")
        except (TypeError, ValueError):
            raw = json.dumps(
                {
                    "schema": RPC_SCHEMA,
                    "request_id": response.get("request_id", "rpc-error"),
                    "http_status": 500,
                    "body": {"status": "error", "message": "control response was not finite JSON"},
                    "runtime": {},
                },
                separators=(",", ":"),
            ).encode("utf-8")
        if len(raw) > MAX_RESPONSE_BYTES:
            raw = json.dumps(
                {
                    "schema": RPC_SCHEMA,
                    "request_id": response.get("request_id", "rpc-error"),
                    "http_status": 500,
                    "body": {"status": "error", "message": "control response exceeded the size limit"},
                    "runtime": {},
                },
                separators=(",", ":"),
            ).encode("utf-8")
        try:
            writer.write(raw + b"\n")
            writer.flush()
        except (BrokenPipeError, ConnectionResetError):
            # A timed-out HTTP caller may close its socket while the core
            # safely finishes and caches the one submitted action.
            return


class UnixJsonRpcClient:
    """Call the local control process once, with no automatic retry."""

    def __init__(self, socket_path: Path, *, default_timeout: float = 2.5) -> None:
        self.socket_path = socket_path
        self.default_timeout = default_timeout

    def call(
        self,
        operation: str,
        payload: dict[str, Any] | None = None,
        *,
        request_id: str,
        timeout: float | None = None,
    ) -> dict[str, Any]:
        validate_request_id(request_id)
        if operation not in ALLOWED_OPERATIONS:
            raise ValueError(f"RPC operation is not allowed: {operation}")
        data = {
            "schema": RPC_SCHEMA,
            "request_id": request_id,
            "operation": operation,
            "payload": {} if payload is None else payload,
        }
        if not isinstance(data["payload"], dict):
            raise ValueError("RPC payload must be an object")
        raw = json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode("utf-8") + b"\n"
        if len(raw) > MAX_REQUEST_BYTES:
            raise ValueError("RPC request exceeds the size limit")
        wait = self.default_timeout if timeout is None else timeout
        connection: socket.socket | None = None
        sent = False
        try:
            connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            connection.settimeout(wait)
            connection.connect(str(self.socket_path))
            # Treat even a partially completed send as potentially submitted;
            # a timeout must never make a motor action look safe to replay.
            sent = True
            connection.sendall(raw)
            response = bytearray()
            while len(response) <= MAX_RESPONSE_BYTES:
                chunk = connection.recv(8192)
                if not chunk:
                    break
                response.extend(chunk)
                newline = response.find(b"\n")
                if newline >= 0:
                    response = response[:newline]
                    break
            if not response or len(response) > MAX_RESPONSE_BYTES:
                raise ControlRpcOutcomeUnknown(request_id, "empty or oversized response")
            try:
                decoded = json.loads(response.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError) as error:
                raise ControlRpcOutcomeUnknown(request_id, "invalid JSON response") from error
            if (
                not isinstance(decoded, dict)
                or decoded.get("schema") != RPC_SCHEMA
                or decoded.get("request_id") != request_id
                or not isinstance(decoded.get("http_status"), int)
                or isinstance(decoded.get("http_status"), bool)
                or not 100 <= decoded.get("http_status", 0) <= 599
                or not isinstance(decoded.get("body"), dict)
                or not isinstance(decoded.get("runtime"), dict)
            ):
                raise ControlRpcOutcomeUnknown(request_id, "response did not match its request")
            return decoded
        except socket.timeout as error:
            if sent:
                raise ControlRpcTimeout(request_id, may_have_run=True) from error
            raise ControlRpcNotSent(request_id, f"connection timed out: {error}") from error
        except ControlRpcError:
            raise
        except OSError as error:
            if sent:
                raise ControlRpcOutcomeUnknown(
                    request_id,
                    f"transport failed after submission ({type(error).__name__}: {error})",
                ) from error
            raise ControlRpcNotSent(
                request_id,
                f"connection failed ({type(error).__name__}: {error})",
            ) from error
        except Exception as error:  # noqa: BLE001 - post-send failures must retain delivery state.
            if sent:
                raise ControlRpcOutcomeUnknown(
                    request_id,
                    f"RPC failed after submission ({type(error).__name__}: {error})",
                ) from error
            raise
        finally:
            if connection is not None:
                try:
                    connection.close()
                except OSError:
                    # A validated reply is authoritative; close cleanup cannot
                    # change a completed RPC result.
                    pass
