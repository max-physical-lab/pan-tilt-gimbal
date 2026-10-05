"""Versioned, local-only JSON RPC for the gimbal control owner.

The public HTTP process uses this protocol to ask the single CAN-owning
process for a bounded set of operations. Each call is sent once; the client
never retries a request whose outcome may be unknown.
"""

from __future__ import annotations

import json
import os
import socket
import socketserver
import stat
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from .mutation_idempotency import (
    IDEMPOTENCY_CACHE_LIMIT as IDEMPOTENCY_CACHE_LIMIT,
    IDEMPOTENCY_CACHE_TTL_SECONDS as IDEMPOTENCY_CACHE_TTL_SECONDS,
    IDEMPOTENCY_INFLIGHT_WAIT_SECONDS as IDEMPOTENCY_INFLIGHT_WAIT_SECONDS,
    IDEMPOTENCY_MAX_FUTURE_SKEW_MS as IDEMPOTENCY_MAX_FUTURE_SKEW_MS,
    IDEMPOTENCY_MAX_KEY_AGE_MS as IDEMPOTENCY_MAX_KEY_AGE_MS,
    IDEMPOTENCY_SEEN_BUCKET_MS as IDEMPOTENCY_SEEN_BUCKET_MS,
    IDEMPOTENCY_SEEN_BUCKETS as IDEMPOTENCY_SEEN_BUCKETS,
    IDEMPOTENCY_SEEN_FILTER_BITS_PER_BUCKET as IDEMPOTENCY_SEEN_FILTER_BITS_PER_BUCKET,
    IDEMPOTENCY_SEEN_FILTER_HASHES as IDEMPOTENCY_SEEN_FILTER_HASHES,
    MutationClaim,
    MutationIdempotencyGate,
    _SeenMutationIds as _SeenMutationIds,
    _parse_mutation_request_id as _parse_mutation_request_id,
    canonical_request_fingerprint,
    validate_idempotency_key as validate_idempotency_key,
    validate_request_id as validate_request_id,
)


RPC_SCHEMA = "pan-tilt-gimbal.control-rpc.v1"
MAX_REQUEST_BYTES = 64 * 1024
MAX_RESPONSE_BYTES = 1024 * 1024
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
        "motion.limits",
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
        "motion_limits.snapshot",
        "motion_preview.snapshot",
        "experiment.snapshot",
        "release.snapshot",
    }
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
        self._mutation_gate = MutationIdempotencyGate(
            str(self.runtime_identity["process_instance_id"])
        )
        self._server: socketserver.ThreadingUnixStreamServer | None = None

    @property
    def _cache(self):
        return self._mutation_gate.cache

    @_cache.setter
    def _cache(self, value) -> None:
        self._mutation_gate.cache = value

    @property
    def _inflight(self):
        return self._mutation_gate.inflight

    @property
    def _seen_mutations(self):
        return self._mutation_gate.seen_mutations

    @_seen_mutations.setter
    def _seen_mutations(self, value) -> None:
        self._mutation_gate.seen_mutations = value

    @property
    def _dedupe_lock(self):
        return self._mutation_gate.dedupe_lock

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
        claim: MutationClaim | None = None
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
            # Validate finite JSON before mutation-key checks, preserving the
            # original RPC error ordering for all request classes.
            canonical_request_fingerprint(operation, payload, payload_label="RPC payload")
            if operation in MUTATING_OPERATIONS:
                decision = self._mutation_gate.begin(
                    request_id,
                    operation,
                    payload,
                    lambda status, body: self._response(request_id, status, body),
                )
                if decision.response is not None:
                    self._write_response(writer, decision.response)
                    return
                claim = decision.claim
                assert claim is not None
            reply = self.handler(operation, payload, request_id)
            response = self._response(request_id, reply.http_status, reply.body)
            if claim is not None:
                self._mutation_gate.finish(claim, response)
            self._write_response(writer, response)
        except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError) as error:
            response = self._response(
                request_id or "rpc-invalid",
                400,
                {"status": "error", "error": type(error).__name__, "message": str(error)},
            )
            self._write_response(writer, response)
        except Exception as error:  # noqa: BLE001 - contain failures at the RPC boundary.
            if request_id and operation in MUTATING_OPERATIONS and claim is not None:
                response = self._response(
                    request_id,
                    500,
                    {"status": "error", "error": type(error).__name__, "message": str(error)},
                )
                self._mutation_gate.finish(claim, response)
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
        _claim, response = self._mutation_gate.begin_fingerprint(
            request_id,
            fingerprint,
            request_timestamp_ms,
            now_epoch_ms,
            lambda status, body: self._response(request_id, status, body),
        )
        return response

    def _conflicting_key_response(self, request_id: str) -> dict[str, Any]:
        return MutationIdempotencyGate._conflicting_key_response(
            request_id,
            lambda status, body: self._response(request_id, status, body),
        )

    def _finish_mutation(self, request_id: str, fingerprint: str, response: dict[str, Any]) -> None:
        self._mutation_gate.finish(MutationClaim(request_id, fingerprint), response)

    def _expire_cache(self, now: float) -> None:
        self._mutation_gate.expire_cache(now)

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
