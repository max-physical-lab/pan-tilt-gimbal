from __future__ import annotations

from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import socket
import stat
import tempfile
import threading
import time
from collections import OrderedDict

import pytest

from gimbalctl.service.control_rpc import (
    ControlRpcNotSent,
    ControlRpcOutcomeUnknown,
    ControlRpcTimeout,
    RpcReply,
    UnixJsonRpcClient,
    UnixJsonRpcServer,
    _SeenMutationIds,
    IDEMPOTENCY_MAX_FUTURE_SKEW_MS,
    IDEMPOTENCY_MAX_KEY_AGE_MS,
    _parse_mutation_request_id,
    validate_idempotency_key,
)


TEST_OWNER_ID = "a" * 32
TEST_TIMESTAMP_MS = time.time_ns() // 1_000_000


def _base36(value: int) -> str:
    digits = "0123456789abcdefghijklmnopqrstuvwxyz"
    encoded = ""
    while value:
        value, remainder = divmod(value, 36)
        encoded = digits[remainder] + encoded
    return encoded or "0"


def bound_id(value: str, owner: str = TEST_OWNER_ID, *, timestamp_ms: int | None = None) -> str:
    timestamp_ms = timestamp_ms if timestamp_ms is not None else TEST_TIMESTAMP_MS
    nonce = hashlib.sha256(value.encode()).hexdigest()[:32]
    return f"{owner}.{_base36(timestamp_ms)}.{nonce}"


@contextmanager
def running_server(handler, *, owner_id: str = TEST_OWNER_ID, seen_filter=None):
    run_dir = Path(tempfile.mkdtemp(prefix="gr-", dir="/tmp"))
    run_dir.chmod(0o750)
    socket_path = run_dir / "c.sock"
    server = UnixJsonRpcServer(
        socket_path,
        handler,
        runtime_identity={"release_id": "test-release", "process_instance_id": owner_id},
    )
    if seen_filter is not None:
        server._seen_mutations = seen_filter

    startup_errors = []

    def serve():
        try:
            server.serve_forever()
        except BaseException as error:  # surfaced in the main test thread below
            startup_errors.append(error)

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    deadline = time.monotonic() + 2
    while not socket_path.exists() and not startup_errors and time.monotonic() < deadline:
        time.sleep(0.005)
    assert socket_path.exists(), f"RPC socket did not start: {startup_errors}"
    try:
        yield socket_path, server
    finally:
        server.shutdown()
        thread.join(timeout=10)  # shutdown waits for in-flight handler threads; a loaded host needs more than 2 s
        assert not thread.is_alive()
        run_dir.rmdir()


def test_rpc_socket_is_private_and_response_carries_runtime_identity(tmp_path: Path) -> None:
    with running_server(lambda *_: RpcReply(200, {"status": "ok"})) as (path, _):
        assert stat.S_IMODE(path.stat().st_mode) == 0o600
        assert stat.S_IMODE(path.parent.stat().st_mode) == 0o750
        response = UnixJsonRpcClient(path).call("health.snapshot", request_id="health-0001")

    assert response["http_status"] == 200
    assert response["runtime"] == {"release_id": "test-release", "process_instance_id": TEST_OWNER_ID}


def test_duplicate_mutating_request_returns_cached_result_without_second_action(tmp_path: Path) -> None:
    calls = []

    def handler(operation, payload, request_id):
        calls.append((operation, payload, request_id))
        return RpcReply(202, {"status": "accepted", "sequence": len(calls)})

    with running_server(handler) as (path, _):
        client = UnixJsonRpcClient(path)
        first = client.call("motor.speed", {"axis": 1, "rpm": 12}, request_id=bound_id("speed-req-001"))
        second = client.call("motor.speed", {"axis": 1, "rpm": 12}, request_id=bound_id("speed-req-001"))

    assert first == second
    assert first["body"]["sequence"] == 1
    assert len(calls) == 1


def test_seen_mutation_is_not_replayed_after_response_cache_is_evicted() -> None:
    calls = []

    def handler(operation, payload, request_id):
        calls.append(request_id)
        return RpcReply(202, {"status": "accepted"})

    key = bound_id("evicted-key-0001")
    with running_server(handler) as (path, server):
        client = UnixJsonRpcClient(path)
        first = client.call("motor.stop", {"axis": 1}, request_id=key)
        server._cache.clear()
        retry = client.call("motor.stop", {"axis": 1}, request_id=key)

    assert first["http_status"] == 202
    assert retry["http_status"] == 409
    assert retry["body"]["status"] == "unknown"
    assert retry["body"]["outcome_unknown"] is True
    assert retry["body"]["retry_requires_new_key"] is True
    assert calls == [key]


def test_mutation_key_from_previous_core_instance_is_rejected_after_restart() -> None:
    calls = []
    old_owner = "b" * 32
    new_owner = "c" * 32

    def handler(_operation, _payload, request_id):
        calls.append(request_id)
        return RpcReply(200, {"status": "ok"})

    stale_key = bound_id("restarted-core-key", owner=old_owner)
    with running_server(handler, owner_id=old_owner) as (path, _server):
        first = UnixJsonRpcClient(path).call("motor.stop", {"axis": 1}, request_id=stale_key)
    with running_server(handler, owner_id=new_owner) as (path, _server):
        retry = UnixJsonRpcClient(path).call("motor.stop", {"axis": 1}, request_id=stale_key)

    assert first["http_status"] == 200
    assert retry["http_status"] == 409
    assert retry["body"]["error"] == "stale_control_owner"
    assert retry["body"]["control_owner_instance_id"] == new_owner
    assert retry["body"]["retry_requires_new_key"] is True
    assert calls == [stale_key]


def test_seen_filter_false_positive_fails_closed_without_running_mutation() -> None:
    calls = []
    key = bound_id("conservative-filter-hit")
    seen_filter = _SeenMutationIds(bit_count=64, hash_count=2)
    _, key_timestamp_ms = _parse_mutation_request_id(key)
    assert key_timestamp_ms is not None
    seen_filter.add(key, key_timestamp_ms, time.time_ns() // 1_000_000)

    def handler(*args):
        calls.append(args)
        return RpcReply(200, {"status": "ok"})

    with running_server(handler, seen_filter=seen_filter) as (path, _server):
        response = UnixJsonRpcClient(path).call("motor.enable", {"axis": 1, "enabled": True}, request_id=key)

    assert response["http_status"] == 409
    assert response["body"]["status"] == "unknown"
    assert calls == []


def test_expired_mutation_key_is_rejected_without_running_action() -> None:
    calls = []
    key = bound_id(
        "expired-key-01",
        timestamp_ms=time.time_ns() // 1_000_000 - IDEMPOTENCY_MAX_KEY_AGE_MS - 1,
    )

    with running_server(lambda *args: calls.append(args) or RpcReply(200, {"status": "ok"})) as (path, _):
        response = UnixJsonRpcClient(path).call("motor.stop", {"axis": 1}, request_id=key)

    assert response["http_status"] == 409
    assert response["body"]["error"] == "expired_mutation_key"
    assert response["body"]["retry_requires_new_key"] is True
    assert calls == []


def test_far_future_mutation_key_is_rejected_without_running_action() -> None:
    calls = []
    key = bound_id(
        "future-key-01",
        timestamp_ms=time.time_ns() // 1_000_000 + IDEMPOTENCY_MAX_FUTURE_SKEW_MS + 60_000,
    )

    with running_server(lambda *args: calls.append(args) or RpcReply(200, {"status": "ok"})) as (path, _):
        response = UnixJsonRpcClient(path).call("motor.stop", {"axis": 1}, request_id=key)

    assert response["http_status"] == 400
    assert "too far in the future" in response["body"]["message"]
    assert calls == []


def test_reusing_idempotency_key_for_conflicting_payload_is_rejected(tmp_path: Path) -> None:
    calls = []

    def handler(operation, payload, request_id):
        calls.append((operation, payload))
        return RpcReply(200, {"status": "ok"})

    with running_server(handler) as (path, _):
        client = UnixJsonRpcClient(path)
        client.call("motor.speed", {"axis": 1, "rpm": 12}, request_id=bound_id("speed-req-002"))
        response = client.call("motor.speed", {"axis": 1, "rpm": 30}, request_id=bound_id("speed-req-002"))

    assert response["http_status"] == 409
    assert "different operation or payload" in response["body"]["message"]
    assert len(calls) == 1


def test_reusing_idempotency_key_for_different_operation_is_rejected(tmp_path: Path) -> None:
    calls = []

    def handler(operation, payload, request_id):
        calls.append((operation, payload, request_id))
        return RpcReply(200, {"status": "ok"})

    with running_server(handler) as (path, _):
        client = UnixJsonRpcClient(path)
        client.call("motor.speed", {"axis": 1, "rpm": 12}, request_id=bound_id("shared-key-001"))
        response = client.call("motor.stop", {"axis": 1}, request_id=bound_id("shared-key-001"))

    assert response["http_status"] == 409
    assert "different operation or payload" in response["body"]["message"]
    assert len(calls) == 1


def test_concurrent_duplicate_waits_for_and_returns_first_result(tmp_path: Path) -> None:
    entered = threading.Event()
    finish = threading.Event()
    calls = []

    def handler(operation, payload, request_id):
        calls.append(request_id)
        entered.set()
        assert finish.wait(timeout=2)
        return RpcReply(200, {"status": "stopped"})

    with running_server(handler) as (path, _):
        client = UnixJsonRpcClient(path)
        first_response = []
        first_thread = threading.Thread(
            target=lambda: first_response.append(
                client.call("motor.stop", {"axis": 1}, request_id=bound_id("stop-req-001"))
            ),
            daemon=True,
        )
        first_thread.start()
        assert entered.wait(timeout=2)
        duplicate_response = []
        duplicate_thread = threading.Thread(
            target=lambda: duplicate_response.append(
                client.call("motor.stop", {"axis": 1}, request_id=bound_id("stop-req-001"))
            ),
            daemon=True,
        )
        duplicate_thread.start()
        time.sleep(0.05)
        finish.set()
        first_thread.join(timeout=2)
        duplicate_thread.join(timeout=2)

    assert not duplicate_thread.is_alive()
    assert duplicate_response[0] == first_response[0]
    assert len(calls) == 1
    assert first_response[0]["http_status"] == 200


def test_client_timeout_marks_mutation_outcome_unknown_and_never_retries(tmp_path: Path) -> None:
    entered = threading.Event()
    finish = threading.Event()
    action_finished = threading.Event()
    calls = []

    def handler(operation, payload, request_id):
        calls.append((operation, payload))
        entered.set()
        assert finish.wait(timeout=2)
        action_finished.set()
        return RpcReply(200, {"status": "ok"})

    with running_server(handler) as (path, _):
        client = UnixJsonRpcClient(path)
        with pytest.raises(ControlRpcTimeout) as error:
            client.call("motor.enable", {"axis": 1, "enabled": True}, request_id=bound_id("enable-req-01"), timeout=0.05)
        assert error.value.may_have_run is True
        assert entered.wait(timeout=1)
        finish.set()
        assert action_finished.wait(timeout=1)

        # A caller may explicitly reconcile using the same id; the client itself
        # did not repeat the action after the timeout.
        replay = None
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            replay = client.call("motor.enable", {"axis": 1, "enabled": True}, request_id=bound_id("enable-req-01"))
            if replay["http_status"] != 409:
                break
            time.sleep(0.005)

    assert replay is not None and replay["http_status"] == 200
    assert len(calls) == 1
    assert error.value.request_id == bound_id("enable-req-01")
    assert error.value.outcome_unknown is True


def test_client_reset_after_send_is_outcome_unknown_and_never_retried(monkeypatch, tmp_path: Path) -> None:
    sent_requests = []

    class ResetAfterSendSocket:
        def settimeout(self, _timeout):
            pass

        def connect(self, _path):
            pass

        def sendall(self, payload):
            sent_requests.append(payload)

        def recv(self, _size):
            raise ConnectionResetError("peer reset after receiving request")

        def close(self):
            pass

    monkeypatch.setattr("gimbalctl.service.control_rpc.socket.socket", lambda *_args: ResetAfterSendSocket())
    client = UnixJsonRpcClient(tmp_path / "unused.sock")

    with pytest.raises(ControlRpcOutcomeUnknown) as error:
        client.call("motor.stop", {"axis": 1}, request_id="reset-key-001")

    assert error.value.request_id == "reset-key-001"
    assert error.value.outcome_unknown is True
    assert error.value.not_sent is False
    assert len(sent_requests) == 1
    assert json.loads(sent_requests[0])["request_id"] == "reset-key-001"


def test_client_connect_error_is_explicitly_not_sent(monkeypatch, tmp_path: Path) -> None:
    sent_requests = []

    class RefusedSocket:
        def settimeout(self, _timeout):
            pass

        def connect(self, _path):
            raise ConnectionRefusedError("no listener")

        def sendall(self, payload):
            sent_requests.append(payload)

        def close(self):
            pass

    monkeypatch.setattr("gimbalctl.service.control_rpc.socket.socket", lambda *_args: RefusedSocket())
    client = UnixJsonRpcClient(tmp_path / "unused.sock")

    with pytest.raises(ControlRpcNotSent) as error:
        client.call("motor.stop", {"axis": 1}, request_id="not-sent-key-01")

    assert error.value.request_id == "not-sent-key-01"
    assert error.value.not_sent is True
    assert error.value.outcome_unknown is False
    assert sent_requests == []


@pytest.mark.parametrize(
    "response",
    [
        b"{not-json}\n",
        b'{"schema":"pan-tilt-gimbal.control-rpc.v1","request_id":"other-key-001","http_status":200,"body":{},"runtime":{}}\n',
        b'{"schema":"pan-tilt-gimbal.control-rpc.v1","request_id":"protocol-key-01","http_status":99,"body":{},"runtime":{}}\n',
        b'{"schema":"pan-tilt-gimbal.control-rpc.v1","request_id":"protocol-key-01","http_status":true,"body":{},"runtime":{}}\n',
    ],
)
def test_client_protocol_failure_after_send_is_outcome_unknown(monkeypatch, tmp_path: Path, response: bytes) -> None:
    sent_requests = []

    class InvalidResponseSocket:
        def settimeout(self, _timeout):
            pass

        def connect(self, _path):
            pass

        def sendall(self, payload):
            sent_requests.append(payload)

        def recv(self, _size):
            return response

        def close(self):
            pass

    monkeypatch.setattr("gimbalctl.service.control_rpc.socket.socket", lambda *_args: InvalidResponseSocket())
    client = UnixJsonRpcClient(tmp_path / "unused.sock")

    with pytest.raises(ControlRpcOutcomeUnknown) as error:
        client.call("motor.enable", {"axis": 1, "enabled": True}, request_id="protocol-key-01")

    assert error.value.request_id == "protocol-key-01"
    assert error.value.outcome_unknown is True
    assert len(sent_requests) == 1


@pytest.mark.parametrize("key", ["", "short", "has space", "bad/key", "x" * 129])
def test_idempotency_key_validation_rejects_invalid_values(key: str) -> None:
    with pytest.raises(ValueError, match="Idempotency-Key"):
        validate_idempotency_key(key)


def test_idempotency_key_validation_accepts_stable_opaque_key() -> None:
    key = "camera-stop:retry-0001"

    assert validate_idempotency_key(key) == key


def test_server_rejects_non_allowlisted_operation_without_calling_handler(tmp_path: Path) -> None:
    calls = []
    with running_server(lambda *args: calls.append(args) or RpcReply(200, {})) as (path, _):
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.connect(str(path))
            client.sendall(
                json.dumps(
                    {
                        "schema": "pan-tilt-gimbal.control-rpc.v1",
                        "request_id": "invalid-req-001",
                        "operation": "shell.exec",
                        "payload": {},
                    }
                ).encode()
                + b"\n"
            )
            response = json.loads(client.recv(4096).decode())

    assert response["http_status"] == 400
    assert "not allowed" in response["body"]["message"]
    assert calls == []


def test_client_rejects_non_object_payload_and_unknown_operation(tmp_path: Path) -> None:
    client = UnixJsonRpcClient(tmp_path / "missing.sock")

    with pytest.raises(ValueError, match="payload must be an object"):
        client.call("health.snapshot", [], request_id="health-req-01")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="not allowed"):
        client.call("shell.exec", {}, request_id="health-req-02")


def test_cache_expiry_removes_expired_entry_even_after_lru_reordering() -> None:
    server = UnixJsonRpcServer(Path("/tmp/not-created-control.sock"), lambda *_: RpcReply(200, {}))
    server._cache = OrderedDict(
        [
            ("newer-req-001", (200.0, "fingerprint-b", {"http_status": 200})),
            ("older-req-001", (0.0, "fingerprint-a", {"http_status": 200})),
        ]
    )

    server._expire_cache(16 * 60.0 + 1)

    assert list(server._cache) == ["newer-req-001"]
