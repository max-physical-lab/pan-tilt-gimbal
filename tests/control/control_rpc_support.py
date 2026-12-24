"""A running control RPC server for tests."""

from __future__ import annotations

import socket
import tempfile
import threading
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

from gimbalctl.service.control_rpc import RpcHandler, UnixJsonRpcServer
from waiting import wait_until

TEST_OWNER_ID = "a" * 32


def _listens(socket_path: Path) -> bool:
    """The socket file alone does not say so: it exists from bind() on, before listen()."""

    with socket.socket(socket.AF_UNIX) as probe:
        return probe.connect_ex(str(socket_path)) == 0


@contextmanager
def running_rpc_server(
    handler: RpcHandler, *, owner_id: str = TEST_OWNER_ID, seen_filter: object | None = None
) -> Iterator[tuple[Path, UnixJsonRpcServer]]:
    run_dir = Path(tempfile.mkdtemp(prefix="g-rpc-", dir="/tmp"))  # short enough for an AF_UNIX path
    run_dir.chmod(0o750)
    server = UnixJsonRpcServer(
        run_dir / "c.sock",
        handler,
        runtime_identity={"release_id": "test-release", "process_instance_id": owner_id},
    )
    if seen_filter is not None:
        server._seen_mutations = seen_filter
    startup_errors: list[BaseException] = []

    def serve() -> None:
        try:
            server.serve_forever()
        except BaseException as error:  # surfaced in the main test thread below
            startup_errors.append(error)

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    try:
        wait_until(lambda: startup_errors or _listens(server.socket_path))
        assert not startup_errors, f"RPC server did not start: {startup_errors}"
        yield server.socket_path, server
    finally:
        server.shutdown()
        thread.join(timeout=10)  # shutdown waits for in-flight handler threads; a loaded host needs more than 2 s
        assert not thread.is_alive()
        run_dir.rmdir()
