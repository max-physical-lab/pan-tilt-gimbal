from __future__ import annotations

from pathlib import Path
import importlib.util
import sys


ROOT = Path(__file__).parents[2]
GUARD_PATH = ROOT / "tools" / "gimbal_control_start_guard.py"
GUARD_SPEC = importlib.util.spec_from_file_location("gimbal_control_start_guard_test", GUARD_PATH)
assert GUARD_SPEC is not None and GUARD_SPEC.loader is not None
guard = importlib.util.module_from_spec(GUARD_SPEC)
sys.modules[GUARD_SPEC.name] = guard
GUARD_SPEC.loader.exec_module(guard)


def test_core_reads_credentials_and_serves_a_private_socket() -> None:
    core = (ROOT / "tools" / "gimbal_control_core.py").read_text(encoding="utf-8")
    rpc = (ROOT / "src" / "gimbalctl" / "service" / "control_rpc.py").read_text(encoding="utf-8")

    assert "read-only regular file" in core
    assert "ThreadingUnixStreamServer" in rpc
    assert "os.chmod(self.socket_path, 0o600)" in rpc
    assert "motor.enable" in rpc and "motor.power" in rpc
    assert "screen-saver" not in rpc


def test_start_guard_refuses_a_running_legacy_control_process(tmp_path: Path, monkeypatch) -> None:
    process = tmp_path / "4242"
    process.mkdir()
    (process / "cmdline").write_bytes(
        b"/usr/bin/python3\0/home/chenliangyu/pan-tilt-gimbal/current/tools/gimbal_control_api.py\0"
    )
    monkeypatch.setattr(guard, "_device_openers", lambda _channel, _proc_root: [])

    try:
        guard.check_control_owner(
            channel=Path("/dev/null"),
            proc_root=tmp_path,
            unit_is_active=lambda _unit: False,
        )
    except RuntimeError as error:
        assert "pid=4242" in str(error)
    else:
        raise AssertionError("legacy monolithic API process was accepted as a second CAN owner")


def test_start_guard_fails_closed_when_legacy_systemd_owner_is_active(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.setattr(guard, "_device_openers", lambda _channel, _proc_root: [])

    try:
        guard.check_control_owner(
            channel=Path("/dev/null"),
            proc_root=tmp_path,
            unit_is_active=lambda unit: unit == "p900-gimbal-api.service",
        )
    except RuntimeError as error:
        assert "p900-gimbal-api.service" in str(error)
    else:
        raise AssertionError("active legacy systemd owner was not rejected")


def test_start_guard_allows_the_new_api_facade_unit_to_pull_in_the_core(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.setattr(guard, "_device_openers", lambda _channel, _proc_root: [])

    guard.check_control_owner(
        channel=Path("/dev/null"),
        proc_root=tmp_path,
        unit_is_active=lambda unit: unit == "pan-tilt-gimbal-api.service",
    )
