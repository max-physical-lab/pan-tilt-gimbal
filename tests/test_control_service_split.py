from __future__ import annotations

from pathlib import Path
import importlib.util
import sys


ROOT = Path(__file__).parents[1]
CORE_UNIT = ROOT / "deploy" / "units" / "pan-tilt-gimbal-control.service"
OBSERVER_UNIT = ROOT / "deploy" / "units" / "pan-tilt-gimbal-imu-observer.service"
FACADE_DROPIN = ROOT / "deploy" / "units" / "pan-tilt-gimbal-api.service.d" / "90-control-facade.conf"
GUARD_PATH = ROOT / "tools" / "gimbal_control_start_guard.py"
GUARD_SPEC = importlib.util.spec_from_file_location("gimbal_control_start_guard_test", GUARD_PATH)
assert GUARD_SPEC is not None and GUARD_SPEC.loader is not None
guard = importlib.util.module_from_spec(GUARD_SPEC)
sys.modules[GUARD_SPEC.name] = guard
GUARD_SPEC.loader.exec_module(guard)


def _section_values(text: str, section: str, key: str) -> list[str]:
    active = False
    values = []
    for line in text.splitlines():
        if line.startswith("["):
            active = line == f"[{section}]"
            continue
        if active and line.startswith(f"{key}="):
            values.append(line.split("=", 1)[1])
    return values


def test_control_core_is_only_service_granted_the_can_serial_device() -> None:
    core = CORE_UNIT.read_text(encoding="utf-8")
    observer = OBSERVER_UNIT.read_text(encoding="utf-8")
    api_base = (ROOT / "deploy" / "units" / "pan-tilt-gimbal-api.service").read_text(encoding="utf-8")
    facade = FACADE_DROPIN.read_text(encoding="utf-8")

    assert "SupplementaryGroups=dialout gpio" in core
    assert "DevicePolicy=closed" in core
    assert "DeviceAllow=/dev/serial/by-id/" in core
    assert "DeviceAllow=/dev/gpiochip0 rw" in core
    assert "test -r /dev/gpiochip0 -a -w /dev/gpiochip0" in core
    assert "Requires=p900-gpio-safe-off.service" not in core
    assert "p900-gpio-safe-off.service" not in " ".join(_section_values(core, "Unit", "After"))
    assert "LoadCredential=control-owner-handoff:/run/pan-tilt-gimbal-handoff/control-owner-handoff" in core
    assert "LoadCredential=control-owner-handoff-required:/run/pan-tilt-gimbal-handoff/required" in core
    assert "SetCredential=control-owner-handoff:disabled" in core
    assert "SetCredential=control-owner-handoff-required:disabled" in core
    assert "--handoff-credential=%d/control-owner-handoff" in core
    assert "--handoff-required-credential=%d/control-owner-handoff-required" in core
    assert "ExecStopPost=" not in core
    assert "WantedBy=multi-user.target" not in core
    assert "gimbal_control_start_guard.py" in core
    assert "ReadWritePaths=-/run/pan-tilt-gimbal-handoff" in core
    assert "RuntimeDirectory=pan-tilt-gimbal-control pan-tilt-gimbal-imu-observer" in core
    assert "RuntimeDirectoryPreserve=restart" in core
    assert "StateDirectory=pan-tilt-gimbal-control pan-tilt-gimbal-imu-observer" in core
    assert "gimbal_control_core.py" in "\n".join(_section_values(core, "Service", "ExecStart"))
    assert "ConditionPathExists=/dev/serial/by-id/" in core

    assert "RuntimeDirectory=pan-tilt-gimbal-imu-observer" not in observer
    assert "StateDirectory=pan-tilt-gimbal-imu-observer" not in observer
    assert "ReadWritePaths=/run/pan-tilt-gimbal-imu-observer /var/lib/pan-tilt-gimbal-imu-observer" in observer

    assert "SupplementaryGroups=dialout" not in api_base
    assert "Requires=pan-tilt-gimbal-control.service" in api_base
    assert "gimbal_control_api_facade.py" in api_base
    assert "PrivateDevices=yes" in api_base
    assert "DevicePolicy=closed" in api_base
    assert "DeviceAllow=/dev/serial" not in api_base
    assert "DeviceAllow=/dev/gpiochip" not in api_base
    assert "p900-gpio-safe-off.service" not in api_base
    assert "Conflicts=p900-gimbal-api.service" not in api_base
    assert "" in _section_values(facade, "Service", "SupplementaryGroups")
    assert "PrivateDevices=yes" in facade
    assert "DevicePolicy=closed" in facade
    assert "" in _section_values(facade, "Service", "DeviceAllow")
    assert "/dev/gpiochip" not in facade
    assert "" in _section_values(facade, "Service", "ExecStart")
    assert "gimbal_control_api_facade.py" in facade
    assert "dev-ttyACM0.device" not in facade
    assert "GIMBAL_CAN_CHANNEL" not in facade
    assert "" in _section_values(facade, "Unit", "ConditionPathExists")
    assert all("p900-gpio-safe-off.service" not in value for value in _section_values(facade, "Unit", "Requires"))
    assert all("p900-gpio-safe-off.service" not in value for value in _section_values(facade, "Unit", "After"))
    assert any(
        "pan-tilt-gimbal-control.service" in value.split()
        for value in _section_values(facade, "Unit", "Requires")
    )


def test_core_and_http_facade_use_distinct_runtime_identities_and_socket() -> None:
    core = (ROOT / "tools" / "gimbal_control_core.py").read_text(encoding="utf-8")
    facade = (ROOT / "tools" / "gimbal_control_api_facade.py").read_text(encoding="utf-8")
    rpc = (ROOT / "src" / "gimbalctl" / "service" / "control_rpc.py").read_text(encoding="utf-8")

    assert 'component="gimbal-control-core"' in core
    assert 'component="gimbal-api-facade"' in facade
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
