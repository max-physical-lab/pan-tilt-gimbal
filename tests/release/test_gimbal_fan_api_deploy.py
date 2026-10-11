from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from tools.release import deploy_fan_api as deploy

ROOT = Path(__file__).parents[2]


@pytest.fixture(autouse=True)
def _repository_pin_map() -> None:
    deploy._set_pins(ROOT)


def _nidec_status(*, ready: bool, failsafe: bool, duty: float, gate_on: bool) -> dict:
    """Nidec status as the power-driven loop reports it; ``ready`` means the motor power is readable."""

    return {
        "mode": "auto",
        "signal": "power",
        "failsafe": failsafe,
        "requested_duty_percent": int(duty),
        "duty_percent": duty,
        "power_available": ready,
        "power_w": 12.0 if ready else None,
        "automatic_profile_configured": ready,
        "settings": {"failsafe_duty_percent": 100},
        "power_gate": {"gpio": deploy._pins().nidec_power_gate, "enabled": gate_on},
    }


def test_artifact_parser_requires_exact_ordered_runtime_closure() -> None:
    values = [f"{path}={'a' * 64}" for path in deploy.ARTIFACT_PATHS]

    assert tuple(deploy._parse_artifacts(values)) == deploy.ARTIFACT_PATHS

    try:
        deploy._parse_artifacts(values[:-1])
    except deploy.DeployError as error:
        assert "exact artifact closure" in str(error)
    else:
        raise AssertionError("an incomplete artifact closure must be refused")


def test_fan_port_is_only_accepted_when_owned_by_a_managed_fan_service() -> None:
    listener = 'LISTEN 0 5 100.99.30.38:8766 0.0.0.0:* users:(("python3",pid=1234,fd=3))'

    assert deploy._fan_port_owned_by_fan_service("", set())
    assert deploy._fan_port_owned_by_fan_service(listener, {1234})
    assert not deploy._fan_port_owned_by_fan_service(listener, {1235})
    assert not deploy._fan_port_owned_by_fan_service(listener, set())
    assert not deploy._fan_port_owned_by_fan_service(listener + "\n" + listener, {1234})


def test_release_restarts_an_already_active_shared_fan_service() -> None:
    assert deploy._fan_service_activation_command(True) == [
        "systemctl",
        "restart",
        "pan-tilt-gimbal-fan-api.service",
    ]
    assert deploy._fan_service_activation_command(False) == [
        "systemctl",
        "enable",
        "--now",
        "pan-tilt-gimbal-fan-api.service",
    ]


def test_boot_config_update_drops_the_retired_one_wire_line_from_the_managed_block(tmp_path: Path) -> None:
    config = tmp_path / "config.txt"
    config.write_text(
        "[all]\n"
        f"{deploy.CONFIG_BEGIN}\n"
        "[all]\n"
        "dtoverlay=gimbal-nidec-pwm,gpio=18\n"
        "dtoverlay=w1-gpio,gpiopin=16\n"
        f"{deploy.CONFIG_END}\n",
        encoding="utf-8",
    )

    deploy._append_boot_config(config)

    updated = config.read_text(encoding="utf-8")
    assert "w1-gpio" not in updated
    assert updated.count(deploy.CONFIG_BEGIN) == 1 and updated.count(deploy.CONFIG_END) == 1
    assert deploy._config_contains_overlay(config, "gimbal-nidec-pwm", ("gpio", 19))


def test_boot_config_update_leaves_an_external_one_wire_overlay_alone(tmp_path: Path) -> None:
    config = tmp_path / "config.txt"
    config.write_text(
        "dtoverlay=w1-gpio,gpiopin=16\n"
        f"{deploy.CONFIG_BEGIN}\n"
        "[all]\n"
        "dtoverlay=gimbal-nidec-pwm\n"
        f"{deploy.CONFIG_END}\n",
        encoding="utf-8",
    )

    deploy._append_boot_config(config)

    updated = config.read_text(encoding="utf-8")
    assert updated.count("dtoverlay=w1-gpio,gpiopin=16") == 1
    assert updated.startswith("dtoverlay=w1-gpio,gpiopin=16\n")


def test_auto_control_accepts_the_unreadable_power_full_speed_failsafe() -> None:
    status = _nidec_status(ready=False, failsafe=True, duty=100, gate_on=True)

    assert deploy._nidec_auto_control_is_safe(status)
    assert deploy._q3_tracks_required_output(status)


def test_auto_control_accepts_a_valid_power_curve() -> None:
    status = _nidec_status(ready=True, failsafe=False, duty=45, gate_on=True)

    assert deploy._nidec_auto_control_is_safe(status)
    assert deploy._q3_tracks_required_output(status)


def test_auto_control_rejects_unreadable_power_without_full_speed_failsafe() -> None:
    status = _nidec_status(ready=False, failsafe=True, duty=55, gate_on=True)

    assert not deploy._nidec_auto_control_is_safe(status)


def test_auto_control_ignores_retired_temperature_fields() -> None:
    status = _nidec_status(ready=False, failsafe=False, duty=0, gate_on=False)
    status.update(temperature_available=True, temperature_sensors={"readings": [{"available": True}]})

    assert not deploy._nidec_auto_control_is_safe(status)


def test_auto_control_rejects_a_stale_power_reading_outside_the_failsafe() -> None:
    status = _nidec_status(ready=True, failsafe=False, duty=0, gate_on=False)
    status["power_available"] = False

    assert not deploy._nidec_auto_control_is_safe(status)
    assert deploy._q3_tracks_required_output(status)


def test_q3_must_match_the_applied_output_not_only_the_requested_duty() -> None:
    status = _nidec_status(ready=True, failsafe=False, duty=0, gate_on=True)

    assert not deploy._q3_tracks_required_output(status)


def test_motor_owner_accepts_confirmed_power_off_with_idle_axes() -> None:
    motor = {
        "can_transport": {"state": "not_required"},
        "motor_power": {"enabled": False},
        "readiness": {
            "state": "off",
            "reason": "motor_power_gpio17_is_off",
            "power_evidence": {"state": "off", "gpio17_high": False},
        },
        "safety": {
            "watchdog": "armed",
            "axes": {"1": {"active": False}, "2": {"active": False}},
        },
    }

    assert deploy._motor_can_owner_is_safe(motor)


def test_motor_owner_rejects_unconfirmed_not_required_or_active_axis() -> None:
    motor = {
        "can_transport": {"state": "not_required"},
        "motor_power": {"enabled": False},
        "readiness": {
            "state": "off",
            "reason": "motor_power_gpio17_is_off",
            "power_evidence": {"state": "off", "gpio17_high": False},
        },
        "safety": {
            "watchdog": "armed",
            "axes": {"1": {"active": False}, "2": {"active": True}},
        },
    }

    assert not deploy._motor_can_owner_is_safe(motor)
    motor["safety"]["axes"]["2"]["active"] = False  # type: ignore[index]
    motor["readiness"]["power_evidence"]["gpio17_high"] = True  # type: ignore[index]
    assert not deploy._motor_can_owner_is_safe(motor)


def test_boot_loaded_nidec_overlay_is_detected_from_open_drain_pwm_chip(monkeypatch) -> None:
    monkeypatch.setattr(deploy, "_overlay_loaded", lambda name: False)
    monkeypatch.setattr(
        deploy,
        "_gpio_pwm_chips",
        lambda gpio: [{"chip": "/sys/class/pwm/pwmchip0", "gpio": 18, "flags": 6}],
    )

    assert deploy._nidec_pwm_overlay_active()
    assert deploy._active_pwm_pin() == 18

    monkeypatch.setattr(
        deploy,
        "_gpio_pwm_chips",
        lambda gpio: [{"chip": "/sys/class/pwm/pwmchip0", "gpio": 18, "flags": 0}],
    )
    assert not deploy._nidec_pwm_overlay_active()


def _fake_dtc(monkeypatch, payload: bytes) -> None:
    def compile_overlay(args: list[str], *, timeout: float) -> SimpleNamespace:
        del timeout
        Path(args[args.index("-o") + 1]).write_bytes(payload)
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(deploy, "_run", compile_overlay)


def test_overlay_file_is_left_alone_when_compiled_bytes_match(tmp_path: Path, monkeypatch) -> None:
    source = tmp_path / "overlay.dts"
    destination = tmp_path / "overlay.dtbo"
    source.write_text("/dts-v1/;", encoding="ascii")
    destination.write_bytes(b"same-overlay")
    _fake_dtc(monkeypatch, b"same-overlay")

    assert not deploy._compile_overlay(source, destination)
    assert destination.read_bytes() == b"same-overlay"


def test_changed_overlay_file_is_replaced_for_the_next_boot(tmp_path: Path, monkeypatch) -> None:
    source = tmp_path / "overlay.dts"
    destination = tmp_path / "overlay.dtbo"
    source.write_text("/dts-v1/;", encoding="ascii")
    destination.write_bytes(b"old-overlay")
    _fake_dtc(monkeypatch, b"new-overlay")

    assert deploy._compile_overlay(source, destination)
    assert destination.read_bytes() == b"new-overlay"


def _write_release_pins(directory: Path, pins: dict[str, int]) -> None:
    (directory / "src" / "gimbalctl" / "hardware").mkdir(parents=True)
    (directory / "deploy" / "config").mkdir(parents=True)
    (directory / "src" / "gimbalctl" / "hardware" / "fan_pins.py").write_bytes(
        (ROOT / "src" / "gimbalctl" / "hardware" / "fan_pins.py").read_bytes()
    )
    (directory / "deploy" / "config" / "fan-pins.json").write_text(json.dumps(pins), encoding="utf-8")


SWAPPED = {"cpu_fan": 26, "nidec_pwm": 23, "nidec_tach": 18, "nidec_tach_b": 22, "nidec_power_gate": 21}


def test_pins_come_from_the_release_and_invalid_maps_are_refused(tmp_path: Path) -> None:
    _write_release_pins(tmp_path, SWAPPED)
    assert deploy._set_pins(tmp_path).nidec_pwm == 23

    bad = tmp_path / "bad"
    _write_release_pins(bad, {**SWAPPED, "nidec_tach": 23})
    with pytest.raises(deploy.DeployError, match="both use GPIO23"):
        deploy._set_pins(bad)


def test_boot_config_renders_overlay_parameters_from_the_pin_map(tmp_path: Path) -> None:
    _write_release_pins(tmp_path / "release", SWAPPED)
    deploy._set_pins(tmp_path / "release")
    config = tmp_path / "config.txt"
    config.write_text(
        f"{deploy.CONFIG_BEGIN}\n[all]\ndtoverlay=gimbal-nidec-pwm,gpio=18\n{deploy.CONFIG_END}\n",
        encoding="utf-8",
    )

    deploy._append_boot_config(config)

    text = config.read_text(encoding="utf-8")
    assert "dtoverlay=gimbal-nidec-pwm,gpio=23" in text
    assert "gpio=18" not in text
    assert deploy._config_contains_overlay(config, "gimbal-nidec-pwm", ("gpio", 23))
    assert not deploy._config_contains_overlay(config, "gimbal-nidec-pwm", ("gpio", 18))


def test_an_existing_one_wire_overlay_no_longer_blocks_validation(tmp_path: Path) -> None:
    config = tmp_path / "boot" / "config.txt"
    overlays = tmp_path / "boot" / "overlays"
    overlays.mkdir(parents=True)
    config.write_text("dtoverlay=w1-gpio,gpiopin=12\n", encoding="utf-8")

    deploy._validate_config(config, overlays)  # the probes are gone; whoever else wants 1-Wire may keep it


def test_pin_move_on_a_live_overlay_is_reported_as_pending_reboot(tmp_path: Path, monkeypatch) -> None:
    _write_release_pins(tmp_path, SWAPPED)
    deploy._set_pins(tmp_path)
    monkeypatch.setattr(deploy, "_active_pwm_pin", lambda: 18)

    reasons = deploy._pending_reboot_reasons()
    assert len(reasons) == 1 and "GPIO18" in reasons[0] and "GPIO23" in reasons[0]

    monkeypatch.setattr(deploy, "_active_pwm_pin", lambda: 23)
    assert deploy._pending_reboot_reasons() == []
    monkeypatch.setattr(deploy, "_active_pwm_pin", lambda: None)  # nothing live: loaded at runtime, no reboot
    assert deploy._pending_reboot_reasons() == []


def test_pending_reboot_failsafe_requires_no_pwm_output_and_q3_on() -> None:
    gate = deploy._pins().nidec_power_gate
    status = {"output_configured": False, "power_gate": {"gpio": gate, "enabled": True}}
    assert deploy._nidec_pending_reboot_failsafe_is_safe(status)
    assert not deploy._nidec_pending_reboot_failsafe_is_safe({**status, "output_configured": True})
    assert not deploy._nidec_pending_reboot_failsafe_is_safe({**status, "power_gate": {"gpio": gate, "enabled": False}})
    assert not deploy._nidec_pending_reboot_failsafe_is_safe(None)


def test_q3_check_follows_the_configured_gate_pin(tmp_path: Path) -> None:
    status = _nidec_status(ready=True, failsafe=False, duty=40, gate_on=True)
    assert deploy._q3_tracks_required_output(status)
    _write_release_pins(tmp_path, {**SWAPPED, "nidec_power_gate": 20})
    deploy._set_pins(tmp_path)
    assert not deploy._q3_tracks_required_output(status)  # status still reports the shipped gate pin
    status["power_gate"]["gpio"] = 20
    assert deploy._q3_tracks_required_output(status)


def test_previous_cpu_fan_profile_is_read_without_reinterpreting_values() -> None:
    fan = {
        "settings": {
            "start_temperature_c": 60,
            "target_temperature_c": 70,
            "minimum_duty_percent": 45,
            "hysteresis_c": 5,
        }
    }

    assert deploy._cpu_settings(fan) == fan["settings"]


def _patch_managed_paths(monkeypatch, root: Path) -> tuple[Path, Path]:
    release_root = root / "opt" / "fan"
    unit_path = root / "etc" / "systemd" / "system" / "pan-tilt-gimbal-fan-api.service"
    state_root = root / "var" / "lib" / "fan"
    backup_root = root / "var" / "backups" / "fan"
    lock_path = root / "run" / "lock" / "fan.lock"
    for path in (release_root.parent, unit_path.parent, state_root.parent, backup_root.parent, lock_path.parent):
        path.mkdir(parents=True, exist_ok=True)
    monkeypatch.setattr(deploy, "RELEASE_ROOT", release_root)
    monkeypatch.setattr(deploy, "UNIT_PATH", unit_path)
    monkeypatch.setattr(deploy, "STATE_ROOT", state_root)
    monkeypatch.setattr(deploy, "BACKUP_ROOT", backup_root)
    monkeypatch.setattr(deploy, "LOCK_PATH", lock_path)
    return release_root, backup_root


def test_managed_service_paths_allow_only_current_symlink_into_releases(tmp_path: Path, monkeypatch) -> None:
    release_root, _ = _patch_managed_paths(monkeypatch, tmp_path)
    releases = release_root / "releases"
    releases.mkdir(parents=True)
    release_id = "a" * 64
    (releases / release_id).mkdir()

    assert deploy._service_paths_safe()
    (release_root / "current").symlink_to(releases / release_id)
    assert deploy._service_paths_safe()

    (release_root / "current").unlink()
    (release_root / "current").symlink_to(tmp_path / "outside")
    assert not deploy._service_paths_safe()


def test_managed_service_paths_reject_symlinked_roots_and_units(tmp_path: Path, monkeypatch) -> None:
    release_root, _ = _patch_managed_paths(monkeypatch, tmp_path)
    outside = tmp_path / "outside"
    outside.mkdir()
    release_root.symlink_to(outside)
    assert not deploy._service_paths_safe()

    release_root.unlink()
    release_root.mkdir()
    unit_path = deploy.UNIT_PATH
    unit_path.symlink_to(tmp_path / "unit")
    assert not deploy._service_paths_safe()


def test_rollback_snapshot_must_be_sealed_for_release_and_direct_backup_child(tmp_path: Path, monkeypatch) -> None:
    _, backup_root = _patch_managed_paths(monkeypatch, tmp_path)
    release_id = "b" * 64
    backup_dir = backup_root / f"20261005T000000Z-{release_id[:12]}"
    backup_dir.mkdir(parents=True)
    record = deploy._seal(
        {
            "schema": "pan-tilt-gimbal.fan-release-backup.v1",
            "release_id": release_id,
            "snapshots": {
                "unit": {"kind": "absent"},
                "boot_config": {"kind": "absent"},
                "release_env": {"kind": "absent"},
                "board_settings": {"kind": "absent"},
                "nidec_settings": {"kind": "absent"},
                "nidec_power_settings": {"kind": "absent"},
                "nidec_overlay": {"kind": "absent"},
                "current_link": {"kind": "absent"},
                "fan_service_before": {},
                "legacy_fan_service_before": {},
                "preserved_services_before": {},
                "motor_api_pid_before": None,
                "gpio17_before": None,
                "cpu_settings_before": None,
                "nidec_fan_status_before": None,
                "nidec_overlay_loaded_before": False,
                "hardware_pwm_overlay_loaded_before": False,
            },
        },
        "record_sha256",
    )
    (backup_dir / "snapshot.json").write_text(json.dumps(record), encoding="utf-8")

    assert deploy._read_snapshot(str(backup_dir), release_id) == record["snapshots"]
    with pytest.raises(deploy.DeployError, match="direct-child"):
        deploy._read_snapshot(str(backup_dir), "c" * 64)
    with pytest.raises(deploy.DeployError, match="direct-child"):
        deploy._read_snapshot(str(backup_dir / ".." / "backup"), release_id)


def test_boot_config_and_overlay_are_flushed_before_and_after_the_rename(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A prompt reboot after apply once left /boot/firmware/config.txt empty."""
    events: list[str] = []
    real_fsync = deploy.os.fsync
    real_replace = deploy.os.replace

    def fsync(descriptor: int) -> None:
        events.append("fsync")
        real_fsync(descriptor)

    def replace(source: object, destination: object) -> None:
        events.append("replace")
        real_replace(source, destination)

    monkeypatch.setattr(deploy.os, "fsync", fsync)
    monkeypatch.setattr(deploy.os, "replace", replace)
    config = tmp_path / "config.txt"
    config.write_text("dtparam=spi=on\n", encoding="utf-8")

    deploy._append_boot_config(config)

    assert config.read_text(encoding="utf-8").startswith("dtparam=spi=on")
    assert "dtoverlay=" in config.read_text(encoding="utf-8")
    replace_at = events.index("replace")
    assert events[:replace_at].count("fsync") >= 2, "file content is flushed (write + pre-rename) before the rename"
    assert "fsync" in events[replace_at + 1 :], "the directory entry is flushed after the rename"
    assert not list(tmp_path.glob("*.gimbal-new"))


def test_release_tree_is_flushed_before_it_becomes_current(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    synced: list[Path] = []
    monkeypatch.setattr(deploy, "_fsync_file", lambda path: synced.append(Path(path)))
    monkeypatch.setattr(deploy, "_fsync_directory", lambda path: synced.append(Path(path)))
    tree = tmp_path / "tree"
    (tree / "tools").mkdir(parents=True)
    (tree / "tools" / "a.py").write_text("x", encoding="utf-8")

    deploy._fsync_tree(tree)

    assert tree / "tools" / "a.py" in synced
    assert tree in synced and tree / "tools" in synced


def test_shipped_wiring_routes_the_open_drain_pin_and_the_host_fan_gate(tmp_path: Path) -> None:
    config = tmp_path / "config.txt"
    config.write_text("dtparam=audio=on\n", encoding="utf-8")

    deploy._append_boot_config(config)

    text = config.read_text(encoding="utf-8")
    assert deploy._hardware_pwm_overlay() == ("pwm", {"pin": 18, "func": 2})
    assert "dtoverlay=gimbal-nidec-pwm,gpio=19" in text and "pwm-2chan" not in text
    assert "gpio=19=op,dl" in text and text.index("gpio=19=op,dl") < text.index("dtoverlay=gimbal-nidec-pwm"), "the PWM wire is held low from the firmware stage"
    assert "dtoverlay=pwm,pin=18,func=2" in text


def test_no_hardware_fan_pin_needs_no_pwm_overlay(tmp_path: Path) -> None:
    _write_release_pins(tmp_path, SWAPPED)
    deploy._set_pins(tmp_path)
    assert deploy._hardware_pwm_overlay() is None
    config = tmp_path / "config.txt"
    config.write_text("", encoding="utf-8")
    deploy._append_boot_config(config)
    assert "pwm-2chan" not in config.read_text(encoding="utf-8")
    assert deploy._hardware_pwm_overlay_active() is True  # nothing is required


def test_pwm_overlay_outside_the_managed_block_is_refused_and_the_stock_overlay_must_exist(tmp_path: Path) -> None:
    config = tmp_path / "boot" / "config.txt"
    overlays = tmp_path / "boot" / "overlays"
    overlays.mkdir(parents=True)
    config.write_text(
        f"{deploy.CONFIG_BEGIN}\n[all]\ndtoverlay=pwm,pin=18,func=2\n{deploy.CONFIG_END}\n",
        encoding="utf-8",
    )
    deploy._validate_config(config, overlays)  # the managed block is ours to rewrite
    config.write_text("dtoverlay=pwm,pin=18,func=2\n", encoding="utf-8")
    with pytest.raises(deploy.DeployError, match="pwm overlay outside"):
        deploy._validate_config(config, overlays)
    with pytest.raises(deploy.DeployError, match="pwm overlay is not installed"):
        deploy._validate_hardware_pwm_overlay(overlays)
    (overlays / "pwm.dtbo").write_bytes(b"dtbo")
    deploy._validate_hardware_pwm_overlay(overlays)


def test_hardware_pwm_overlay_is_a_required_runtime_check() -> None:
    assert "hardware_pwm_overlay_is_loaded_and_persistent" in deploy.RUNTIME_CHECKS


def test_snapshot_writer_and_reader_agree_on_every_key() -> None:
    import inspect
    import re

    source = inspect.getsource(deploy._snapshot)
    written = set(re.findall(r'snapshots\["(\w+)"\]\s*=', source))
    written |= set(re.findall(r'"(\w+)":\s*(?:UNIT_PATH|config|STATE_ROOT|overlays)', source))
    assert written == deploy.SNAPSHOT_KEYS


def test_cpu_curve_comparison_ignores_the_separate_failsafe_preference() -> None:
    curve = {"start_temperature_c": 55.0, "target_temperature_c": 70.0, "minimum_duty_percent": 50, "hysteresis_c": 1.0}
    old = deploy._cpu_settings({"settings": curve})
    new = deploy._cpu_settings({"settings": {**curve, "failsafe_duty_percent": 100}})
    assert old is not None and new == old
    assert deploy._cpu_settings({"settings": {**curve, "unexpected": 1}}) is None
    assert deploy._cpu_settings({"settings": {k: v for k, v in curve.items() if k != "hysteresis_c"}}) is None


def test_boot_config_block_requests_the_fast_sensor_bus_once_and_idempotently(tmp_path: Path) -> None:
    config = tmp_path / "config.txt"
    config.write_text("dtparam=i2c_arm=on\n", encoding="utf-8")

    deploy._append_boot_config(config)
    first = config.read_text(encoding="utf-8")
    deploy._append_boot_config(config)

    assert config.read_text(encoding="utf-8") == first
    assert first.startswith("dtparam=i2c_arm=on\n")  # the operator's own line is untouched, outside the block
    lines = first.splitlines()
    assert lines.count("dtparam=i2c_arm_baudrate=400000") == 1
    begin, end = lines.index(deploy.CONFIG_BEGIN), lines.index(deploy.CONFIG_END)
    assert begin < lines.index("dtparam=i2c_arm_baudrate=400000") < end


def test_a_bus_clock_that_differs_from_the_request_is_reported_as_a_pending_reboot(tmp_path: Path, monkeypatch) -> None:
    clock = tmp_path / "clock-frequency"
    monkeypatch.setattr(deploy, "I2C_CLOCK_PROPERTY", clock)
    clock.write_bytes((100_000).to_bytes(4, "big"))
    assert deploy._pending_i2c_clock_reasons() == [
        "I2C-1 clock is 100000 Hz; config.txt requests 400000 Hz"
    ]
    clock.write_bytes((400_000).to_bytes(4, "big"))
    assert deploy._pending_i2c_clock_reasons() == []
    clock.unlink()
    assert "unknown" in deploy._pending_i2c_clock_reasons()[0]
