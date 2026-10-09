from pathlib import Path
import subprocess


REPO_ROOT = Path(__file__).parents[1]


def test_legacy_api_deployer_refuses_to_touch_runtime_until_reviewed_release_adapter_exists() -> None:
    script = (REPO_ROOT / "deploy" / "installers" / "deploy-gimbal-api-atomic.sh").read_text(encoding="utf-8")

    assert "Refusing legacy API deployment" in script
    assert "exit 64" in script
    assert "systemctl" not in script
    assert "pinctrl" not in script


def test_split_api_and_observer_units_have_scoped_runtime_dependencies() -> None:
    api_unit = (REPO_ROOT / "deploy" / "units" / "pan-tilt-gimbal-api.service").read_text(encoding="utf-8")
    observer_unit = (
        REPO_ROOT / "deploy" / "units" / "pan-tilt-gimbal-imu-observer.service"
    ).read_text(encoding="utf-8")

    assert "/home/chenliangyu/pan-tilt-gimbal/current/tools/gimbal_control_api_facade.py" in api_unit
    assert "Requires=pan-tilt-gimbal-control.service" in api_unit
    assert "GIMBAL_CAN_CHANNEL" not in api_unit
    assert "DevicePolicy=closed" in api_unit
    assert "PrivateDevices=yes" in api_unit
    assert "DeviceAllow=/dev/serial" not in api_unit
    assert "p900-gpio-safe-off.service" not in api_unit
    control = (REPO_ROOT / "deploy" / "units" / "pan-tilt-gimbal-control.service").read_text(encoding="utf-8")
    facade_dropin = (REPO_ROOT / "deploy" / "units" / "pan-tilt-gimbal-api.service.d" / "90-control-facade.conf").read_text(
        encoding="utf-8"
    )
    assert "Requires=p900-gpio-safe-off.service" not in control
    assert "Requires=p900-gpio-safe-off.service" not in facade_dropin
    assert "ExecStart=/usr/bin/python3 /home/chenliangyu/pan-tilt-gimbal/current/tools/gimbal_control_core.py" in control
    assert "ExecStart=/usr/bin/python3 /home/chenliangyu/pan-tilt-gimbal/current/tools/gimbal_control_api_facade.py" in api_unit
    assert "/home/chenliangyu/pan-tilt-gimbal/current/tools/gimbal_imu_observer.py" in observer_unit
    assert "Requires=pan-tilt-gimbal-api.service" in observer_unit
    assert "RuntimeDirectory=pan-tilt-gimbal-control pan-tilt-gimbal-imu-observer" in control
    assert "StateDirectory=pan-tilt-gimbal-control pan-tilt-gimbal-imu-observer" in control
    assert "RuntimeDirectory=pan-tilt-gimbal-imu-observer" not in observer_unit
    assert "StateDirectory=pan-tilt-gimbal-imu-observer" not in observer_unit
    assert "ReadWritePaths=/run/pan-tilt-gimbal-imu-observer /var/lib/pan-tilt-gimbal-imu-observer" in observer_unit


def test_runtime_deployment_script_has_valid_bash_syntax() -> None:
    subprocess.run(
        ["bash", "-n", str(REPO_ROOT / "deploy" / "installers" / "deploy-gimbal-api-atomic.sh")],
        check=True,
    )


def test_legacy_serial_and_observer_deployers_fail_closed() -> None:
    serial_deployer = REPO_ROOT / "deploy" / "installers" / "deploy-gimbal-serial-isolation.sh"
    script = serial_deployer.read_text(encoding="utf-8")
    assert "Refusing legacy serial-isolation deployment" in script
    assert "systemctl" not in script
    assert "disable --now" not in script
    observer = (REPO_ROOT / "deploy" / "installers" / "deploy-gimbal-imu-observer.sh").read_text(encoding="utf-8")
    assert "Refusing legacy observer deployment" in observer
    assert "systemctl" not in observer
    subprocess.run(["bash", "-n", str(serial_deployer)], check=True)
