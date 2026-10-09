from pathlib import Path
import os
import subprocess


def test_fan_deployment_defaults_to_digital_mode_and_gates_supply_pwm() -> None:
    script = Path(__file__).parents[1] / "deploy" / "installers" / "deploy-gimbal-fan-control.sh"
    text = script.read_text(encoding="utf-8")

    guard = 'GIMBAL_FAN_WIRING_CONFIRMED:-'
    assert guard in text
    assert "active-high-mosfet-supply-25khz-compatible" in text
    assert 'fan_output_mode="${GIMBAL_FAN_OUTPUT:-gpio_on_off}"' in text
    assert "gpio_on_off) ;;" in text
    assert "pwm_sysfs)" in text
    assert text.index("GIMBAL_FAN_WIRING_CONFIRMED") < text.index("scp -q")
    assert "dtoverlay=pwm-gpio,gpio=26" in text
    assert "dtoverlay pwm-gpio gpio=26" in text
    assert "gimbal_fan_failsafe.py" in text
    assert "PWM_GPIO_MAPPING_OK gpio=26" in text
    assert '"gpios"' in text and "struct.unpack(\">III\", raw)" in text
    assert 'unit_verify="/tmp/pan-tilt-gimbal-fan-api-verify-$$.service"' in text
    assert 'cp "$remote_service" "$unit_verify"' in text
    assert 'Environment=GIMBAL_FAN_OUTPUT=$output_mode' in text
    assert 'service_user=chenliangyu' in text
    assert '[ "$output_mode" = pwm_sysfs ] && service_user=root' in text
    assert 'User=$service_user' in text
    assert 'systemd-analyze verify "$unit_verify"' in text
    assert 'f.get("driver")==sys.argv[1]' in text
    assert "PI_BOARD_FAN_CONTROL_OK" in text
    assert "AF_CAN" not in text and "CAN" not in text


def test_fan_deployment_checks_motor_isolation_without_sampling_pwm_pin() -> None:
    script = Path(__file__).parents[1] / "deploy" / "installers" / "deploy-gimbal-fan-control.sh"
    text = script.read_text(encoding="utf-8")

    assert "pinctrl get 17" in text
    assert "pan-tilt-gimbal-api.service" in text
    assert "pinctrl get 26" not in text
    assert "GPIO26_unchanged" not in text
    assert "FAN_ROLLBACK_VERIFIED" in text
    assert "live_files_backed_up=no" in text
    assert 'if [ "$live_files_backed_up" = yes ]; then' in text
    assert "live_files_backed_up=yes" in text


def test_fan_deployment_script_has_valid_bash_syntax() -> None:
    script = Path(__file__).parents[1] / "deploy" / "installers" / "deploy-gimbal-fan-control.sh"
    subprocess.run(["bash", "-n", str(script)], check=True)


def test_pwm_deployment_refuses_without_fan_model_and_wiring_acknowledgement() -> None:
    script = Path(__file__).parents[1] / "deploy" / "installers" / "deploy-gimbal-fan-control.sh"
    environment = os.environ.copy()
    environment.pop("GIMBAL_FAN_WIRING_CONFIRMED", None)
    environment["GIMBAL_FAN_OUTPUT"] = "pwm_sysfs"
    result = subprocess.run(
        ["bash", str(script)],
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )

    assert result.returncode == 2
    assert "Verify the exact fan model" in result.stderr
