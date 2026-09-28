from __future__ import annotations

import ast
import re
import subprocess
from pathlib import Path


REPO_ROOT = Path(__file__).parents[1]
MIGRATION = REPO_ROOT / "deploy" / "migrate-legacy-tft.sh"


def test_legacy_tft_migration_script_parses_without_running_hardware() -> None:
    subprocess.run(["bash", "-n", str(MIGRATION)], check=True)


def test_embedded_python_blocks_in_migration_script_parse() -> None:
    script = MIGRATION.read_text(encoding="utf-8")
    blocks = re.findall(r"<<'PY'\n(.*?)^[ \t]*PY[ \t]*$", script, flags=re.MULTILINE | re.DOTALL)

    assert blocks
    for number, block in enumerate(blocks, start=1):
        ast.parse(block, filename=f"{MIGRATION}:python-heredoc-{number}")


def test_legacy_tft_migration_is_scoped_and_has_recovery_guards() -> None:
    script = MIGRATION.read_text(encoding="utf-8")

    assert 'expected_target="chenliangyu@100.99.30.38"' in script
    assert "Refusing to deploy uncommitted TFT artifact" in script
    assert "/usr/local/sbin/p900-tft-display:b2a80f23fc1aa97d7ab1a772fbf87bffe4813aab84a2b34b0b4e7cb1d1bf3a6a" in script
    assert "include p900-st7789.txt" in script
    assert "include gimbal-st7789.txt" in script
    assert "runtime_panel_bound()" in script
    assert "OF_COMPATIBLE_0=p900-st7789" in script
    assert "dtoverlay -r mipi-dbi-spi" not in script
    assert "TFT_MIGRATION_ROLLED_BACK" in script
    assert "TFT_MIGRATION_RECOVERY_INCOMPLETE" in script
    assert "rollback_failed=0" in script
    assert '"$release_dropin:$release_dropin_hash"' in script
    assert 'release.get("release_id") == sys.argv[2]' in script
    assert 'release.get("artifact_sha256") == sys.argv[3]' in script
    assert 'second_count" -gt "$first_count"' in script
    assert "framebuffer_capture=\"$backup_dir/gimbal-st7789-frame.ppm\"" in script
    assert "framebuffer_capture_sha256" in script
    assert 'fan_pid_before="$(systemctl show pan-tilt-gimbal-fan-api.service' in script
    assert '"migration_state": "verification_in_progress"' in script
    assert 'payload["migration_state"] = "runtime_verified"' in script
    assert 'payload["migration_state"] = sys.argv[2]' in script
    assert 'payload["runtime_verified"] = False' in script
    assert 'unit_file="/etc/systemd/system/$unit"' in script
    assert 'driver_at_apply="$(readlink -f /sys/bus/spi/devices/spi0.0/driver' in script
    assert "capture_renderer_ready=1" in script
    assert "--rollback <64-character-release-id>" in script
    assert 'payload.get("migration_state")' in script
    assert 'write_receipt_state rollback_in_progress false' in script
    assert 'write_receipt_state rolled_back false' in script
    assert 'write_receipt_state rolled_back false "$framebuffer_console_binding_before"' in script
    assert 'TFT_MIGRATION_ROLLED_BACK release_id=%s old_renderer=active runtime_panel=unchanged reboot_performed=no' in script
    assert 'payload.get("cmdline_runtime_sha256")' in script
    assert 'payload.get("cmdline_before_sha256")' in script
    assert "vt.global_cursor_default=0" in script
    assert "fbcon=map:1" in script
    assert "framebuffer_console_unbound()" in script
    assert "set_framebuffer_console_binding 0 || recovery_failed=1" in script
    assert 'payload["framebuffer_console_binding_after"] = sys.argv[3]' in script
    assert "framebuffer_topology_single_tft_fb0()" in script
    assert "Refusing fbcon=map:1 unless the ST7789 is the only registered framebuffer (fb0)." in script
    assert "Refusing conflicting framebuffer-console mapping" in script
    assert 'systemctl is-active p900-tft-display.service' in script
    assert 'systemctl is-active pan-tilt-gimbal-tft-display.service' in script
    assert 'display["render_count"] >= 2' in script
    assert 'verify_root="$verify_dir/root"' in script
    assert '"$verify_root/usr/local/sbin/pan-tilt-gimbal-tft-display"' in script
    assert '"$verify_root/usr/local/sbin/pan-tilt-gimbal-tft-backlight-on"' in script
    assert 'systemd-analyze verify --root="$verify_root"' in script
    assert script.index('systemd-analyze verify --root="$verify_root"') < script.rindex('mutating=1')
    assert 'gimbal_pid="$(systemctl show pan-tilt-gimbal-tft-display.service -p MainPID --value)"' in script
    assert '[[ "$gimbal_pid" != 0 ]]' in script
    assert script.index('Cannot establish the Pan-Tilt TFT renderer baseline PID') < script.rindex('mutating=1')
    assert 'systemctl disable --now p900-tft-display.service p900-tft-backlight.service' in script
    assert script.index('systemctl disable --now p900-tft-display.service p900-tft-backlight.service') < script.index(
        'systemctl enable --now pan-tilt-gimbal-tft-backlight.service'
    )
    assert '"boot_persistence_verified": False' in script
    assert '"runtime_panel_uevent_before": sys.argv[23]' in script
    assert '"runtime_panel_uevent_after": sys.argv[23]' in script
    assert 'pid != "$gimbal_pid_before"' in script or '[[ "$pid" != "$gimbal_pid_before" ]]' in script
    assert script.index('systemctl stop pan-tilt-gimbal-tft-display.service\n') < script.index(
        '"$display" capture --device-hint spi0.0'
    )
    assert script.index('"$display" capture --device-hint spi0.0') < script.index(
        'systemctl start pan-tilt-gimbal-tft-display.service\ncapture_renderer_ready=0'
    )

    # Mutable target facts are checked again only after acquiring the target
    # migration lock, preventing a stale preflight from authorizing writes.
    assert script.index("flock -n 9") < script.index("gpio17_at_apply=\"$(sudo -n pinctrl get 17)\"")
    assert "current_config_hash=\"$(sudo -n sha256sum \"$boot_config\" 2>/dev/null" in script

    # The one-time renderer/overlay migration must not reset or control motion,
    # the CAN core, GPIO17 motor power, or unrelated services.
    assert "systemctl restart" not in script
    assert "systemctl reboot" not in script
    assert "pinctrl set 17" not in script
    assert "pinctrl get 17" in script and r"\| (hi|lo)" in script
    assert "curl " not in script
    assert "systemctl restart pan-tilt-gimbal-api.service" not in script
    assert "systemctl restart pan-tilt-gimbal-imu-observer.service" not in script
    assert "systemctl restart p900-fan-api.service" not in script
