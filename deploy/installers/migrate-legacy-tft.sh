#!/usr/bin/env bash
set -euo pipefail

# One-time, reversible migration from the installed P900-labelled TFT stack to
# the Pan-Tilt stack. This never touches CAN, GPIO17, motor commands, or reboots.
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
expected_target="chenliangyu@100.99.30.38"
mode=apply
target="$expected_target"
rollback_release_id=''
if [[ "${1:-}" == --rollback ]]; then
  if [[ $# -ne 2 || ! "${2:-}" =~ ^[0-9a-f]{64}$ ]]; then
    printf 'Usage: %s --rollback <64-character-release-id>\n' "$0" >&2
    exit 2
  fi
  mode=rollback
  rollback_release_id="$2"
elif [[ $# -gt 1 ]]; then
  printf 'Usage: %s [chenliangyu@100.99.30.38]\n' "$0" >&2
  exit 2
elif [[ $# -eq 1 ]]; then
  target="$1"
fi
if [[ "$target" != "$expected_target" ]]; then
  printf 'Refusing unexpected Lyra target: %s\n' "$target" >&2
  exit 2
fi

cd "$repo_root"
if [[ -n "$(git status --porcelain -- deploy/installers/migrate-legacy-tft.sh)" ]]; then
  printf 'Refusing to execute an uncommitted TFT migration deployer.\n' >&2
  exit 2
fi
git ls-files --error-unmatch deploy/installers/migrate-legacy-tft.sh >/dev/null

if [[ "$mode" == rollback ]]; then
  ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" bash -s -- "$rollback_release_id" <<'REMOTE_ROLLBACK'
set -euo pipefail
release_id=$1
[[ "$release_id" =~ ^[0-9a-f]{64}$ ]]
hostname -s | grep -Fxq Lyra
sudo -n true

backup_root=/var/backups/pan-tilt-gimbal-tft-migrations
receipt="/var/lib/pan-tilt-gimbal/releases/tft-migration-$release_id.json"
boot_config=/boot/firmware/config.txt
cmdline=/boot/firmware/cmdline.txt
display=/usr/local/sbin/pan-tilt-gimbal-tft-display
backlight=/usr/local/sbin/pan-tilt-gimbal-tft-backlight-on
display_unit=/etc/systemd/system/pan-tilt-gimbal-tft-display.service
backlight_unit=/etc/systemd/system/pan-tilt-gimbal-tft-backlight.service
release_dropin=/etc/systemd/system/pan-tilt-gimbal-tft-display.service.d/95-release.conf
driver_link=/sys/bus/spi/devices/spi0.0/driver
operation_lock=/run/lock/pan-tilt-gimbal-tft-operation.lock
status=/run/pan-tilt-gimbal-tft-display/status.json
legacy_status=/run/p900-tft-display/status.json
gpio17_before=''
backup_dir=''
runtime_config_hash=''
prior_config_hash=''
cmdline_runtime_hash=''
cmdline_prior_hash=''
rollback_gimbal_cmdline_hash=''
dropin_hash=''
display_hash=''
display_unit_hash=''
backlight_hash=''
backlight_unit_hash=''
firmware_hash=''
config_hash=''
committed=0
mutating=0
recovery_failed=0
framebuffer_console_path=''
framebuffer_console_binding_before=''

prepare_operation_lock() {
  sudo -n /usr/bin/python3 - "$operation_lock" <<'PY'
import os
import pwd
import stat
import sys

path = "/run/lock/pan-tilt-gimbal-tft-operation.lock"
assert sys.argv[1] == path
operator_gid = pwd.getpwnam("chenliangyu").pw_gid
flags = os.O_CREAT | os.O_RDWR | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
descriptor = os.open(path, flags, 0o660)
try:
    info = os.fstat(descriptor)
    assert stat.S_ISREG(info.st_mode) and info.st_nlink == 1
    os.fchown(descriptor, 0, operator_gid)
    os.fchmod(descriptor, 0o660)
    info = os.fstat(descriptor)
    assert info.st_uid == 0 and info.st_gid == operator_gid and stat.S_IMODE(info.st_mode) == 0o660
finally:
    os.close(descriptor)
PY
}

write_receipt_state() {
  sudo -n /usr/bin/python3 - "$receipt" "$release_id" "$1" "$2" "${3:-}" <<'PY'
import json
import os
import sys
import tempfile
from pathlib import Path

target = Path(sys.argv[1])
payload = json.loads(target.read_text(encoding="utf-8"))
assert payload.get("release_id") == sys.argv[2]
payload["migration_state"] = sys.argv[3]
payload["runtime_verified"] = sys.argv[4] == "true"
if sys.argv[5]:
    assert sys.argv[5] in {"0", "1"}
    payload["framebuffer_console_binding_after"] = sys.argv[5]
fd, temporary = tempfile.mkstemp(prefix=f".{target.name}.", dir=target.parent)
try:
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        json.dump(payload, stream, separators=(",", ":"))
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.chmod(temporary, 0o640)
    os.replace(temporary, target)
except BaseException:
    try:
        os.unlink(temporary)
    except FileNotFoundError:
        pass
    raise
PY
}

restore_file_atomic() {
  local source=$1 destination=$2 temporary
  temporary="$(sudo -n mktemp "${destination}.gimbal-restore.XXXXXX")"
  if ! sudo -n cp -a "$source" "$temporary" || ! sudo -n mv "$temporary" "$destination"; then
    sudo -n rm -f -- "$temporary" >/dev/null 2>&1 || true
    return 1
  fi
}

runtime_panel_bound() {
  local compatible
  compatible="$(sudo -n cat /sys/bus/spi/devices/spi0.0/uevent 2>/dev/null || true)"
  [[ "$(basename "$(readlink -f "$driver_link" 2>/dev/null || true)")" == panel-mipi-dbi-spi ]] \
    && printf '%s\n' "$compatible" | grep -Fxq 'OF_COMPATIBLE_1=panel-mipi-dbi-spi' \
    && { printf '%s\n' "$compatible" | grep -Fxq 'OF_COMPATIBLE_0=p900-st7789' \
      || printf '%s\n' "$compatible" | grep -Fxq 'OF_COMPATIBLE_0=gimbal-st7789'; }
}

get_framebuffer_console_state() {
  local path name binding matches=0 found_path='' found_binding=''
  for path in /sys/class/vtconsole/vtcon*; do
    [[ -r "$path/name" && -r "$path/bind" ]] || continue
    name="$(cat "$path/name" 2>/dev/null || true)"
    if [[ "${name,,}" == *"frame buffer device"* ]]; then
      matches=$((matches + 1))
      found_path="$path"
      found_binding="$(cat "$path/bind" 2>/dev/null || true)"
    fi
  done
  [[ "$matches" -eq 1 && ( "$found_binding" == 0 || "$found_binding" == 1 ) ]] || return 1
  printf '%s %s\n' "$found_path" "$found_binding"
}

set_framebuffer_console_binding() {
  local desired=$1 state path binding
  [[ "$desired" == 0 || "$desired" == 1 ]] || return 1
  state="$(get_framebuffer_console_state)" || return 1
  read -r path binding <<< "$state"
  [[ "$path" == "$framebuffer_console_path" ]] || return 1
  if [[ "$binding" != "$desired" ]]; then
    printf '%s\n' "$desired" | sudo -n tee "$path/bind" >/dev/null || return 1
  fi
  [[ "$(sudo -n cat "$path/bind")" == "$desired" ]]
}

framebuffer_topology_single_tft_fb0() {
  local count device
  count="$(awk 'NF { count++ } END { print count + 0 }' /proc/fb 2>/dev/null || true)"
  [[ "$count" == 1 ]] || return 1
  grep -Eq '^0[[:space:]]+[^[:space:]]' /proc/fb || return 1
  device="$(readlink -f /sys/class/graphics/fb0/device 2>/dev/null || true)"
  [[ "/${device#/}/" == */spi0.0/* ]]
}

recover_gimbal() {
  local current_hash current_gpio
  echo 'Post-migration TFT rollback did not finish; restoring the active Gimbal display.' >&2
  sudo -n systemctl stop p900-tft-display.service p900-tft-backlight.service >/dev/null 2>&1 || recovery_failed=1
  sudo -n systemctl disable p900-tft-display.service p900-tft-backlight.service >/dev/null 2>&1 || recovery_failed=1
  if [[ -f "$backup_dir/rollback-gimbal-config.txt" ]]; then
    current_hash="$(sudo -n sha256sum "$boot_config" 2>/dev/null | awk '{print $1}' || true)"
    if [[ "$current_hash" == "$runtime_config_hash" || "$current_hash" == "$prior_config_hash" ]]; then
      restore_file_atomic "$backup_dir/rollback-gimbal-config.txt" "$boot_config" || recovery_failed=1
    else
      echo 'Recovery preserved a concurrently changed boot config.' >&2
      recovery_failed=1
    fi
  else
    recovery_failed=1
  fi
  current_hash="$(sudo -n sha256sum "$cmdline" 2>/dev/null | awk '{print $1}' || true)"
  if [[ -f "$backup_dir/rollback-gimbal-cmdline.txt" \
    && "$(sudo -n sha256sum "$backup_dir/rollback-gimbal-cmdline.txt" 2>/dev/null | awk '{print $1}' || true)" == "$cmdline_runtime_hash" \
    && ( "$current_hash" == "$cmdline_runtime_hash" || "$current_hash" == "$cmdline_prior_hash" ) ]]; then
    restore_file_atomic "$backup_dir/rollback-gimbal-cmdline.txt" "$cmdline" || recovery_failed=1
  else
    echo 'Recovery preserved a concurrently changed kernel command line.' >&2
    recovery_failed=1
  fi
  if [[ -n "$framebuffer_console_path" ]]; then
    set_framebuffer_console_binding 0 || recovery_failed=1
    framebuffer_console_unbound || recovery_failed=1
  fi
  runtime_panel_bound || recovery_failed=1
  [[ "$(sudo -n cat /sys/bus/spi/devices/spi0.0/uevent 2>/dev/null || true)" == "$runtime_panel_before" ]] \
    || recovery_failed=1
  sudo -n systemctl daemon-reload >/dev/null 2>&1 || recovery_failed=1
  sudo -n systemctl enable pan-tilt-gimbal-tft-backlight.service pan-tilt-gimbal-tft-display.service \
    >/dev/null 2>&1 || recovery_failed=1
  sudo -n systemctl start pan-tilt-gimbal-tft-backlight.service >/dev/null 2>&1 || recovery_failed=1
  sudo -n systemctl start pan-tilt-gimbal-tft-display.service >/dev/null 2>&1 || recovery_failed=1
  systemctl is-active --quiet pan-tilt-gimbal-tft-backlight.service || recovery_failed=1
  systemctl is-active --quiet pan-tilt-gimbal-tft-display.service || recovery_failed=1
  current_hash="$(sudo -n sha256sum "$boot_config" 2>/dev/null | awk '{print $1}' || true)"
  [[ "$current_hash" == "$runtime_config_hash" ]] || recovery_failed=1
  current_hash="$(sudo -n sha256sum "$cmdline" 2>/dev/null | awk '{print $1}' || true)"
  [[ "$current_hash" == "$cmdline_runtime_hash" ]] || recovery_failed=1
  current_gpio="$(sudo -n pinctrl get 17 2>/dev/null || true)"
  [[ "$current_gpio" == "$gpio17_before" ]] || recovery_failed=1
  verify_gimbal_runtime || recovery_failed=1
  if [[ "$recovery_failed" -eq 0 ]]; then
    write_receipt_state runtime_verified true || recovery_failed=1
  fi
  if [[ "$recovery_failed" -ne 0 ]]; then
    write_receipt_state recovery_incomplete false >/dev/null 2>&1 || true
    echo "TFT_ROLLBACK_RECOVERY_INCOMPLETE release_id=$release_id reboot_performed=no" >&2
  else
    echo "TFT_ROLLBACK_RECOVERED_GIMBAL release_id=$release_id reboot_performed=no" >&2
  fi
}

on_exit() {
  local rc=$?
  trap - EXIT HUP INT TERM
  if [[ "$committed" -eq 1 || "$mutating" -eq 0 ]]; then
    exit "$rc"
  fi
  recover_gimbal || true
  exit "$rc"
}
trap on_exit EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

verify_gimbal_runtime() {
  local pid=''
  for attempt in $(seq 1 20); do
    if sudo -n systemctl is-active --quiet pan-tilt-gimbal-tft-display.service \
      && sudo -n test -s "$status"; then
      pid="$(systemctl show pan-tilt-gimbal-tft-display.service -p MainPID --value)"
      if [[ "$pid" =~ ^[1-9][0-9]*$ ]] && [[ "$pid" != "$gimbal_pid_before" ]] \
        && sudo -n /usr/bin/python3 - "$status" "$release_id" "$display_hash" "$pid" <<'PY'
import json
import os
import sys
from pathlib import Path

payload = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
release = payload.get("runtime_release", {})
display = payload.get("display", {})
assert release.get("release_id") == sys.argv[2]
assert release.get("artifact_sha256") == sys.argv[3]
assert display.get("state") == "rendered"
assert isinstance(display.get("render_count"), int) and display["render_count"] >= 2
environment = Path("/proc", sys.argv[4], "environ").read_bytes().split(b"\0")
assert f"GIMBAL_RELEASE_ID={sys.argv[2]}".encode() in environment
PY
      then
        return 0
      fi
    fi
    sleep 1
  done
  return 1
}

sudo -n test -s "$receipt"
mapfile -t fields < <(sudo -n /usr/bin/python3 - "$receipt" "$release_id" "$backup_root" <<'PY'
import json
import re
import sys
from pathlib import Path

receipt = Path(sys.argv[1])
release_id = sys.argv[2]
root = Path(sys.argv[3])
payload = json.loads(receipt.read_text(encoding="utf-8"))
assert payload.get("release_id") == release_id
receipt_state = payload.get("migration_state")
assert receipt_state in {"runtime_verified", "rolled_back"}
assert payload.get("runtime_verified") is (receipt_state == "runtime_verified")
backup = Path(payload.get("backup_dir", ""))
assert backup.parent == root and not backup.is_symlink() and backup.is_dir()
assert re.fullmatch(r"[0-9]{8}T[0-9]{6}Z-[0-9a-f]{12}", backup.name)
legacy_fields = (
    str(backup),
    payload.get("boot_config_runtime_sha256"),
    payload.get("boot_config_before_sha256"),
    payload.get("cmdline_runtime_sha256"),
    payload.get("cmdline_before_sha256"),
    payload.get("gpio17_before"),
    payload.get("release_dropin_sha256"),
    payload.get("display_sha256"),
    payload.get("display_unit_sha256"),
    payload.get("backlight_sha256"),
    payload.get("backlight_unit_sha256"),
    payload.get("firmware_sha256"),
    payload.get("boot_overlay_sha256"),
    payload.get("migration_state"),
)
console_keys = (
    "framebuffer_console_binding_before",
    "framebuffer_console_backup_sha256",
    "framebuffer_console_path",
    "framebuffer_console_binding_after",
)
console_values = tuple(payload.get(key) for key in console_keys)
if all(key not in payload for key in console_keys):
    fields = legacy_fields
elif all(key in payload for key in console_keys):
    fields = legacy_fields + console_values
else:
    raise AssertionError("migration receipt has an incomplete framebuffer-console extension")
assert all(isinstance(value, str) and value for value in fields), f"invalid migration receipt fields: {fields!r}"
assert (fields[13] == "runtime_verified" and payload.get("runtime_verified") is True) or (
    fields[13] == "rolled_back" and payload.get("runtime_verified") is False
)
if len(fields) == 18:
    assert fields[14] in {"0", "1"}
    assert re.fullmatch(r"/sys/class/vtconsole/vtcon[0-9]+", fields[16])
    assert fields[17] in {"0", "1"}
    assert (fields[17] == "0" and fields[13] == "runtime_verified") or (
        fields[17] == fields[14] and fields[13] == "rolled_back"
    )
for value in fields[1:5] + fields[6:13] + (fields[15:16] if len(fields) == 18 else ()):
    assert re.fullmatch(r"[0-9a-f]{64}", value)
assert payload.get("reboot_performed") is False
print("\n".join(str(value) for value in fields))
PY
)
[[ ${#fields[@]} -eq 14 || ${#fields[@]} -eq 18 ]]
backup_dir=${fields[0]}
runtime_config_hash=${fields[1]}
prior_config_hash=${fields[2]}
cmdline_runtime_hash=${fields[3]}
cmdline_prior_hash=${fields[4]}
gpio17_before=${fields[5]}
dropin_hash=${fields[6]}
display_hash=${fields[7]}
display_unit_hash=${fields[8]}
backlight_hash=${fields[9]}
backlight_unit_hash=${fields[10]}
firmware_hash=${fields[11]}
config_hash=${fields[12]}
receipt_state=${fields[13]}
migration_receipt_schema=legacy
if [[ ${#fields[@]} -eq 18 ]]; then
  migration_receipt_schema=framebuffer-console-v2
  framebuffer_console_binding_before=${fields[14]}
  framebuffer_console_backup_hash=${fields[15]}
  framebuffer_console_path=${fields[16]}
  framebuffer_console_binding_after=${fields[17]}
fi

prepare_operation_lock
exec 9>>"$operation_lock"
flock -n 9 || { echo 'Another TFT operation owns the release lock.' >&2; exit 3; }
test "$(hostname -s)" = Lyra
test "$(sudo -n sha256sum "$backup_dir/config.txt" | awk '{print $1}')" = "$prior_config_hash"
test "$(sudo -n sha256sum "$backup_dir/cmdline.txt" | awk '{print $1}')" = "$cmdline_prior_hash"
if [[ "$migration_receipt_schema" == framebuffer-console-v2 ]]; then
  framebuffer_console_state_now="$(get_framebuffer_console_state)"
  [[ "$framebuffer_console_state_now" == "$framebuffer_console_path $framebuffer_console_binding_after" ]] || {
    echo 'Framebuffer-console state differs from the migration receipt; refusing rollback.' >&2
    exit 1
  }
fi
backup_items=(
  "$backup_dir/p900-tft-display:b2a80f23fc1aa97d7ab1a772fbf87bffe4813aab84a2b34b0b4e7cb1d1bf3a6a" \
  "$backup_dir/p900-tft-backlight-on:e4f6d43851c2be9982b401c8d92f3856de72dde165ff693da79dad535c1c63b1" \
  "$backup_dir/p900-tft-display.service:05933c82c2c075b01d39040e5a69b3bbf8bbcfc676b8e6e7d29ebb6fcbd2cb7d" \
  "$backup_dir/p900-tft-backlight.service:e9d421a5aa4d89bf623dea4d25df1f453ed3eb22dabc35979accf1c734219a4b" \
  "$backup_dir/p900-st7789.bin:faf4ba533f3ca481ee95e20e7074a0724399d662948191cc1815f044fb0b5255" \
  "$backup_dir/p900-st7789.txt:4489e646e7d6d4df9fb0d57176d052c2bb1513d1356f2063e2d5bd7f52ae7052"
)
if [[ "$migration_receipt_schema" == framebuffer-console-v2 ]]; then
  backup_items+=("$backup_dir/framebuffer-console.txt:$framebuffer_console_backup_hash")
fi
for item in "${backup_items[@]}"; do
  file=${item%%:*}; expected=${item#*:}
  test "$(sudo -n sha256sum "$file" | awk '{print $1}')" = "$expected"
done
runtime_panel_before="$(sudo -n cat /sys/bus/spi/devices/spi0.0/uevent)"
runtime_panel_bound
if [[ "$receipt_state" == rolled_back ]]; then
  test "$(sudo -n sha256sum "$boot_config" | awk '{print $1}')" = "$prior_config_hash"
  test "$(sudo -n sha256sum "$cmdline" | awk '{print $1}')" = "$cmdline_prior_hash"
  test "$(sudo -n pinctrl get 17)" = "$gpio17_before"
  test "$(systemctl is-active p900-tft-display.service)" = active
  test "$(systemctl is-active p900-tft-backlight.service)" = active
  test "$(systemctl is-enabled p900-tft-display.service)" = enabled
  test "$(systemctl is-enabled p900-tft-backlight.service)" = enabled
  test "$(systemctl is-active pan-tilt-gimbal-tft-display.service || true)" = inactive
  test "$(systemctl is-active pan-tilt-gimbal-tft-backlight.service || true)" = inactive
  test "$(systemctl is-enabled pan-tilt-gimbal-tft-display.service || true)" = disabled
  test "$(systemctl is-enabled pan-tilt-gimbal-tft-backlight.service || true)" = disabled
  runtime_panel_bound
  test "$(sudo -n cat /sys/bus/spi/devices/spi0.0/uevent)" = "$runtime_panel_before"
  if [[ "$migration_receipt_schema" == framebuffer-console-v2 ]]; then
    [[ "$(get_framebuffer_console_state)" == "$framebuffer_console_path $framebuffer_console_binding_before" ]]
  fi
  sudo -n /usr/bin/python3 - "$legacy_status" <<'PY'
import json
import sys
from pathlib import Path

payload = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
display = payload.get("display", {})
assert display.get("state") == "rendered"
assert isinstance(display.get("render_count"), int) and display["render_count"] >= 1
PY
  if [[ "$migration_receipt_schema" == framebuffer-console-v2 ]]; then
    set_framebuffer_console_binding "$framebuffer_console_binding_before"
  fi
  write_receipt_state rolled_back false "$framebuffer_console_binding_before"
  printf 'TFT_MIGRATION_ROLLED_BACK release_id=%s old_renderer=active runtime_panel=unchanged reboot_performed=no\n' "$release_id"
  exit 0
fi
[[ "$receipt_state" == runtime_verified ]]
test "$(sudo -n sha256sum "$cmdline" | awk '{print $1}')" = "$cmdline_runtime_hash"
test "$(sudo -n sha256sum "$boot_config" | awk '{print $1}')" = "$runtime_config_hash"
test "$(sudo -n pinctrl get 17)" = "$gpio17_before"
test "$(sha256sum "$display" | awk '{print $1}')" = "$display_hash"
test "$(sudo -n sha256sum "$display_unit" | awk '{print $1}')" = "$display_unit_hash"
test "$(sha256sum "$backlight" | awk '{print $1}')" = "$backlight_hash"
test "$(sudo -n sha256sum "$backlight_unit" | awk '{print $1}')" = "$backlight_unit_hash"
test "$(sudo -n sha256sum /lib/firmware/gimbal-st7789.bin | awk '{print $1}')" = "$firmware_hash"
test "$(sudo -n sha256sum /boot/firmware/gimbal-st7789.txt | awk '{print $1}')" = "$config_hash"
test "$(sudo -n sha256sum "$release_dropin" | awk '{print $1}')" = "$dropin_hash"
test "$(systemctl is-active pan-tilt-gimbal-tft-display.service)" = active
test "$(systemctl is-active pan-tilt-gimbal-tft-backlight.service)" = active
test "$(systemctl is-enabled pan-tilt-gimbal-tft-display.service)" = enabled
test "$(systemctl is-enabled pan-tilt-gimbal-tft-backlight.service)" = enabled
test "$(systemctl is-active p900-tft-display.service || true)" = inactive
test "$(systemctl is-active p900-tft-backlight.service || true)" = inactive
test "$(systemctl is-enabled p900-tft-display.service || true)" = disabled
test "$(systemctl is-enabled p900-tft-backlight.service || true)" = disabled
test "$(basename "$(readlink -f "$driver_link")")" = panel-mipi-dbi-spi
runtime_panel_bound
test "$(sudo -n cat /sys/bus/spi/devices/spi0.0/uevent)" = "$runtime_panel_before"
sudo -n grep -Fqw 'vt.global_cursor_default=0' "$cmdline"
grep -Fxc 'include gimbal-st7789.txt' "$boot_config" | grep -Fxq 1
! grep -Eq '^[[:space:]]*include[[:space:]].*p900-st7789' "$boot_config"
gimbal_pid="$(systemctl show pan-tilt-gimbal-tft-display.service -p MainPID --value)"
[[ "$gimbal_pid" =~ ^[1-9][0-9]*$ ]]
gimbal_pid_before="$gimbal_pid"
sudo -n /usr/bin/python3 - "$status" "$release_id" "$display_hash" "$gimbal_pid" <<'PY'
import json
import sys
from pathlib import Path

status_path = Path(sys.argv[1])
payload = json.loads(status_path.read_text(encoding="utf-8"))
release = payload.get("runtime_release", {})
display = payload.get("display", {})
assert release.get("release_id") == sys.argv[2]
assert release.get("artifact_sha256") == sys.argv[3]
assert display.get("state") == "rendered"
assert isinstance(display.get("render_count"), int) and display["render_count"] >= 1
environment = Path("/proc", sys.argv[4], "environ").read_bytes().split(b"\0")
assert f"GIMBAL_RELEASE_ID={sys.argv[2]}".encode() in environment
PY

sudo -n cp -a "$boot_config" "$backup_dir/rollback-gimbal-config.txt"
rollback_gimbal_config_hash="$(sudo -n sha256sum "$backup_dir/rollback-gimbal-config.txt" | awk '{print $1}')"
test "$rollback_gimbal_config_hash" = "$runtime_config_hash"
sudo -n cp -a "$cmdline" "$backup_dir/rollback-gimbal-cmdline.txt"
rollback_gimbal_cmdline_hash="$(sudo -n sha256sum "$backup_dir/rollback-gimbal-cmdline.txt" | awk '{print $1}')"
test "$rollback_gimbal_cmdline_hash" = "$cmdline_runtime_hash"
mutating=1
write_receipt_state rollback_in_progress false

# One renderer at a time. The API/CAN, IMU, fan, GPIO17 and network services
# are intentionally outside this transaction.
sudo -n systemctl stop pan-tilt-gimbal-tft-display.service >/dev/null
sudo -n systemctl stop pan-tilt-gimbal-tft-backlight.service >/dev/null
sudo -n systemctl disable pan-tilt-gimbal-tft-display.service pan-tilt-gimbal-tft-backlight.service >/dev/null
test "$(systemctl is-active pan-tilt-gimbal-tft-display.service || true)" = inactive
test "$(systemctl is-active pan-tilt-gimbal-tft-backlight.service || true)" = inactive
runtime_panel_bound
restore_file_atomic "$backup_dir/config.txt" "$boot_config"
test "$(sudo -n sha256sum "$boot_config" | awk '{print $1}')" = "$prior_config_hash"
restore_file_atomic "$backup_dir/cmdline.txt" "$cmdline"
test "$(sudo -n sha256sum "$cmdline" | awk '{print $1}')" = "$cmdline_prior_hash"
if [[ "$migration_receipt_schema" == framebuffer-console-v2 ]]; then
  set_framebuffer_console_binding "$framebuffer_console_binding_before"
  [[ "$(get_framebuffer_console_state)" == \
    "$framebuffer_console_path $framebuffer_console_binding_before" ]]
fi
sudo -n systemctl daemon-reload >/dev/null
sudo -n systemctl enable p900-tft-display.service p900-tft-backlight.service >/dev/null
# The legacy status file is volatile, generated telemetry. Removing a stale
# copy proves the newly started renderer created the status we verify below.
sudo -n rm -f -- "$legacy_status"
sudo -n systemctl start p900-tft-backlight.service >/dev/null
sudo -n systemctl start p900-tft-display.service >/dev/null

legacy_ready=0
for attempt in $(seq 1 30); do
  if sudo -n systemctl is-active --quiet p900-tft-display.service \
    && sudo -n systemctl is-active --quiet p900-tft-backlight.service \
    && sudo -n test -s "$legacy_status" \
    && sudo -n /usr/bin/python3 - "$legacy_status" <<'PY'
import json
import sys
from pathlib import Path

payload = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
display = payload.get("display", {})
assert display.get("state") == "rendered"
assert isinstance(display.get("render_count"), int)
assert display["render_count"] >= 1
PY
  then
    legacy_ready=1
    break
  fi
  sleep 1
done
test "$legacy_ready" -eq 1
test "$(systemctl is-enabled p900-tft-display.service)" = enabled
test "$(systemctl is-enabled p900-tft-backlight.service)" = enabled
test "$(systemctl is-active pan-tilt-gimbal-tft-display.service || true)" = inactive
test "$(systemctl is-active pan-tilt-gimbal-tft-backlight.service || true)" = inactive
test "$(systemctl is-enabled pan-tilt-gimbal-tft-display.service || true)" = disabled
test "$(systemctl is-enabled pan-tilt-gimbal-tft-backlight.service || true)" = disabled
test "$(basename "$(readlink -f "$driver_link")")" = panel-mipi-dbi-spi
runtime_panel_bound
test "$(grep -Fxc 'include p900-st7789.txt' "$boot_config")" -eq 1
! grep -Eq '^[[:space:]]*include[[:space:]].*gimbal-st7789' "$boot_config"
test "$(sudo -n pinctrl get 17)" = "$gpio17_before"
test "$(sudo -n sha256sum "$cmdline" | awk '{print $1}')" = "$cmdline_prior_hash"

# The receipt is the commit point. Until this atomic update, the exit handler
# restores the known Gimbal TFT state and leaves all non-display services alone.
trap '' INT TERM
write_receipt_state rolled_back false "$framebuffer_console_binding_before"
committed=1
mutating=0
trap 'exit 130' INT
trap 'exit 143' TERM
printf 'TFT_MIGRATION_ROLLED_BACK release_id=%s old_renderer=active runtime_panel=unchanged reboot_performed=no\n' "$release_id"
REMOTE_ROLLBACK
  exit $?
fi

artifacts=(
  tools/gimbal_tft_display.py
  deploy/units/pan-tilt-gimbal-tft-display.service
  deploy/host-scripts/pan-tilt-gimbal-tft-backlight-on.sh
  deploy/units/pan-tilt-gimbal-tft-backlight.service
  deploy/config/pan-tilt-gimbal-st7789-config.txt
)
for path in "${artifacts[@]}" deploy/installers/migrate-legacy-tft.sh; do
  if [[ -n "$(git status --porcelain -- "$path")" ]]; then
    printf 'Refusing to deploy uncommitted TFT artifact: %s\n' "$path" >&2
    exit 2
  fi
done
for path in "${artifacts[@]}"; do
  git ls-files --error-unmatch "$path" >/dev/null
done

stage="$(mktemp -d "${TMPDIR:-/tmp}/gimbal-tft-migration.XXXXXX")"
suffix="$$-${RANDOM}"
remote_files=(
  "/tmp/gimbal-tft-display.$suffix"
  "/tmp/gimbal-tft-display.service.$suffix"
  "/tmp/gimbal-tft-backlight-on.$suffix"
  "/tmp/gimbal-tft-backlight.service.$suffix"
  "/tmp/gimbal-st7789.txt.$suffix"
  "/tmp/gimbal-st7789.bin.$suffix"
)
cleanup() {
  local path
  for path in "$stage"/*; do [[ -e "$path" ]] && rm -f -- "$path"; done
  rmdir "$stage" 2>/dev/null || true
  ssh -o BatchMode=yes -o ConnectTimeout=3 "$target" rm -f -- "${remote_files[@]}" >/dev/null 2>&1 || true
}
trap cleanup EXIT

uv run python "$repo_root/tools/gimbal_tft_display.py" build-init "$stage/gimbal-st7789.bin"
commit="$(git rev-parse HEAD)"
hashes=()
for path in "${artifacts[@]}"; do hashes+=("$(shasum -a 256 "$path" | awk '{print $1}')"); done
firmware_hash="$(shasum -a 256 "$stage/gimbal-st7789.bin" | awk '{print $1}')"
release_id="$( {
  printf 'source_commit=%s\n' "$commit"
  local_i=0
  for path in "${artifacts[@]}"; do
    printf '%s=%s\n' "$path" "${hashes[$local_i]}"
    local_i=$((local_i + 1))
  done
  printf 'gimbal-st7789.bin=%s\n' "$firmware_hash"
} | shasum -a 256 | awk '{print $1}')"

# Read-only target gate before transferring files. The remote apply block
# repeats every mutable precondition while holding its own exclusive lock.
ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" bash -s <<'PREFLIGHT'
set -euo pipefail
test "$(hostname -s)" = Lyra
grep -aFq 'Raspberry Pi 4 Model B' /proc/device-tree/model
sudo -n true
for item in \
  '/usr/local/sbin/p900-tft-display:b2a80f23fc1aa97d7ab1a772fbf87bffe4813aab84a2b34b0b4e7cb1d1bf3a6a' \
  '/usr/local/sbin/p900-tft-backlight-on:e4f6d43851c2be9982b401c8d92f3856de72dde165ff693da79dad535c1c63b1' \
  '/etc/systemd/system/p900-tft-display.service:05933c82c2c075b01d39040e5a69b3bbf8bbcfc676b8e6e7d29ebb6fcbd2cb7d' \
  '/etc/systemd/system/p900-tft-backlight.service:e9d421a5aa4d89bf623dea4d25df1f453ed3eb22dabc35979accf1c734219a4b' \
  '/lib/firmware/p900-st7789.bin:faf4ba533f3ca481ee95e20e7074a0724399d662948191cc1815f044fb0b5255' \
  '/boot/firmware/p900-st7789.txt:4489e646e7d6d4df9fb0d57176d052c2bb1513d1356f2063e2d5bd7f52ae7052'; do
  file=${item%%:*}; expected=${item#*:}
  test -s "$file"
  test "$(sha256sum "$file" | awk '{print $1}')" = "$expected"
done
test "$(systemctl is-active p900-tft-display.service)" = active
test "$(systemctl is-active p900-tft-backlight.service)" = active
test "$(systemctl is-enabled p900-tft-display.service)" = enabled
test "$(systemctl is-enabled p900-tft-backlight.service)" = enabled
test "$(systemctl show pan-tilt-gimbal-api.service -p ActiveState --value)" = active
test "$(systemctl show pan-tilt-gimbal-imu-observer.service -p ActiveState --value)" = active
test -f /boot/firmware/config.txt
test "$(grep -Fxc 'include p900-st7789.txt' /boot/firmware/config.txt)" -eq 1
! grep -Eq '^[[:space:]]*include[[:space:]].*gimbal-st7789' /boot/firmware/config.txt
gpio17="$(pinctrl get 17)"
printf '%s\n' "$gpio17" | grep -Fq 'GPIO17 = output'
printf '%s\n' "$gpio17" | grep -Eq '\| (hi|lo)([[:space:]]|$)'
grep -Fxq 'OF_COMPATIBLE_0=p900-st7789' /sys/bus/spi/devices/spi0.0/uevent
grep -Fxq 'OF_COMPATIBLE_1=panel-mipi-dbi-spi' /sys/bus/spi/devices/spi0.0/uevent
test "$(basename "$(readlink -f /sys/bus/spi/devices/spi0.0/driver)")" = panel-mipi-dbi-spi
printf '%s\n' 'TFT_LEGACY_PREFLIGHT_OK; no files or services changed'
PREFLIGHT

for index in "${!artifacts[@]}"; do
  scp -q "$repo_root/${artifacts[$index]}" "$target:${remote_files[$index]}"
done
scp -q "$stage/gimbal-st7789.bin" "$target:${remote_files[5]}"

ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" bash -s -- \
  "${remote_files[@]}" "${hashes[@]}" "$firmware_hash" "$release_id" "$commit" <<'REMOTE'
set -euo pipefail
display_src=$1
display_unit_src=$2
backlight_src=$3
backlight_unit_src=$4
config_src=$5
firmware_src=$6
display_hash=$7
display_unit_hash=$8
backlight_hash=$9
backlight_unit_hash=${10}
config_hash=${11}
firmware_hash=${12}
release_id=${13}
source_commit=${14}

lock=/run/lock/pan-tilt-gimbal-tft-operation.lock
sudo -n /usr/bin/python3 - "$lock" <<'PY'
import os
import pwd
import stat
import sys

path = "/run/lock/pan-tilt-gimbal-tft-operation.lock"
assert sys.argv[1] == path
operator_gid = pwd.getpwnam("chenliangyu").pw_gid
flags = os.O_CREAT | os.O_RDWR | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
descriptor = os.open(path, flags, 0o660)
try:
    info = os.fstat(descriptor)
    assert stat.S_ISREG(info.st_mode) and info.st_nlink == 1
    os.fchown(descriptor, 0, operator_gid)
    os.fchmod(descriptor, 0o660)
    info = os.fstat(descriptor)
    assert info.st_uid == 0 and info.st_gid == operator_gid and stat.S_IMODE(info.st_mode) == 0o660
finally:
    os.close(descriptor)
PY
exec 9>>"$lock"
flock -n 9 || { echo 'Another TFT migration owns the release lock' >&2; exit 3; }
backup_root=/var/backups/pan-tilt-gimbal-tft-migrations
backup_dir="$backup_root/$(date -u +%Y%m%dT%H%M%SZ)-${release_id:0:12}"
receipt="/var/lib/pan-tilt-gimbal/releases/tft-migration-$release_id.json"
boot_config=/boot/firmware/config.txt
cmdline=/boot/firmware/cmdline.txt
display=/usr/local/sbin/pan-tilt-gimbal-tft-display
display_unit=/etc/systemd/system/pan-tilt-gimbal-tft-display.service
backlight=/usr/local/sbin/pan-tilt-gimbal-tft-backlight-on
backlight_unit=/etc/systemd/system/pan-tilt-gimbal-tft-backlight.service
release_dropin=/etc/systemd/system/pan-tilt-gimbal-tft-display.service.d/95-release.conf
release_dropin_hash=''
config_changed=0
config_change_started=0
cmdline_change_started=0
new_config_hash=''
new_cmdline_hash=''
old_renderer_stopped=0
old_units_disabled=0
completed=0
mutating=0
framebuffer_console_path=''
framebuffer_console_binding_before=''
framebuffer_console_unbind_started=0

restore_backup_atomic() {
  local source=$1 destination=$2 temporary
  temporary="$(sudo -n mktemp "${destination}.gimbal-rollback.XXXXXX")"
  if ! sudo -n cp -a "$source" "$temporary" || ! sudo -n mv "$temporary" "$destination"; then
    sudo -n rm -f -- "$temporary" >/dev/null 2>&1 || true
    return 1
  fi
}

get_framebuffer_console_state() {
  local path name binding matches=0 found_path='' found_binding=''
  for path in /sys/class/vtconsole/vtcon*; do
    [[ -r "$path/name" && -r "$path/bind" ]] || continue
    name="$(cat "$path/name" 2>/dev/null || true)"
    if [[ "${name,,}" == *"frame buffer device"* ]]; then
      matches=$((matches + 1))
      found_path="$path"
      found_binding="$(cat "$path/bind" 2>/dev/null || true)"
    fi
  done
  [[ "$matches" -eq 1 && ( "$found_binding" == 0 || "$found_binding" == 1 ) ]] || return 1
  printf '%s %s\n' "$found_path" "$found_binding"
}

framebuffer_console_unbound() {
  local state path binding
  state="$(get_framebuffer_console_state)" || return 1
  read -r path binding <<< "$state"
  [[ "$path" == "$framebuffer_console_path" && "$binding" == 0 ]]
}

set_framebuffer_console_binding() {
  local desired=$1 state path binding
  [[ "$desired" == 0 || "$desired" == 1 ]] || return 1
  state="$(get_framebuffer_console_state)" || return 1
  read -r path binding <<< "$state"
  if [[ "$binding" != "$desired" ]]; then
    printf '%s\n' "$desired" | sudo -n tee "$path/bind" >/dev/null || return 1
  fi
  [[ "$(sudo -n cat "$path/bind")" == "$desired" ]]
}

rollback() {
  rc=$?
  rollback_failed=0
  trap - EXIT
  if [ "$completed" -eq 1 ]; then return "$rc"; fi
  if [ "$mutating" -eq 1 ]; then
    echo 'TFT migration failed; restoring the previous P900 display path' >&2
    for unit in pan-tilt-gimbal-tft-display.service pan-tilt-gimbal-tft-backlight.service; do
      unit_file="/etc/systemd/system/$unit"
      if sudo -n test -f "$unit_file"; then
        if systemctl is-active --quiet "$unit"; then
          sudo -n systemctl stop "$unit" >/dev/null 2>&1 || rollback_failed=1
        fi
        sudo -n systemctl disable "$unit" >/dev/null 2>&1 || rollback_failed=1
      fi
    done
    if [ "$config_change_started" -eq 1 ]; then
      current_config_hash="$(sudo -n sha256sum "$boot_config" | awk '{print $1}')"
      if [ "$current_config_hash" = "$new_config_hash" ]; then
        if restore_backup_atomic "$backup_dir/config.txt" "$boot_config"; then
          :
        else
          echo 'ROLLBACK_ERROR: could not atomically restore boot config' >&2
          rollback_failed=1
        fi
      elif [ "$current_config_hash" != "$boot_config_before_hash" ]; then
        echo 'ROLLBACK_ERROR: boot config changed concurrently; preserved it for manual reconciliation' >&2
        rollback_failed=1
      fi
    fi
    if [ "$cmdline_change_started" -eq 1 ]; then
      current_cmdline_hash="$(sudo -n sha256sum "$cmdline" 2>/dev/null | awk '{print $1}' || true)"
      if [ "$current_cmdline_hash" = "$new_cmdline_hash" ]; then
        if restore_backup_atomic "$backup_dir/cmdline.txt" "$cmdline"; then
          :
        else
          echo 'ROLLBACK_ERROR: could not atomically restore kernel command line' >&2
          rollback_failed=1
        fi
      elif [ "$current_cmdline_hash" != "$cmdline_hash" ]; then
        echo 'ROLLBACK_ERROR: kernel command line changed concurrently; preserved it for manual reconciliation' >&2
        rollback_failed=1
      fi
    fi
    sudo -n systemctl daemon-reload >/dev/null 2>&1 || rollback_failed=1
    sudo -n systemctl enable p900-tft-display.service p900-tft-backlight.service >/dev/null 2>&1 || rollback_failed=1
    sudo -n systemctl start p900-tft-backlight.service >/dev/null 2>&1 || rollback_failed=1
    sudo -n systemctl start p900-tft-display.service >/dev/null 2>&1 || rollback_failed=1
    for pair in \
      "$display:$display_hash" "$display_unit:$display_unit_hash" \
      "$backlight:$backlight_hash" "$backlight_unit:$backlight_unit_hash" \
      "/lib/firmware/gimbal-st7789.bin:$firmware_hash" \
      "/boot/firmware/gimbal-st7789.txt:$config_hash" \
      "$release_dropin:$release_dropin_hash"; do
      path=${pair%%:*}; expected=${pair#*:}
      if sudo -n test -e "$path"; then
        current_hash="$(sudo -n sha256sum "$path" 2>/dev/null | awk '{print $1}' || true)"
        if [ -n "$expected" ] && [ "$current_hash" = "$expected" ]; then
          sudo -n rm -f -- "$path" || rollback_failed=1
        else
          echo "ROLLBACK_NOTE: preserved changed file $path" >&2
          rollback_failed=1
        fi
      fi
    done
    sudo -n rmdir "${release_dropin%/*}" 2>/dev/null || true
    sudo -n systemctl daemon-reload >/dev/null 2>&1 || rollback_failed=1
    systemctl is-enabled --quiet p900-tft-display.service || rollback_failed=1
    systemctl is-enabled --quiet p900-tft-backlight.service || rollback_failed=1
    systemctl is-active --quiet p900-tft-display.service || rollback_failed=1
    systemctl is-active --quiet p900-tft-backlight.service || rollback_failed=1
    grep -Fxq 'OF_COMPATIBLE_1=panel-mipi-dbi-spi' /sys/bus/spi/devices/spi0.0/uevent || rollback_failed=1
    [ "$(cat /sys/bus/spi/devices/spi0.0/uevent 2>/dev/null || true)" = "$runtime_panel_before" ] || rollback_failed=1
    test "$(basename "$(readlink -f /sys/bus/spi/devices/spi0.0/driver 2>/dev/null || true)")" = panel-mipi-dbi-spi || rollback_failed=1
    current_config_hash="$(sudo -n sha256sum "$boot_config" 2>/dev/null | awk '{print $1}' || true)"
    original_config_hash="$(sudo -n sha256sum "$backup_dir/config.txt" 2>/dev/null | awk '{print $1}' || true)"
    [ -n "$current_config_hash" ] && [ "$current_config_hash" = "$original_config_hash" ] || rollback_failed=1
    current_cmdline_hash="$(sudo -n sha256sum "$cmdline" 2>/dev/null | awk '{print $1}' || true)"
    original_cmdline_hash="$(sudo -n sha256sum "$backup_dir/cmdline.txt" 2>/dev/null | awk '{print $1}' || true)"
    [ -n "$current_cmdline_hash" ] && [ "$current_cmdline_hash" = "$original_cmdline_hash" ] || rollback_failed=1
    legacy_status=/run/p900-tft-display/status.json
    legacy_rendered=0
    for attempt in $(seq 1 20); do
      if sudo -n systemctl is-active --quiet p900-tft-display.service \
        && sudo -n test -s "$legacy_status" \
        && sudo -n /usr/bin/python3 - "$legacy_status" <<'PY'
import json
import sys
from pathlib import Path

payload = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
display = payload.get("display", {})
assert display.get("state") == "rendered"
assert isinstance(display.get("render_count"), int) and display["render_count"] >= 1
PY
      then
        legacy_rendered=1
        break
      fi
      sleep 1
    done
    [ "$legacy_rendered" -eq 1 ] || rollback_failed=1
    if [ "$framebuffer_console_unbind_started" -eq 1 ]; then
      set_framebuffer_console_binding "$framebuffer_console_binding_before" || rollback_failed=1
    fi
    framebuffer_console_state_after_rollback="$(get_framebuffer_console_state 2>/dev/null || true)"
    [[ "$framebuffer_console_state_after_rollback" == \
      "$framebuffer_console_path $framebuffer_console_binding_before" ]] || rollback_failed=1
    if [ "$old_units_disabled" -eq 1 ]; then
      echo 'Legacy P900 TFT units were re-enabled during rollback' >&2
    fi
    if sudo -n test -s "$receipt"; then
      if [ "$rollback_failed" -eq 0 ]; then recovery_state=rolled_back; else recovery_state=recovery_incomplete; fi
      if ! sudo -n /usr/bin/python3 - "$receipt" "$recovery_state" "$framebuffer_console_binding_before" <<'PY'
import json
import os
import sys
import tempfile
from pathlib import Path

target = Path(sys.argv[1])
payload = json.loads(target.read_text(encoding="utf-8"))
payload["runtime_verified"] = False
payload["migration_state"] = sys.argv[2]
if sys.argv[2] == "rolled_back":
    assert sys.argv[3] in {"0", "1"}
    payload["framebuffer_console_binding_after"] = sys.argv[3]
fd, temporary = tempfile.mkstemp(prefix=f".{target.name}.", dir=target.parent)
try:
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        json.dump(payload, stream, separators=(",", ":"))
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.chmod(temporary, 0o640)
    os.replace(temporary, target)
except BaseException:
    try:
        os.unlink(temporary)
    except FileNotFoundError:
        pass
    raise
PY
      then
        echo 'ROLLBACK_ERROR: could not mark release receipt as not runtime-verified' >&2
        rollback_failed=1
      fi
    fi
    if [ "$rollback_failed" -eq 0 ]; then
      echo "TFT_MIGRATION_ROLLED_BACK backup=$backup_dir old_renderer=active runtime_panel=unchanged reboot_performed=no" >&2
    else
      echo "TFT_MIGRATION_RECOVERY_INCOMPLETE backup=$backup_dir manual_attention_required=yes reboot_performed=no" >&2
      rc=91
    fi
  fi
  rm -f -- "$display_src" "$display_unit_src" "$backlight_src" "$backlight_unit_src" "$config_src" "$firmware_src"
  if [ -n "${verify_dir:-}" ]; then rm -rf -- "$verify_dir"; fi
  exit "$rc"
}
trap rollback EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

sudo -n true
test "$(hostname -s)" = Lyra
grep -aFq 'Raspberry Pi 4 Model B' /proc/device-tree/model
for item in \
  '/usr/local/sbin/p900-tft-display:b2a80f23fc1aa97d7ab1a772fbf87bffe4813aab84a2b34b0b4e7cb1d1bf3a6a' \
  '/usr/local/sbin/p900-tft-backlight-on:e4f6d43851c2be9982b401c8d92f3856de72dde165ff693da79dad535c1c63b1' \
  '/etc/systemd/system/p900-tft-display.service:05933c82c2c075b01d39040e5a69b3bbf8bbcfc676b8e6e7d29ebb6fcbd2cb7d' \
  '/etc/systemd/system/p900-tft-backlight.service:e9d421a5aa4d89bf623dea4d25df1f453ed3eb22dabc35979accf1c734219a4b' \
  '/lib/firmware/p900-st7789.bin:faf4ba533f3ca481ee95e20e7074a0724399d662948191cc1815f044fb0b5255' \
  '/boot/firmware/p900-st7789.txt:4489e646e7d6d4df9fb0d57176d052c2bb1513d1356f2063e2d5bd7f52ae7052'; do
  file=${item%%:*}; expected=${item#*:}
  test -s "$file"
  test "$(sudo -n sha256sum "$file" | awk '{print $1}')" = "$expected"
done
test "$(systemctl is-active p900-tft-display.service)" = active
test "$(systemctl is-active p900-tft-backlight.service)" = active
test "$(systemctl is-enabled p900-tft-display.service)" = enabled
test "$(systemctl is-enabled p900-tft-backlight.service)" = enabled
test "$(systemctl is-active pan-tilt-gimbal-api.service)" = active
test "$(systemctl is-active pan-tilt-gimbal-imu-observer.service)" = active
test "$(grep -Fxc 'include p900-st7789.txt' "$boot_config")" -eq 1
runtime_panel_before="$(sudo -n cat /sys/bus/spi/devices/spi0.0/uevent)"
printf '%s\n' "$runtime_panel_before" | grep -Fxq 'OF_COMPATIBLE_0=p900-st7789'
printf '%s\n' "$runtime_panel_before" | grep -Fxq 'OF_COMPATIBLE_1=panel-mipi-dbi-spi'
gpio17_at_apply="$(sudo -n pinctrl get 17)"
printf '%s\n' "$gpio17_at_apply" | grep -Fq 'GPIO17 = output'
printf '%s\n' "$gpio17_at_apply" | grep -Eq '\| (hi|lo)([[:space:]]|$)'
driver_at_apply="$(readlink -f /sys/bus/spi/devices/spi0.0/driver 2>/dev/null || true)"
test "$(basename "$driver_at_apply")" = panel-mipi-dbi-spi
framebuffer_console_state_before="$(get_framebuffer_console_state)" || {
  echo 'Refusing TFT migration because the Linux framebuffer console cannot be identified uniquely.' >&2
  exit 1
}
read -r framebuffer_console_path framebuffer_console_binding_before <<< "$framebuffer_console_state_before"
framebuffer_topology_single_tft_fb0 || {
  echo 'Refusing fbcon=map:1 unless the ST7789 is the only registered framebuffer (fb0).' >&2
  exit 1
}
for item in \
  "$display_src:$display_hash" "$display_unit_src:$display_unit_hash" \
  "$backlight_src:$backlight_hash" "$backlight_unit_src:$backlight_unit_hash" \
  "$config_src:$config_hash" "$firmware_src:$firmware_hash"; do
  file=${item%%:*}; expected=${item#*:}
  test -s "$file"
  test "$(sha256sum "$file" | awk '{print $1}')" = "$expected"
done
test "$(systemctl is-active p900-tft-display.service)" = active
test "$(systemctl is-active p900-tft-backlight.service)" = active
test "$(grep -Fxc 'include p900-st7789.txt' "$boot_config")" -eq 1
test "$(sha256sum /boot/firmware/p900-st7789.txt | awk '{print $1}')" = 4489e646e7d6d4df9fb0d57176d052c2bb1513d1356f2063e2d5bd7f52ae7052
for path in "$display" "$display_unit" "$backlight" "$backlight_unit" /lib/firmware/gimbal-st7789.bin /boot/firmware/gimbal-st7789.txt "${release_dropin%/*}" "$release_dropin"; do
  if sudo -n test -e "$path"; then
    echo "Refusing to overwrite an existing unowned Pan-Tilt TFT artifact: $path" >&2
    exit 3
  fi
done

# The new renderer must not already be running. Capture its baseline PID before
# installing or starting the service; later checks require a fresh process.
if ! gimbal_pid="$(systemctl show pan-tilt-gimbal-tft-display.service -p MainPID --value)" \
  || [[ ! "$gimbal_pid" =~ ^[0-9]+$ ]]; then
  echo 'Cannot establish the Pan-Tilt TFT renderer baseline PID' >&2
  exit 1
fi
if [[ "$gimbal_pid" != 0 ]]; then
  echo "Refusing TFT migration while a Pan-Tilt renderer is already running (PID $gimbal_pid)" >&2
  exit 1
fi

gpio17_before="$gpio17_at_apply"
api_pid_before="$(systemctl show pan-tilt-gimbal-api.service -p MainPID --value)"
imu_pid_before="$(systemctl show pan-tilt-gimbal-imu-observer.service -p MainPID --value)"
fan_pid_before="$(systemctl show pan-tilt-gimbal-fan-api.service -p MainPID --value)"
experiment_state_before="$(systemctl show pan-tilt-sine-exp-api.service -p ActiveState --value 2>/dev/null || true)"
experiment_pid_before="$(systemctl show pan-tilt-sine-exp-api.service -p MainPID --value 2>/dev/null || true)"
runtime_panel_before="$(sudo -n cat /sys/bus/spi/devices/spi0.0/uevent)"
printf '%s\n' "$runtime_panel_before" | grep -Fxq 'OF_COMPATIBLE_0=p900-st7789'
printf '%s\n' "$runtime_panel_before" | grep -Fxq 'OF_COMPATIBLE_1=panel-mipi-dbi-spi'
boot_config_before_hash="$(sudo -n sha256sum "$boot_config" | awk '{print $1}')"
cmdline_hash="$(sudo -n sha256sum /boot/firmware/cmdline.txt | awk '{print $1}')"
cursor_arg='vt.global_cursor_default=0'
fbcon_arg='fbcon=map:1'
cmdline_line_count="$(sudo -n awk 'END { print NR }' "$cmdline")"
if [ "$cmdline_line_count" -eq 2 ]; then
  cmdline_first_line="$(sudo -n awk 'NR == 1 { print; exit }' "$cmdline")"
  cmdline_second_line="$(sudo -n awk 'NR == 2 { print; exit }' "$cmdline" | awk '{$1=$1; print}')"
  if [ -z "$cmdline_first_line" ] || [ "$cmdline_second_line" != "$cursor_arg" ]; then
    echo 'Refusing to rewrite a multi-line cmdline.txt with unrecognized content' >&2
    exit 1
  fi
  cmdline_new_content="$cmdline_first_line"
elif [ "$cmdline_line_count" -eq 1 ]; then
  cmdline_new_content="$(sudo -n cat "$cmdline")"
else
  echo 'Expected cmdline.txt to contain exactly one line (or a recognized legacy cursor line)' >&2
  exit 1
fi
if [ -z "${cmdline_new_content//[[:space:]]/}" ]; then
  echo 'Refusing to append to an empty cmdline.txt' >&2
  exit 1
fi
cursor_args="$(printf '%s\n' "$cmdline_new_content" | grep -Eo 'vt[.]global_cursor_default=[^[:space:]]+' || true)"
cursor_count="$(printf '%s\n' "$cursor_args" | awk 'NF { count++ } END { print count + 0 }')"
cursor_value="$(printf '%s\n' "$cursor_args" | awk 'NF { print; exit }')"
if [ "$cursor_count" -gt 1 ] || { [ -n "$cursor_value" ] && [ "$cursor_value" != "$cursor_arg" ]; }; then
  echo 'Refusing conflicting virtual-terminal cursor settings' >&2
  exit 1
fi
if [ -z "$cursor_value" ]; then cmdline_new_content="$cmdline_new_content $cursor_arg"; fi
fbcon_args="$(printf '%s\n' "$cmdline_new_content" | grep -Eo 'fbcon=[^[:space:]]+' || true)"
fbcon_count="$(printf '%s\n' "$fbcon_args" | awk 'NF { count++ } END { print count + 0 }')"
fbcon_value="$(printf '%s\n' "$fbcon_args" | awk 'NF { print; exit }')"
if [ "$fbcon_count" -gt 1 ] || { [ -n "$fbcon_value" ] && [ "$fbcon_value" != "$fbcon_arg" ]; }; then
  echo 'Refusing conflicting framebuffer-console mapping in cmdline.txt' >&2
  exit 1
fi
if [ -z "$fbcon_value" ]; then cmdline_new_content="$cmdline_new_content $fbcon_arg"; fi
cmdline_requires_rewrite=0
if [ "$cmdline_line_count" -ne 1 ] || [ -z "$cursor_value" ] || [ -z "$fbcon_value" ]; then
  cmdline_requires_rewrite=1
fi

verify_dir="$(mktemp -d /tmp/gimbal-tft-migration-verify.XXXXXX)"
verify_root="$verify_dir/root"
mkdir "$verify_dir/miso" "$verify_dir/panel"
(cd "$verify_dir/miso" && sudo -n dtoverlay -D spi0-2cs no_miso)
(cd "$verify_dir/panel" && sudo -n dtoverlay -D mipi-dbi-spi spi0-0 write-only speed=24000000 \
  'compatible=gimbal-st7789\0panel-mipi-dbi-spi' width=240 height=320 reset-gpio=25 dc-gpio=24)
test -s "$verify_dir/miso/dry_run.dtbo"
test -s "$verify_dir/panel/dry_run.dtbo"
sudo -n dtc -I dtb -O dts "$verify_dir/panel/dry_run.dtbo" 2>/dev/null | grep -Fq 'gimbal-st7789'

# Verify the new units against an isolated temporary root. Without --root,
# systemd-analyze checks ExecStart paths on Lyra itself, before this release
# has installed them; this caused a false failure on the backlight helper.
install -d -m 0755 \
  "$verify_root/etc/systemd/system" "$verify_root/usr/local/sbin" "$verify_root/usr/bin"
install -m 0755 "$display_src" \
  "$verify_root/usr/local/sbin/pan-tilt-gimbal-tft-display"
install -m 0755 "$backlight_src" \
  "$verify_root/usr/local/sbin/pan-tilt-gimbal-tft-backlight-on"
# systemd-analyze verifies the executable path, not its runtime; the copied
# harmless executable satisfies the interpreter/dependency path in this root.
install -m 0755 /bin/true "$verify_root/usr/bin/python3"
install -m 0755 /bin/true "$verify_root/usr/bin/true"
install -m 0644 "$display_unit_src" \
  "$verify_root/etc/systemd/system/pan-tilt-gimbal-tft-display.service"
install -m 0644 "$backlight_unit_src" \
  "$verify_root/etc/systemd/system/pan-tilt-gimbal-tft-backlight.service"
for unit in sysinit.target local-fs.target basic.target multi-user.target; do
  printf '%s\n' '[Unit]' "Description=Isolated TFT verifier stub for $unit" 'DefaultDependencies=no' \
    > "$verify_root/etc/systemd/system/$unit"
done
printf '%s\n' '[Unit]' 'Description=Isolated TFT verifier stub for systemd-modules-load' \
  'DefaultDependencies=no' 'Before=basic.target' '[Service]' 'Type=oneshot' 'ExecStart=/usr/bin/true' \
  > "$verify_root/etc/systemd/system/systemd-modules-load.service"
printf '%s\n' 'root:x:0:0:root:/root:/bin/sh' 'chenliangyu:x:1000:1000:Lyra:/home/chenliangyu:/bin/sh' \
  > "$verify_root/etc/passwd"
printf '%s\n' 'root:x:0:' 'video:x:44:chenliangyu' \
  > "$verify_root/etc/group"
sudo -n systemd-analyze verify --root="$verify_root" \
  "$verify_root/etc/systemd/system/pan-tilt-gimbal-tft-display.service" \
  "$verify_root/etc/systemd/system/pan-tilt-gimbal-tft-backlight.service"

sudo -n install -d -o root -g root -m 0700 "$backup_root" "$backup_dir"
for pair in \
  "/usr/local/sbin/p900-tft-display:$backup_dir/p900-tft-display" \
  "/usr/local/sbin/p900-tft-backlight-on:$backup_dir/p900-tft-backlight-on" \
  "/etc/systemd/system/p900-tft-display.service:$backup_dir/p900-tft-display.service" \
  "/etc/systemd/system/p900-tft-backlight.service:$backup_dir/p900-tft-backlight.service" \
  "/lib/firmware/p900-st7789.bin:$backup_dir/p900-st7789.bin" \
  "/boot/firmware/p900-st7789.txt:$backup_dir/p900-st7789.txt" \
  "$boot_config:$backup_dir/config.txt" \
  "/boot/firmware/cmdline.txt:$backup_dir/cmdline.txt"; do
  source=${pair%%:*}; destination=${pair#*:}
  sudo -n cp -a "$source" "$destination"
done
[[ "$framebuffer_console_path" =~ ^/sys/class/vtconsole/vtcon[0-9]+$ ]] \
  && [[ "$framebuffer_console_binding_before" == 0 || "$framebuffer_console_binding_before" == 1 ]]
framebuffer_console_state_now="$(get_framebuffer_console_state)"
[[ "$framebuffer_console_state_now" == "$framebuffer_console_path $framebuffer_console_binding_before" ]] || {
  echo 'Framebuffer console ownership changed after preflight; refusing TFT migration.' >&2
  exit 1
}
printf 'path=%s\nbinding_before=%s\n' \
  "$framebuffer_console_path" "$framebuffer_console_binding_before" \
  | sudo -n tee "$backup_dir/framebuffer-console.txt" >/dev/null
sudo -n chmod 0600 "$backup_dir/framebuffer-console.txt"
framebuffer_console_backup_hash="$(sudo -n sha256sum "$backup_dir/framebuffer-console.txt" | awk '{print $1}')"
printf '%s\n' \
  "release_id=$release_id" "source_commit=$source_commit" \
  "display_sha256=$display_hash" "display_unit_sha256=$display_unit_hash" \
  "backlight_sha256=$backlight_hash" "backlight_unit_sha256=$backlight_unit_hash" \
  "config_sha256=$config_hash" "firmware_sha256=$firmware_hash" \
  "framebuffer_console_before=$framebuffer_console_binding_before" \
  "framebuffer_console_backup_sha256=$framebuffer_console_backup_hash" \
  | sudo -n tee "$backup_dir/manifest.txt" >/dev/null

mutating=1
if [[ "$framebuffer_console_binding_before" == 1 ]]; then
  framebuffer_console_unbind_started=1
  printf '0\n' | sudo -n tee "$framebuffer_console_path/bind" >/dev/null
fi
test "$(sudo -n cat "$framebuffer_console_path/bind")" = 0
for item in \
  "$display_src:$display:root:root:0755" \
  "$display_unit_src:$display_unit:root:root:0644" \
  "$backlight_src:$backlight:root:root:0755" \
  "$backlight_unit_src:$backlight_unit:root:root:0644" \
  "$firmware_src:/lib/firmware/gimbal-st7789.bin:root:root:0644" \
  "$config_src:/boot/firmware/gimbal-st7789.txt:root:root:0644"; do
  source=${item%%:*}; rest=${item#*:}; destination=${rest%%:*}; rest=${rest#*:}
  owner=${rest%%:*}; rest=${rest#*:}; group=${rest%%:*}; mode=${rest#*:}
  temporary="${destination}.gimbal-new.$$"
  sudo -n install -o "$owner" -g "$group" -m "$mode" "$source" "$temporary"
  sudo -n mv "$temporary" "$destination"
done
sudo -n install -d -o root -g root -m 0755 "${release_dropin%/*}"
printf '[Service]\nEnvironment=GIMBAL_RELEASE_ID=%s\nEnvironment=GIMBAL_RELEASE_ARTIFACT_SHA256=%s\n' \
  "$release_id" "$display_hash" > "$verify_dir/95-release.conf"
release_dropin_hash="$(sha256sum "$verify_dir/95-release.conf" | awk '{print $1}')"
sudo -n install -o root -g root -m 0644 "$verify_dir/95-release.conf" "$release_dropin"

# Persist the renamed overlay for the next boot, preserving every other line.
boot_tmp="/boot/firmware/.config.txt.gimbal-migration.$$"
sudo -n cp -a "$boot_config" "$boot_tmp"
sudo -n sed -i 's|^include p900-st7789.txt$|include gimbal-st7789.txt|' "$boot_tmp"
test "$(sudo -n grep -Fxc 'include gimbal-st7789.txt' "$boot_tmp")" -eq 1
test "$(sudo -n grep -Fxc 'include p900-st7789.txt' "$boot_tmp" || true)" -eq 0
new_config_hash="$(sudo -n sha256sum "$boot_tmp" | awk '{print $1}')"
config_change_started=1
sudo -n mv "$boot_tmp" "$boot_config"
config_changed=1

# Persist the cursor-off option for the next boot; this release never reboots.
new_cmdline_hash="$cmdline_hash"
if [ "$cmdline_requires_rewrite" -eq 1 ]; then
  cmdline_tmp="$(sudo -n mktemp /boot/firmware/.cmdline.txt.gimbal-migration.XXXXXX)"
  sudo -n sh -c 'printf "%s" "$1" > "$2"' sh "$cmdline_new_content" "$cmdline_tmp"
  sudo -n chown --reference="$cmdline" "$cmdline_tmp"
  sudo -n chmod --reference="$cmdline" "$cmdline_tmp"
  new_cmdline_hash="$(sudo -n sha256sum "$cmdline_tmp" | awk '{print $1}')"
  cmdline_change_started=1
  sudo -n mv "$cmdline_tmp" "$cmdline"
fi
test "$(sudo -n sha256sum "$cmdline" | awk '{print $1}')" = "$new_cmdline_hash"
test "$(sudo -n awk 'END { print NR }' "$cmdline")" -eq 1
test "$(sudo -n grep -Eo 'vt[.]global_cursor_default=[^[:space:]]+' "$cmdline" | wc -l | tr -d ' ')" -eq 1
test "$(sudo -n grep -Eo 'fbcon=[^[:space:]]+' "$cmdline" | wc -l | tr -d ' ')" -eq 1
sudo -n grep -Fqw "$fbcon_arg" "$cmdline"

# The panel/overlay is boot-loaded. Do not detach or reload its SPI device live;
# the new renderer uses the already-bound 240x320 framebuffer. The renamed
# overlay is persisted for the next boot and remains explicitly unverified here.
sudo -n systemctl disable --now p900-tft-display.service p900-tft-backlight.service
old_renderer_stopped=1
driver_path=''
for attempt in $(seq 1 30); do
  driver_path="$(readlink -f /sys/bus/spi/devices/spi0.0/driver 2>/dev/null || true)"
  if [ "$(basename "$driver_path")" = panel-mipi-dbi-spi ]; then break; fi
  sleep 1
done
test "$(basename "$driver_path")" = panel-mipi-dbi-spi
grep -Fxq 'OF_COMPATIBLE_0=p900-st7789' /sys/bus/spi/devices/spi0.0/uevent
sudo -n systemctl daemon-reload
sudo -n systemctl enable --now pan-tilt-gimbal-tft-backlight.service
test "$(systemctl is-active pan-tilt-gimbal-tft-backlight.service)" = active
gpio9="$(sudo -n pinctrl get 9)"
printf '%s\n' "$gpio9" | grep -Fq 'GPIO9 = output'
printf '%s\n' "$gpio9" | grep -Fq '| hi'
sudo -n systemctl enable --now pan-tilt-gimbal-tft-display.service

status=/run/pan-tilt-gimbal-tft-display/status.json
verified=0
for attempt in $(seq 1 30); do
  if sudo -n systemctl is-active --quiet pan-tilt-gimbal-tft-display.service \
    && sudo -n test -s "$status" \
    && sudo -n /usr/bin/python3 - "$status" "$release_id" "$display_hash" <<'PY'
import json
import sys
from pathlib import Path

payload = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
display = payload.get("display", {})
release = payload.get("runtime_release", {})
assert display.get("state") == "rendered"
assert (display.get("width"), display.get("height")) == (240, 320)
assert release.get("release_id") == sys.argv[2]
assert release.get("artifact_sha256") == sys.argv[3]
assert isinstance(display.get("render_count"), int) and display["render_count"] >= 1
assert isinstance(payload.get("source_errors"), dict)
assert payload["source_errors"].get("api") is None
assert payload["source_errors"].get("fan") is None
PY
  then
    first_count="$(sudo -n /usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["display"]["render_count"])' "$status")"
    sleep 1
    second_count="$(sudo -n /usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["display"]["render_count"])' "$status")"
    if [ "$second_count" -gt "$first_count" ]; then verified=1; break; fi
  fi
  sleep 1
done
test "$verified" -eq 1
test "$(systemctl is-active p900-tft-display.service)" = inactive

# Let the renderer finish its current frame and stop it before reading the
# framebuffer. This avoids saving a torn image while the mmap writer is active.
framebuffer_capture="$backup_dir/gimbal-st7789-frame.ppm"
sudo -n systemctl stop pan-tilt-gimbal-tft-display.service
test "$(systemctl is-active pan-tilt-gimbal-tft-display.service || true)" = inactive
sudo -n /usr/bin/python3 "$display" capture --device-hint spi0.0 --output "$framebuffer_capture"
sudo -n /usr/bin/python3 - "$framebuffer_capture" <<'PY'
import sys
from pathlib import Path

image = Path(sys.argv[1]).read_bytes()
header = b"P6\n240 320\n255\n"
assert image.startswith(header)
assert len(image) == len(header) + 240 * 320 * 3
assert len(set(image[len(header):])) > 2
PY
framebuffer_capture_hash="$(sudo -n sha256sum "$framebuffer_capture" | awk '{print $1}')"
sudo -n systemctl start pan-tilt-gimbal-tft-display.service
capture_renderer_ready=0
capture_pid=''
for attempt in $(seq 1 20); do
  if sudo -n systemctl is-active --quiet pan-tilt-gimbal-tft-display.service \
    && capture_pid="$(systemctl show pan-tilt-gimbal-tft-display.service -p MainPID --value)" \
    && [[ "$capture_pid" =~ ^[1-9][0-9]*$ ]] \
    && [[ "$capture_pid" != "$gimbal_pid" ]] \
    && sudo -n test -s "$status" \
    && first_capture_count="$(sudo -n /usr/bin/python3 - "$status" "$release_id" "$display_hash" "$capture_pid" <<'PY'
import json
import sys
from pathlib import Path

payload = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
display = payload.get("display", {})
release = payload.get("runtime_release", {})
assert display.get("state") == "rendered"
assert isinstance(display.get("render_count"), int) and display["render_count"] >= 1
assert release.get("release_id") == sys.argv[2]
assert release.get("artifact_sha256") == sys.argv[3]
environment = Path("/proc", sys.argv[4], "environ").read_bytes().split(b"\0")
assert f"GIMBAL_RELEASE_ID={sys.argv[2]}".encode() in environment
print(display["render_count"])
PY
    )"
  then
    sleep 1
    second_capture_count="$(sudo -n /usr/bin/python3 - "$status" <<'PY'
import json
import sys
from pathlib import Path

payload = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
print(payload.get("display", {}).get("render_count", 0))
PY
    )"
    if [[ "$second_capture_count" =~ ^[0-9]+$ ]] && [ "$second_capture_count" -gt "$first_capture_count" ]; then
      capture_renderer_ready=1
      break
    fi
  fi
  sleep 1
done
test "$capture_renderer_ready" -eq 1

# Both legacy units were stopped and disabled before either new TFT unit was
# started; do not issue a second control operation after frame verification.
old_units_disabled=1
test "$(systemctl is-enabled pan-tilt-gimbal-tft-display.service)" = enabled
test "$(systemctl is-enabled pan-tilt-gimbal-tft-backlight.service)" = enabled
test "$(systemctl is-active pan-tilt-gimbal-tft-display.service)" = active
test "$(systemctl is-active pan-tilt-gimbal-tft-backlight.service)" = active
framebuffer_console_unbound
test "$(systemctl show pan-tilt-gimbal-api.service -p MainPID --value)" = "$api_pid_before"
test "$(systemctl show pan-tilt-gimbal-imu-observer.service -p MainPID --value)" = "$imu_pid_before"
test "$(systemctl show pan-tilt-gimbal-fan-api.service -p MainPID --value)" = "$fan_pid_before"
test "$(systemctl show pan-tilt-sine-exp-api.service -p ActiveState --value 2>/dev/null || true)" = "$experiment_state_before"
test "$(systemctl show pan-tilt-sine-exp-api.service -p MainPID --value 2>/dev/null || true)" = "$experiment_pid_before"
test "$(sudo -n pinctrl get 17)" = "$gpio17_before"
grep -Fxq 'OF_COMPATIBLE_0=p900-st7789' /sys/bus/spi/devices/spi0.0/uevent
grep -Fxq 'OF_COMPATIBLE_1=panel-mipi-dbi-spi' /sys/bus/spi/devices/spi0.0/uevent
test "$(grep -Fxc 'include gimbal-st7789.txt' "$boot_config")" -eq 1

sudo -n install -d -o root -g root -m 0750 "${receipt%/*}"
sudo -n /usr/bin/python3 - "$receipt" "$release_id" "$source_commit" "$display_hash" "$display_unit_hash" "$backlight_hash" "$backlight_unit_hash" "$config_hash" "$firmware_hash" "$backup_dir" "$driver_path" "$api_pid_before" "$imu_pid_before" "$fan_pid_before" "$framebuffer_capture" "$framebuffer_capture_hash" "$boot_config_before_hash" "$new_config_hash" "$cmdline_hash" "$new_cmdline_hash" "$gpio17_before" "$release_dropin_hash" "$runtime_panel_before" "$framebuffer_console_path" "$framebuffer_console_binding_before" "$framebuffer_console_backup_hash" <<'PY'
import json
import os
import sys
import tempfile
from pathlib import Path

target = Path(sys.argv[1])
payload = {
    "release_id": sys.argv[2], "source_commit": sys.argv[3],
    "display_sha256": sys.argv[4], "display_unit_sha256": sys.argv[5],
    "backlight_sha256": sys.argv[6], "backlight_unit_sha256": sys.argv[7],
    "boot_overlay_sha256": sys.argv[8], "firmware_sha256": sys.argv[9],
    "backup_dir": sys.argv[10], "driver": sys.argv[11],
    "unaffected_pids": {"api": sys.argv[12], "imu": sys.argv[13], "fan": sys.argv[14]},
    "framebuffer_capture": sys.argv[15], "framebuffer_capture_sha256": sys.argv[16],
    "boot_config_before_sha256": sys.argv[17],
    "boot_config_runtime_sha256": sys.argv[18],
    "cmdline_before_sha256": sys.argv[19],
    "cmdline_runtime_sha256": sys.argv[20],
    "gpio17_before": sys.argv[21],
    "release_dropin_sha256": sys.argv[22],
    "runtime_panel_uevent_before": sys.argv[23],
    "runtime_panel_uevent_after": sys.argv[23],
    "framebuffer_console_path": sys.argv[24],
    "framebuffer_console_binding_before": sys.argv[25],
    "framebuffer_console_binding_after": "0",
    "framebuffer_console_backup_sha256": sys.argv[26],
    "runtime_verified": False, "migration_state": "verification_in_progress",
    "boot_persistence_verified": False,
    "reboot_performed": False,
}
fd, temp_name = tempfile.mkstemp(prefix=f".{target.name}.", dir=target.parent)
with os.fdopen(fd, "w", encoding="utf-8") as stream:
    json.dump(payload, stream, separators=(",", ":"))
    stream.write("\n")
os.chmod(temp_name, 0o640)
os.replace(temp_name, target)
PY

printf 'TFT_MIGRATION_RUNTIME_OK release_id=%s driver=%s render_count=%s\n' \
  "$release_id" "$driver_path" "$second_count"
printf 'TFT_MIGRATION_BOOT_CONFIG fbcon=map:1 persisted=yes cold_boot_verified=no reboot_performed=no\n'
printf 'TFT_MIGRATION_FRAMEBUFFER_CONSOLE path=%s bound_before=%s bound_after=0\n' \
  "$framebuffer_console_path" "$framebuffer_console_binding_before"
sudo -n cat "$status"

# Mark the receipt verified only after every runtime check has succeeded. Ignore
# termination signals for the tiny atomic receipt+completion critical section.
trap '' INT TERM
sudo -n /usr/bin/python3 - "$receipt" "$release_id" <<'PY'
import json
import os
import sys
import tempfile
from pathlib import Path

target = Path(sys.argv[1])
payload = json.loads(target.read_text(encoding="utf-8"))
assert payload.get("release_id") == sys.argv[2]
assert payload.get("migration_state") == "verification_in_progress"
payload["runtime_verified"] = True
payload["migration_state"] = "runtime_verified"
fd, temporary = tempfile.mkstemp(prefix=f".{target.name}.", dir=target.parent)
try:
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        json.dump(payload, stream, separators=(",", ":"))
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.chmod(temporary, 0o640)
    os.replace(temporary, target)
except BaseException:
    try:
        os.unlink(temporary)
    except FileNotFoundError:
        pass
    raise
PY
completed=1
mutating=0
trap 'exit 130' INT
trap 'exit 143' TERM
printf 'PERSISTENCE_PENDING reboot_required=yes reboot_performed=no backup=%s\n' "$backup_dir"
printf 'UNTOUCHED api_pid=%s imu_pid=%s fan_pid=%s experiment_state=%s GPIO17=unchanged\n' \
  "$api_pid_before" "$imu_pid_before" "$fan_pid_before" "$experiment_state_before"
sudo -n cat "$receipt"
printf 'FRAMEBUFFER_CAPTURE path=%s sha256=%s\n' "$framebuffer_capture" "$framebuffer_capture_hash"
rm -rf -- "$verify_dir" || true
verify_dir=''
rm -f -- "$display_src" "$display_unit_src" "$backlight_src" "$backlight_unit_src" "$config_src" "$firmware_src" || true
exit 0
REMOTE
