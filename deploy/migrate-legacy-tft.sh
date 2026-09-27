#!/usr/bin/env bash
set -euo pipefail

# One-time, reversible migration from the installed P900-labelled TFT stack to
# the Pan-Tilt stack. This never touches CAN, GPIO17, motor commands, or reboots.
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
target="${1:-chenliangyu@100.99.30.38}"
expected_target="chenliangyu@100.99.30.38"
if [[ "$target" != "$expected_target" ]]; then
  printf 'Refusing unexpected Lyra target: %s\n' "$target" >&2
  exit 2
fi

cd "$repo_root"
artifacts=(
  tools/gimbal_tft_display.py
  deploy/pan-tilt-gimbal-tft-display.service
  deploy/pan-tilt-gimbal-tft-backlight-on.sh
  deploy/pan-tilt-gimbal-tft-backlight.service
  deploy/pan-tilt-gimbal-st7789-config.txt
)
for path in "${artifacts[@]}" deploy/migrate-legacy-tft.sh; do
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
printf '%s\n' "$gpio17" | grep -Fq '| hi'
dtoverlay -l | grep -F 'mipi-dbi-spi' | grep -Fq 'compatible=p900-st7789'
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

lock=/run/lock/pan-tilt-gimbal-tft-migration.lock
exec 9>"$lock"
flock -n 9 || { echo 'Another TFT migration owns the release lock' >&2; exit 3; }
backup_root=/var/backups/pan-tilt-gimbal-tft-migrations
backup_dir="$backup_root/$(date -u +%Y%m%dT%H%M%SZ)-${release_id:0:12}"
receipt="/var/lib/pan-tilt-gimbal/releases/tft-migration-$release_id.json"
boot_config=/boot/firmware/config.txt
display=/usr/local/sbin/pan-tilt-gimbal-tft-display
display_unit=/etc/systemd/system/pan-tilt-gimbal-tft-display.service
backlight=/usr/local/sbin/pan-tilt-gimbal-tft-backlight-on
backlight_unit=/etc/systemd/system/pan-tilt-gimbal-tft-backlight.service
release_dropin=/etc/systemd/system/pan-tilt-gimbal-tft-display.service.d/95-release.conf
release_dropin_hash=''
overlay_migration_started=0
config_changed=0
old_renderer_stopped=0
old_units_disabled=0
completed=0
mutating=0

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
    if [ "$overlay_migration_started" -eq 1 ]; then
      current_overlays="$(sudo -n dtoverlay -l 2>/dev/null || true)"
      if ! printf '%s\n' "$current_overlays" | grep -Fq 'compatible=p900-st7789'; then
        if printf '%s\n' "$current_overlays" | grep -Fq 'mipi-dbi-spi'; then
          sudo -n dtoverlay -r mipi-dbi-spi >/dev/null 2>&1 || rollback_failed=1
        fi
        if ! sudo -n dtoverlay mipi-dbi-spi spi0-0 write-only speed=24000000 \
          'compatible=p900-st7789\0panel-mipi-dbi-spi' width=240 height=320 reset-gpio=25 dc-gpio=24; then
          echo 'ROLLBACK_ERROR: could not restore the known P900 overlay; do not reboot' >&2
          rollback_failed=1
        fi
      fi
    fi
    if [ "$config_changed" -eq 1 ]; then
      current_config_hash="$(sudo -n sha256sum "$boot_config" | awk '{print $1}')"
      if [ "$current_config_hash" = "$new_config_hash" ]; then
        if sudo -n install -o root -g root -m 0644 "$backup_dir/config.txt" "$boot_config.rollback" \
          && sudo -n mv "$boot_config.rollback" "$boot_config"; then
          :
        else
          echo 'ROLLBACK_ERROR: could not atomically restore boot config' >&2
          rollback_failed=1
        fi
      else
        echo 'ROLLBACK_ERROR: boot config changed concurrently; preserved it for manual reconciliation' >&2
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
    restored_overlays="$(sudo -n dtoverlay -l 2>/dev/null || true)"
    printf '%s\n' "$restored_overlays" | grep -Fq 'compatible=p900-st7789' || rollback_failed=1
    current_config_hash="$(sudo -n sha256sum "$boot_config" 2>/dev/null | awk '{print $1}' || true)"
    original_config_hash="$(sudo -n sha256sum "$backup_dir/config.txt" 2>/dev/null | awk '{print $1}' || true)"
    [ -n "$current_config_hash" ] && [ "$current_config_hash" = "$original_config_hash" ] || rollback_failed=1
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
    if [ "$old_units_disabled" -eq 1 ]; then
      echo 'Legacy P900 TFT units were re-enabled during rollback' >&2
    fi
    if sudo -n test -s "$receipt"; then
      if [ "$rollback_failed" -eq 0 ]; then recovery_state=rolled_back; else recovery_state=recovery_incomplete; fi
      if ! sudo -n /usr/bin/python3 - "$receipt" "$recovery_state" <<'PY'
import json
import os
import sys
import tempfile
from pathlib import Path

target = Path(sys.argv[1])
payload = json.loads(target.read_text(encoding="utf-8"))
payload["runtime_verified"] = False
payload["migration_state"] = sys.argv[2]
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
      echo "TFT_MIGRATION_ROLLED_BACK backup=$backup_dir old_renderer=active old_overlay=restored reboot_performed=no" >&2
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
overlay_at_apply="$(sudo -n dtoverlay -l)"
printf '%s\n' "$overlay_at_apply" | grep -Fq 'compatible=p900-st7789'
printf '%s\n' "$overlay_at_apply" | grep -Fq 'spi0-2cs'
gpio17_at_apply="$(sudo -n pinctrl get 17)"
printf '%s\n' "$gpio17_at_apply" | grep -Fq 'GPIO17 = output'
printf '%s\n' "$gpio17_at_apply" | grep -Fq '| hi'
driver_at_apply="$(readlink -f /sys/bus/spi/devices/spi0.0/driver 2>/dev/null || true)"
test "$(basename "$driver_at_apply")" = panel-mipi-dbi-spi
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
for path in "$display" "$display_unit" "$backlight" "$backlight_unit" /lib/firmware/gimbal-st7789.bin /boot/firmware/gimbal-st7789.txt "$release_dropin"; do
  if sudo -n test -e "$path"; then
    echo "Refusing to overwrite an existing unowned Pan-Tilt TFT artifact: $path" >&2
    exit 3
  fi
done

gpio17_before="$gpio17_at_apply"
api_pid_before="$(systemctl show pan-tilt-gimbal-api.service -p MainPID --value)"
imu_pid_before="$(systemctl show pan-tilt-gimbal-imu-observer.service -p MainPID --value)"
fan_pid_before="$(systemctl show pan-tilt-gimbal-fan-api.service -p MainPID --value)"
experiment_state_before="$(systemctl show pan-tilt-sine-exp-api.service -p ActiveState --value 2>/dev/null || true)"
experiment_pid_before="$(systemctl show pan-tilt-sine-exp-api.service -p MainPID --value 2>/dev/null || true)"
overlay_before="$(sudo -n dtoverlay -l)"
printf '%s\n' "$overlay_before" | grep -Fq 'compatible=p900-st7789'
printf '%s\n' "$overlay_before" | grep -Fq 'spi0-2cs'

verify_dir="$(mktemp -d /tmp/gimbal-tft-migration-verify.XXXXXX)"
mkdir "$verify_dir/miso" "$verify_dir/panel"
(cd "$verify_dir/miso" && sudo -n dtoverlay -D spi0-2cs no_miso)
(cd "$verify_dir/panel" && sudo -n dtoverlay -D mipi-dbi-spi spi0-0 write-only speed=24000000 \
  'compatible=gimbal-st7789\0panel-mipi-dbi-spi' width=240 height=320 reset-gpio=25 dc-gpio=24)
test -s "$verify_dir/miso/dry_run.dtbo"
test -s "$verify_dir/panel/dry_run.dtbo"
sudo -n dtc -I dtb -O dts "$verify_dir/panel/dry_run.dtbo" 2>/dev/null | grep -Fq 'gimbal-st7789'
sudo -n install -o root -g root -m 0644 "$display_unit_src" "$verify_dir/pan-tilt-gimbal-tft-display.service"
sudo -n install -o root -g root -m 0644 "$backlight_unit_src" "$verify_dir/pan-tilt-gimbal-tft-backlight.service"
sudo -n systemd-analyze verify \
  "$verify_dir/pan-tilt-gimbal-tft-display.service" \
  "$verify_dir/pan-tilt-gimbal-tft-backlight.service"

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
printf '%s\n' \
  "release_id=$release_id" "source_commit=$source_commit" \
  "display_sha256=$display_hash" "display_unit_sha256=$display_unit_hash" \
  "backlight_sha256=$backlight_hash" "backlight_unit_sha256=$backlight_unit_hash" \
  "config_sha256=$config_hash" "firmware_sha256=$firmware_hash" \
  | sudo -n tee "$backup_dir/manifest.txt" >/dev/null

mutating=1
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
sudo -n mv "$boot_tmp" "$boot_config"
config_changed=1
new_config_hash="$(sudo -n sha256sum "$boot_config" | awk '{print $1}')"

# Stop the only legacy framebuffer writer before changing the live overlay.
sudo -n systemctl stop p900-tft-display.service
old_renderer_stopped=1
overlay_migration_started=1
sudo -n dtoverlay -r mipi-dbi-spi
if ! sudo -n dtoverlay -l | grep -Fq 'spi0-2cs'; then sudo -n dtoverlay spi0-2cs no_miso; fi
sudo -n dtoverlay mipi-dbi-spi spi0-0 write-only speed=24000000 \
  'compatible=gimbal-st7789\0panel-mipi-dbi-spi' width=240 height=320 reset-gpio=25 dc-gpio=24
driver_path=''
for attempt in $(seq 1 30); do
  driver_path="$(readlink -f /sys/bus/spi/devices/spi0.0/driver 2>/dev/null || true)"
  if [ "$(basename "$driver_path")" = panel-mipi-dbi-spi ]; then break; fi
  sleep 1
done
test "$(basename "$driver_path")" = panel-mipi-dbi-spi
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
for attempt in $(seq 1 20); do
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
assert isinstance(display.get("render_count"), int) and display["render_count"] >= 1
assert release.get("release_id") == sys.argv[2]
assert release.get("artifact_sha256") == sys.argv[3]
PY
  then
    capture_renderer_ready=1
    break
  fi
  sleep 1
done
test "$capture_renderer_ready" -eq 1

# Retire old names only after the new renderer has produced multiple fresh
# frames and its process-reported source hash matches this release.
sudo -n systemctl disable --now p900-tft-display.service p900-tft-backlight.service
old_units_disabled=1
test "$(systemctl is-enabled pan-tilt-gimbal-tft-display.service)" = enabled
test "$(systemctl is-enabled pan-tilt-gimbal-tft-backlight.service)" = enabled
test "$(systemctl is-active pan-tilt-gimbal-tft-display.service)" = active
test "$(systemctl is-active pan-tilt-gimbal-tft-backlight.service)" = active
test "$(systemctl show pan-tilt-gimbal-api.service -p MainPID --value)" = "$api_pid_before"
test "$(systemctl show pan-tilt-gimbal-imu-observer.service -p MainPID --value)" = "$imu_pid_before"
test "$(systemctl show pan-tilt-gimbal-fan-api.service -p MainPID --value)" = "$fan_pid_before"
test "$(systemctl show pan-tilt-sine-exp-api.service -p ActiveState --value 2>/dev/null || true)" = "$experiment_state_before"
test "$(systemctl show pan-tilt-sine-exp-api.service -p MainPID --value 2>/dev/null || true)" = "$experiment_pid_before"
test "$(sudo -n pinctrl get 17)" = "$gpio17_before"
sudo -n dtoverlay -l | grep -Fq 'compatible=gimbal-st7789'
test "$(grep -Fxc 'include gimbal-st7789.txt' "$boot_config")" -eq 1

sudo -n install -d -o root -g root -m 0750 "${receipt%/*}"
sudo -n /usr/bin/python3 - "$receipt" "$release_id" "$source_commit" "$display_hash" "$display_unit_hash" "$backlight_hash" "$backlight_unit_hash" "$config_hash" "$firmware_hash" "$backup_dir" "$driver_path" "$api_pid_before" "$imu_pid_before" "$fan_pid_before" "$framebuffer_capture" "$framebuffer_capture_hash" <<'PY'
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
