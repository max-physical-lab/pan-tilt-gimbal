#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
target="${1:-chenliangyu@100.99.30.38}"
suffix="$$"
remote_display="/tmp/pan-tilt-gimbal-tft-display.status.${suffix}"
remote_unit="/tmp/pan-tilt-gimbal-tft-display.service.status.${suffix}"
cleanup_remote() {
  ssh -o BatchMode=yes -o ConnectTimeout=3 "$target" \
    rm -f "$remote_display" "$remote_unit" >/dev/null 2>&1 || true
}
trap cleanup_remote EXIT

display_hash="$(shasum -a 256 "$repo_root/tools/gimbal_tft_display.py" | awk '{print $1}')"
unit_hash="$(shasum -a 256 "$repo_root/deploy/units/pan-tilt-gimbal-tft-display.service" | awk '{print $1}')"
scp -q "$repo_root/tools/gimbal_tft_display.py" "$target:$remote_display"
scp -q "$repo_root/deploy/units/pan-tilt-gimbal-tft-display.service" "$target:$remote_unit"

ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" bash -s -- \
  "$remote_display" "$remote_unit" "$display_hash" "$unit_hash" <<'REMOTE'
set -euo pipefail
display_tmp=$1
unit_tmp=$2
display_hash=$3
unit_hash=$4
unit_verify="${unit_tmp%/*}/pan-tilt-gimbal-tft-display-verify-$$.service"
display=/usr/local/sbin/pan-tilt-gimbal-tft-display
unit=/etc/systemd/system/pan-tilt-gimbal-tft-display.service
backup_root=/var/backups/gimbal-tft-status
backup_dir="$backup_root/$(date +%Y%m%dT%H%M%S)-$$"
installed=0

cleanup() {
  rc=$?
  if [ "$rc" -ne 0 ] && [ "$installed" -eq 1 ]; then
    echo "TFT status deployment failed; restoring the previous display program and unit" >&2
    if sudo -n test -f "$backup_dir/pan-tilt-gimbal-tft-display"; then
      sudo -n install -o root -g root -m 0755 "$backup_dir/pan-tilt-gimbal-tft-display" "$display.restore"
      sudo -n mv -f "$display.restore" "$display"
    else
      sudo -n rm -f "$display"
    fi
    if sudo -n test -f "$backup_dir/pan-tilt-gimbal-tft-display.service"; then
      sudo -n install -o root -g root -m 0644 "$backup_dir/pan-tilt-gimbal-tft-display.service" "$unit.restore"
      sudo -n mv -f "$unit.restore" "$unit"
    else
      sudo -n rm -f "$unit"
    fi
    sudo -n systemctl daemon-reload || true
    sudo -n systemctl restart pan-tilt-gimbal-tft-display.service || true
  fi
  rm -f "$display_tmp" "$unit_tmp" "$unit_verify"
  exit "$rc"
}
trap cleanup EXIT

test "$(hostname -s)" = "Lyra"
sudo -n true
printf '%s  %s\n' "$display_hash" "$display_tmp" | sha256sum -c -
printf '%s  %s\n' "$unit_hash" "$unit_tmp" | sha256sum -c -
cp "$unit_tmp" "$unit_verify"
sudo -n systemd-analyze verify "$unit_verify"
sudo -n systemctl is-active --quiet pan-tilt-gimbal-tft-backlight.service

# Confirm the running panel and its exact framebuffer before changing only the
# renderer service. This deployment does not alter boot overlays or reboot.
panel_driver="$(readlink -f /sys/bus/spi/devices/spi0.0/driver 2>/dev/null || true)"
test "$(basename "$panel_driver")" = "panel-mipi-dbi-spi"
framebuffer=""
for graphic in /sys/class/graphics/fb[0-9]*; do
  [ -e "$graphic/device" ] || continue
  device_path="$(readlink -f "$graphic/device" 2>/dev/null || true)"
  case "$device_path" in
    */spi0.0|*/spi0.0/*)
      framebuffer="/dev/${graphic##*/}"
      break
      ;;
  esac
done
test -n "$framebuffer"
test -c "$framebuffer"

# Refuse to replace anything other than the known deployed static renderer.
old_display_hash="$(sudo -n sha256sum "$display" | awk '{print $1}')"
old_unit_hash="$(sudo -n sha256sum "$unit" | awk '{print $1}')"
case "$old_display_hash" in
  5beff6c148742340c11d61f164709bd18350d4eda9402fea7f157107b8c7d96b|\
  caac53661a94624e6c69f4a6bf6a9178650bab3394d844f7d7f93d85f6895460|\
  7cf1ffd4f49fd534d02647a8805e8fa1f4dd7dbe0eab40b7cf67a49c7d014862) ;;
  *) echo "Refusing to replace unknown TFT renderer: $old_display_hash" >&2; exit 1 ;;
esac
case "$old_unit_hash" in
  ad70fe1f17dbb5653975c21dcf6e6828989c0c1625bbae992e63413a9e5a9003|\
  05933c82c2c075b01d39040e5a69b3bbf8bbcfc676b8e6e7d29ebb6fcbd2cb7d) ;;
  *) echo "Refusing to replace unknown TFT unit: $old_unit_hash" >&2; exit 1 ;;
esac

api_pid_before="$(systemctl show pan-tilt-gimbal-api.service -p MainPID --value)"
imu_pid_before="$(systemctl show pan-tilt-gimbal-imu-observer.service -p MainPID --value)"
fan_pid_before="$(systemctl show pan-tilt-gimbal-fan-api.service -p MainPID --value)"
gpio17_before="$(sudo -n pinctrl get 17)"

sudo -n install -d -o root -g root -m 0700 "$backup_dir"
sudo -n cp -a "$display" "$backup_dir/pan-tilt-gimbal-tft-display"
sudo -n cp -a "$unit" "$backup_dir/pan-tilt-gimbal-tft-display.service"
installed=1
sudo -n install -o root -g root -m 0755 "$display_tmp" "$display.new"
sudo -n mv -f "$display.new" "$display"
sudo -n install -o root -g root -m 0644 "$unit_tmp" "$unit.new"
sudo -n mv -f "$unit.new" "$unit"
test "$(sudo -n sha256sum "$display" | awk '{print $1}')" = "$display_hash"
test "$(sudo -n sha256sum "$unit" | awk '{print $1}')" = "$unit_hash"

sudo -n systemctl daemon-reload
sudo -n systemctl restart pan-tilt-gimbal-tft-display.service
attempt=0
while [ "$attempt" -lt 25 ]; do
  if sudo -n systemctl is-active --quiet pan-tilt-gimbal-tft-display.service \
    && sudo -n test -s /run/pan-tilt-gimbal-tft-display/status.json \
    && sudo -n /usr/bin/python3 -c '
import json
from pathlib import Path
payload = json.loads(Path("/run/pan-tilt-gimbal-tft-display/status.json").read_text())
display = payload.get("display", {})
assert display.get("state") == "rendered"
assert (display.get("width"), display.get("height")) == (240, 320)
assert isinstance(display.get("render_count"), int) and display["render_count"] > 0
assert isinstance(payload.get("source_errors"), dict)
' 2>/dev/null; then
    break
  fi
  attempt=$((attempt + 1))
  sleep 1
done
test "$attempt" -lt 25
test "$(systemctl is-active pan-tilt-gimbal-tft-display.service)" = "active"
test "$(systemctl show pan-tilt-gimbal-api.service -p MainPID --value)" = "$api_pid_before"
test "$(systemctl show pan-tilt-gimbal-imu-observer.service -p MainPID --value)" = "$imu_pid_before"
test "$(systemctl show pan-tilt-gimbal-fan-api.service -p MainPID --value)" = "$fan_pid_before"
test "$(sudo -n pinctrl get 17)" = "$gpio17_before"

echo "PI_TFT_STATUS_OK service=active framebuffer=$framebuffer driver=$panel_driver refresh=1s"
echo "API_PID_UNCHANGED=$api_pid_before IMU_PID_UNCHANGED=$imu_pid_before FAN_API_PID_UNCHANGED=$fan_pid_before"
echo "GPIO17_UNCHANGED=yes FAN_API_UNCHANGED=yes BOOT_CONFIG_TOUCHED=no REBOOTED=no"
sudo -n cat /run/pan-tilt-gimbal-tft-display/status.json
sudo -n journalctl -u pan-tilt-gimbal-tft-display.service -n 8 --no-pager
installed=0
REMOTE
