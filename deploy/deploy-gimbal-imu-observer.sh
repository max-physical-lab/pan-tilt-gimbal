#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
target="${1:-chenliangyu@100.99.30.38}"
remote_tool_tmp="/tmp/pan-tilt-gimbal-imu-observer.py.deploy.$$"
remote_unit_tmp="/tmp/pan-tilt-gimbal-imu-observer-deploy-$$.service"
cleanup_remote() {
  ssh -o BatchMode=yes -o ConnectTimeout=3 "$target" \
    rm -f "$remote_tool_tmp" "$remote_unit_tmp" >/dev/null 2>&1 || true
}
trap cleanup_remote EXIT
expected_api_pid="$(ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" \
  'systemctl show pan-tilt-gimbal-api.service -p MainPID --value')"
tool_hash="$(shasum -a 256 "$repo_root/tools/gimbal_imu_observer.py" | awk '{print $1}')"
unit_hash="$(shasum -a 256 "$repo_root/deploy/pan-tilt-gimbal-imu-observer.service" | awk '{print $1}')"

test -n "$expected_api_pid"
test "$expected_api_pid" != "0"
scp -q "$repo_root/tools/gimbal_imu_observer.py" "$target:$remote_tool_tmp"
scp -q "$repo_root/deploy/pan-tilt-gimbal-imu-observer.service" "$target:$remote_unit_tmp"

ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" bash -s -- \
  "$remote_tool_tmp" "$remote_unit_tmp" "$tool_hash" "$unit_hash" "$expected_api_pid" <<'REMOTE'
set -euo pipefail
tool_tmp=$1
unit_tmp=$2
tool_hash=$3
unit_hash=$4
expected_api_pid=$5
tool=/usr/local/libexec/pan-tilt-gimbal-imu-observer.py
unit=/etc/systemd/system/pan-tilt-gimbal-imu-observer.service
backup_dir="/var/backups/pan-tilt-gimbal-imu-observer/$(date +%Y%m%dT%H%M%S)-$$"
installed=0

cleanup() {
  rc=$?
  if [ "$rc" -ne 0 ] && [ "$installed" -eq 1 ]; then
    echo "IMU observer deployment failed; restoring the previous observer and unit" >&2
    sudo -n install -o root -g root -m 0755 "$backup_dir/pan-tilt-gimbal-imu-observer.py" "$tool.restore"
    sudo -n mv -f "$tool.restore" "$tool"
    sudo -n install -o root -g root -m 0644 "$backup_dir/pan-tilt-gimbal-imu-observer.service" "$unit.restore"
    sudo -n mv -f "$unit.restore" "$unit"
    sudo -n systemctl daemon-reload || true
    sudo -n systemctl restart pan-tilt-gimbal-imu-observer.service || true
  fi
  sudo -n rm -f "$tool.new" "$unit.new" "$tool.restore" "$unit.restore" || true
  rm -f "$tool_tmp" "$unit_tmp"
  exit "$rc"
}
trap cleanup EXIT

test "$(hostname -s)" = "Lyra"
test -c /dev/i2c-1
id -nG chenliangyu | tr ' ' '\n' | grep -qx i2c
printf '%s  %s\n' "$tool_hash" "$tool_tmp" | sha256sum -c -
printf '%s  %s\n' "$unit_hash" "$unit_tmp" | sha256sum -c -
sudo -n systemd-analyze verify "$unit_tmp"

old_tool_hash="$(sudo -n sha256sum "$tool" | awk '{print $1}')"
old_unit_hash="$(sudo -n sha256sum "$unit" | awk '{print $1}')"
case "$old_tool_hash" in
  686b79b15062fc27f776f74249f0a985d63fc912e0d0686b8ccc9a41c87219c8|\
  707244655ba35d4ffa6d82d60eeb5ca423c0e57792c84f1f9283acd28beeafbd|\
  0dae378bef69531fc5c565a5022bf7b5647fa6b99172cd1028b24639e1431197) ;;
  *) echo "Refusing to replace unknown observer: $old_tool_hash" >&2; exit 1 ;;
esac
test "$old_unit_hash" = "607dcc113e46a80c8c7e0a05b25cb649f8441ee1373ef072f4bd4bda7e7e6cee"
api_pid_before="$(systemctl show pan-tilt-gimbal-api.service -p MainPID --value)"
fan_pid_before="$(systemctl show pan-tilt-gimbal-fan-api.service -p MainPID --value)"
test "$api_pid_before" = "$expected_api_pid"
gpio17_before="$(sudo -n pinctrl get 17)"

sudo -n install -d -o root -g root -m 0700 "$backup_dir"
sudo -n cp -a "$tool" "$backup_dir/pan-tilt-gimbal-imu-observer.py"
sudo -n cp -a "$unit" "$backup_dir/pan-tilt-gimbal-imu-observer.service"
installed=1
sudo -n install -o root -g root -m 0755 "$tool_tmp" "$tool.new"
sudo -n mv -f "$tool.new" "$tool"
sudo -n install -o root -g root -m 0644 "$unit_tmp" "$unit.new"
sudo -n mv -f "$unit.new" "$unit"
sudo -n systemctl daemon-reload
sudo -n systemctl restart pan-tilt-gimbal-imu-observer.service

attempt=0
while [ "$attempt" -lt 25 ]; do
  if sudo -n systemctl is-active --quiet pan-tilt-gimbal-imu-observer.service \
    && sudo -n test -s /run/pan-tilt-gimbal-imu-observer/status.json \
    && sudo -n grep -q '"state": "sampling_52hz"' /run/pan-tilt-gimbal-imu-observer/status.json \
    && sudo -n grep -q '"gyro_tilt_change_peak_dps"' /run/pan-tilt-gimbal-imu-observer/status.json \
    && sudo -n grep -q '"gravity_direction_change_peak_degrees"' /run/pan-tilt-gimbal-imu-observer/status.json \
    && sudo -n grep -q '"baseline_valid": true' /run/pan-tilt-gimbal-imu-observer/status.json; then
    break
  fi
  attempt=$((attempt + 1))
  sleep 1
done

test "$attempt" -lt 25
actual_api_pid="$(systemctl show pan-tilt-gimbal-api.service -p MainPID --value)"
test "$actual_api_pid" = "$expected_api_pid"
test "$(systemctl show pan-tilt-gimbal-fan-api.service -p MainPID --value)" = "$fan_pid_before"
test "$(sudo -n pinctrl get 17)" = "$gpio17_before"
sudo -n systemctl is-active --quiet pan-tilt-gimbal-imu-observer.service
printf 'Pan-Tilt Gimbal_IMU_OBSERVER_OK baseline=valid sample_rate=52Hz\n'
printf 'API_PID_UNCHANGED=%s FAN_API_PID_UNCHANGED=%s\n' "$actual_api_pid" "$fan_pid_before"
printf 'GPIO17_UNCHANGED=yes FAN_API_UNCHANGED=yes\n'
printf 'BACKUP=%s\n' "$backup_dir"
sudo -n cat /run/pan-tilt-gimbal-imu-observer/status.json
sudo -n journalctl -u pan-tilt-gimbal-imu-observer.service -n 8 --no-pager
installed=0
REMOTE
