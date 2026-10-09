#!/usr/bin/env bash
set -euo pipefail

fan_output_mode="${GIMBAL_FAN_OUTPUT:-gpio_on_off}"
case "$fan_output_mode" in
  gpio_on_off) ;;
  pwm_sysfs)
    # Supply-side PWM is hardware-specific. A static GPIO read is not proof
    # that the fan accepts 25 kHz power switching.
    if [[ "${GIMBAL_FAN_WIRING_CONFIRMED:-}" != "active-high-mosfet-supply-25khz-compatible" ]]; then
      echo "Refusing fan PWM deployment. Verify the exact fan model and MOSFET topology first; then set GIMBAL_FAN_WIRING_CONFIRMED=active-high-mosfet-supply-25khz-compatible." >&2
      exit 2
    fi
    ;;
  *)
    echo "GIMBAL_FAN_OUTPUT must be gpio_on_off or pwm_sysfs" >&2
    exit 2
    ;;
esac

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
target="${1:-chenliangyu@100.99.30.38}"
panel_label="gui/$(id -u)/com.chenliangyu.pan-tilt-gimbal-panel"
sources=(
  "$repo_root/src/gimbalctl/hardware/fan.py"
  "$repo_root/tools/gimbal_fan_api.py"
  "$repo_root/tools/gimbal_fan_failsafe.py"
  "$repo_root/deploy/units/pan-tilt-gimbal-fan-api.service"
)
hashes=()
remotes=()
for index in "${!sources[@]}"; do
  hashes+=("$(shasum -a 256 "${sources[$index]}" | awk '{print $1}')")
  remotes+=("/tmp/gimbal-fan-deploy-$$-$index")
done
cleanup_remote() {
  ssh -o BatchMode=yes -o ConnectTimeout=3 "$target" rm -f "${remotes[@]}" >/dev/null 2>&1 || true
}
trap cleanup_remote EXIT

launchctl print "$panel_label" >/dev/null
for index in "${!sources[@]}"; do
  scp -q "${sources[$index]}" "$target:${remotes[$index]}"
done

ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" bash -s -- \
  "${remotes[@]}" "${hashes[@]}" "$fan_output_mode" <<'REMOTE'
set -euo pipefail
remote_fan=$1
remote_api=$2
remote_failsafe=$3
remote_service=$4
hash_fan=$5
hash_api=$6
hash_failsafe=$7
hash_service=$8
output_mode=$9
root=/home/chenliangyu/pan-tilt-gimbal
live_fan=$root/src/gimbalctl/hardware/fan.py
live_api=$root/tools/gimbal_fan_api.py
live_failsafe=$root/tools/gimbal_fan_failsafe.py
live_service=/etc/systemd/system/pan-tilt-gimbal-fan-api.service
boot_config=/boot/firmware/config.txt
config_backup=
backup_dir="/var/backups/pan-tilt-gimbal-fan-api/$(date -u +%Y%m%dT%H%M%SZ)-$$"
unit_verify="/tmp/pan-tilt-gimbal-fan-api-verify-$$.service"
effective_driver=linux_pwm_sysfs
[ "$output_mode" = gpio_on_off ] && effective_driver=gpio_on_off
overlay_added=no
config_changed=no
deployment_started=no
live_files_backed_up=no
fan_was_active="$(systemctl is-active pan-tilt-gimbal-fan-api.service 2>/dev/null || true)"
fan_was_enabled="$(systemctl is-enabled pan-tilt-gimbal-fan-api.service 2>/dev/null || true)"
motor_api_pid_before="$(systemctl show -p MainPID --value pan-tilt-gimbal-api.service)"
gpio17_before="$(sudo -n pinctrl get 17)"
old_fan_status="$(curl -fsS --max-time 3 http://100.99.30.38:8766/api/fan/status 2>/dev/null || true)"
old_fan_enabled=""
if [ -n "$old_fan_status" ]; then
  old_fan_enabled="$(printf '%s' "$old_fan_status" | /usr/bin/python3 -c 'import json,sys; print("true" if json.load(sys.stdin)["fan"].get("enabled") else "false")')"
fi

rollback() {
  result=$?
  trap - EXIT
  if [ "$result" -eq 0 ] || [ "$deployment_started" != yes ]; then
    rm -f "$unit_verify"
    exit "$result"
  fi
  echo "Fan control deployment failed; restoring prior fan service and boot configuration" >&2
  rollback_failed=no
  sudo -n systemctl stop pan-tilt-gimbal-fan-api.service 2>/dev/null || true
  if [ "$overlay_added" = yes ]; then
    sudo -n dtoverlay -r pwm-gpio 2>/dev/null || rollback_failed=yes
  fi
  if [ "$live_files_backed_up" = yes ]; then
    for path in "$live_fan" "$live_api" "$live_failsafe" "$live_service"; do
      backup="$backup_dir/$(basename "$path")"
      if sudo -n test -e "$backup"; then
        sudo -n cp -p "$backup" "$path" || rollback_failed=yes
      else
        sudo -n rm -f "$path" || rollback_failed=yes
      fi
    done
  fi
  if [ "$config_changed" = yes ] && [ -n "$config_backup" ]; then
    sudo -n cp -p "$config_backup" "$boot_config" || rollback_failed=yes
  fi
  sudo -n systemctl daemon-reload || rollback_failed=yes
  case "$fan_was_enabled" in
    enabled|enabled-runtime) sudo -n systemctl enable pan-tilt-gimbal-fan-api.service 2>/dev/null || rollback_failed=yes ;;
    *) sudo -n systemctl disable pan-tilt-gimbal-fan-api.service 2>/dev/null || true ;;
  esac
  if [ "$fan_was_active" = active ]; then
    sudo -n systemctl start pan-tilt-gimbal-fan-api.service || rollback_failed=yes
    if [ -n "$old_fan_enabled" ]; then
      curl -fsS --max-time 3 -X POST -H 'Content-Type: application/json' \
        -d "{\"enabled\":$old_fan_enabled}" \
        http://100.99.30.38:8766/api/fan/power >/dev/null || rollback_failed=yes
    fi
  fi
  sudo -n rm -f "$live_fan.new" "$live_api.new" "$live_failsafe.new" "$live_service.new" "$unit_verify"
  if [ "$rollback_failed" = yes ]; then
    echo "FAN_ROLLBACK_FAILED manual inspection required" >&2
    exit 2
  fi
  echo "FAN_ROLLBACK_VERIFIED" >&2
  exit "$result"
}
trap rollback EXIT

test "$(hostname -s)" = Lyra
sudo -n true
for pair in \
  "$remote_fan:$hash_fan" "$remote_api:$hash_api" \
  "$remote_failsafe:$hash_failsafe" "$remote_service:$hash_service"; do
  file=${pair%%:*}
  expected=${pair#*:}
  test -s "$file"
  test "$(sha256sum "$file" | awk '{print $1}')" = "$expected"
done
cp "$remote_service" "$unit_verify"
sudo -n sed -i "s/^Environment=GIMBAL_FAN_OUTPUT=.*/Environment=GIMBAL_FAN_OUTPUT=$output_mode/" "$unit_verify"
service_user=chenliangyu
[ "$output_mode" = pwm_sysfs ] && service_user=root
sudo -n sed -i "s/^User=.*/User=$service_user/" "$unit_verify"
sudo -n systemd-analyze verify "$unit_verify"

if [ "$output_mode" = pwm_sysfs ]; then
# A pre-existing software-PWM chip is accepted only when this deployment's
# exact GPIO26 boot overlay is already present. Never guess another chip's pin.
marker_begin='# BEGIN Pan-Tilt Gimbal board-cooling PWM'
marker_end='# END Pan-Tilt Gimbal board-cooling PWM'
managed_block="$(sudo -n sed -n "/^$marker_begin$/,/^$marker_end$/p" "$boot_config" 2>/dev/null || true)"
expected_block="$marker_begin
[all]
dtoverlay=pwm-gpio,gpio=26
$marker_end"
pwm_chip_count=0
for chip in /sys/class/pwm/pwmchip*; do
  [ -e "$chip/device/driver" ] || continue
  driver="$(basename "$(readlink -f "$chip/device/driver")")"
  [ "$driver" = pwm-gpio ] && pwm_chip_count=$((pwm_chip_count + 1))
done
if [ "$pwm_chip_count" -gt 0 ] && [ "$managed_block" != "$expected_block" ]; then
  echo "Refusing to use an unmanaged pwm-gpio overlay; verify its pin and remove conflicting PWM configuration first." >&2
  exit 1
fi
if [ "$managed_block" != "$expected_block" ]; then
  if sudo -n grep -Eq '^[[:space:]]*dtoverlay[[:space:]=]+(pwm-gpio([,[:space:]]|$)|pwm-gpio-fan([,[:space:]]|$))' "$boot_config"; then
    echo "Refusing conflicting pwm-gpio boot configuration." >&2
    exit 1
  fi
  config_backup="$backup_dir/config.txt"
  sudo -n install -d -o root -g root -m 0700 "$backup_dir"
  sudo -n cp -p "$boot_config" "$config_backup"
  deployment_started=yes
  config_tmp="/tmp/gimbal-fan-config-$$"
  sudo -n sh -c 'cat "$1"; printf "\n%s\n[all]\ndtoverlay=pwm-gpio,gpio=26\n%s\n" "$2" "$3"' sh "$boot_config" "$marker_begin" "$marker_end" >"$config_tmp"
  sudo -n install -o root -g root -m 0644 "$config_tmp" "${boot_config}.new"
  sudo -n mv -f "${boot_config}.new" "$boot_config"
  rm -f "$config_tmp"
  config_changed=yes
fi

if [ "$pwm_chip_count" -eq 0 ]; then
  deployment_started=yes
  if [ "$fan_was_active" = active ]; then sudo -n systemctl stop pan-tilt-gimbal-fan-api.service; fi
  overlay_added=yes
  sudo -n dtoverlay pwm-gpio gpio=26
fi
pwm_chip_count=0
for chip in /sys/class/pwm/pwmchip*; do
  [ -e "$chip/device/driver" ] || continue
  driver="$(basename "$(readlink -f "$chip/device/driver")")"
  [ "$driver" = pwm-gpio ] && pwm_chip_count=$((pwm_chip_count + 1))
done
test "$pwm_chip_count" -eq 1
sudo -n /usr/bin/python3 -c '
import glob, os, struct, sys
matches = []
for chip in glob.glob("/sys/class/pwm/pwmchip*"):
    if os.path.basename(os.path.realpath(os.path.join(chip, "device", "driver"))) != "pwm-gpio":
        continue
    prop = os.path.join(os.path.realpath(os.path.join(chip, "device", "of_node")), "gpios")
    try:
        raw = open(prop, "rb").read()
    except OSError as exc:
        raise SystemExit(f"Cannot verify {chip} device-tree GPIO mapping: {exc}")
    if len(raw) != 12:
        raise SystemExit(f"Cannot verify {chip} device-tree GPIO mapping: invalid gpios size {len(raw)}")
    _, gpio, _ = struct.unpack(">III", raw)
    if gpio == 26:
        matches.append(chip)
if len(matches) != 1:
    raise SystemExit(f"Expected exactly one pwm-gpio mapped to GPIO26; found {len(matches)}")
print(f"PWM_GPIO_MAPPING_OK gpio=26 device={matches[0]}")
'
fi

sudo -n install -d -o root -g root -m 0700 "$backup_dir"
for path in "$live_fan" "$live_api" "$live_failsafe" "$live_service"; do
  if sudo -n test -e "$path"; then sudo -n cp -p "$path" "$backup_dir/$(basename "$path")"; fi
done
live_files_backed_up=yes
deployment_started=yes
sudo -n install -o chenliangyu -g chenliangyu -m 0644 "$remote_fan" "$live_fan.new"
sudo -n install -o chenliangyu -g chenliangyu -m 0755 "$remote_api" "$live_api.new"
sudo -n install -o root -g root -m 0755 "$remote_failsafe" "$live_failsafe.new"
deployment_started=yes
sudo -n install -o root -g root -m 0644 "$unit_verify" "$live_service.new"
sudo -n systemctl stop pan-tilt-gimbal-fan-api.service 2>/dev/null || true
sudo -n mv -f "$live_fan.new" "$live_fan"
sudo -n mv -f "$live_api.new" "$live_api"
sudo -n mv -f "$live_failsafe.new" "$live_failsafe"
sudo -n mv -f "$live_service.new" "$live_service"
sudo -n systemctl daemon-reload
sudo -n systemctl enable pan-tilt-gimbal-fan-api.service
sudo -n systemctl restart pan-tilt-gimbal-fan-api.service

attempt=0
while [ "$attempt" -lt 20 ]; do
  if curl -fsS --max-time 3 http://100.99.30.38:8766/api/fan/status 2>/dev/null | \
    /usr/bin/python3 -c 'import json,sys; f=json.load(sys.stdin)["fan"]; sys.exit(0 if f.get("pin")==26 and f.get("driver")==sys.argv[1] and f.get("mode")=="auto" and f.get("output_configured") and f.get("temperature_source")=="pi_cpu_thermal_sensor" and f.get("target_temperature_c")==50.0 else 1)' "$effective_driver" 2>/dev/null; then
    break
  fi
  attempt=$((attempt + 1))
  sleep 1
done
test "$attempt" -lt 20
test "$(systemctl is-active pan-tilt-gimbal-fan-api.service)" = active
test "$(systemctl is-active pan-tilt-gimbal-api.service)" = active
test "$(systemctl show -p MainPID --value pan-tilt-gimbal-api.service)" = "$motor_api_pid_before"
test "$(sudo -n pinctrl get 17)" = "$gpio17_before"
echo "PI_BOARD_FAN_CONTROL_OK mode=auto driver=$effective_driver gpio=26 gpio17_unchanged=yes gimbal_api_pid_unchanged=yes rebooted=no"
sudo -n journalctl -u pan-tilt-gimbal-fan-api.service -n 8 --no-pager
deployment_started=no
REMOTE

expected_driver=linux_pwm_sysfs
[ "$fan_output_mode" = gpio_on_off ] && expected_driver=gpio_on_off
if ! launchctl kickstart -k "$panel_label"; then
  echo "PARTIAL_DEPLOYMENT Pi fan API is deployed; local panel restart failed" >&2
  exit 2
fi
for attempt in {1..10}; do
  if curl -fsS --max-time 3 http://127.0.0.1:8787/ | grep -F 'Pi 主機板散熱' >/dev/null \
    && curl -fsS --max-time 3 http://127.0.0.1:8787/api/fan/status | grep -F "$expected_driver" >/dev/null; then
    echo "LOCAL_PANEL_BOARD_COOLING_OK url=http://127.0.0.1:8787"
    exit 0
  fi
  sleep 1
done
echo "PARTIAL_DEPLOYMENT Pi fan API is deployed; local panel verification failed" >&2
exit 2
