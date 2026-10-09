#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$repo_root"
target="${1:-chenliangyu@100.99.30.38}"
stage="$(mktemp -d "${TMPDIR:-/tmp}/gimbal-tft-deploy.XXXXXX")"
trap 'rm -rf "$stage"' EXIT

uv run python "$repo_root/tools/gimbal_tft_display.py" build-init "$stage/gimbal-st7789.bin"
display_hash="$(shasum -a 256 "$repo_root/tools/gimbal_tft_display.py" | awk '{print $1}')"
unit_hash="$(shasum -a 256 "$repo_root/deploy/units/pan-tilt-gimbal-tft-display.service" | awk '{print $1}')"
config_hash="$(shasum -a 256 "$repo_root/deploy/config/pan-tilt-gimbal-st7789-config.txt" | awk '{print $1}')"
firmware_hash="$(shasum -a 256 "$stage/gimbal-st7789.bin" | awk '{print $1}')"
remote_display="/tmp/pan-tilt-gimbal-tft-display.deploy.$$"
remote_unit="/tmp/pan-tilt-gimbal-tft-display-deploy-$$.service"
remote_config="/tmp/pan-tilt-gimbal-st7789-config.txt.deploy.$$"
remote_firmware="/tmp/gimbal-st7789.bin.deploy.$$"

scp -q "$repo_root/tools/gimbal_tft_display.py" "$target:$remote_display"
scp -q "$repo_root/deploy/units/pan-tilt-gimbal-tft-display.service" "$target:$remote_unit"
scp -q "$repo_root/deploy/config/pan-tilt-gimbal-st7789-config.txt" "$target:$remote_config"
scp -q "$stage/gimbal-st7789.bin" "$target:$remote_firmware"

ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" bash -s -- "$remote_display" "$remote_unit" "$remote_config" "$remote_firmware" "$display_hash" "$unit_hash" "$config_hash" "$firmware_hash" <<'REMOTE'
set -euo pipefail
display=$1
unit=$2
config_fragment=$3
firmware=$4
display_hash=$5
unit_hash=$6
config_hash=$7
firmware_hash=$8
verify_dir="$(mktemp -d /tmp/gimbal-tft-verify.XXXXXX)"
cleanup() {
  rm -f "$display" "$unit" "$config_fragment" "$firmware"
  rm -rf "$verify_dir"
}
trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM
sudo -n true
grep -aFq 'Raspberry Pi 4 Model B' /proc/device-tree/model || { echo 'Unexpected target model' >&2; exit 1; }
for item in "$display:$display_hash" "$unit:$unit_hash" "$config_fragment:$config_hash" "$firmware:$firmware_hash"; do
  file=${item%%:*}
  expected=${item#*:}
  test -s "$file"
  test "$(sha256sum "$file" | awk '{print $1}')" = "$expected"
done
test -f /boot/firmware/config.txt
grep -Fqx 'dtparam=spi=on' /boot/firmware/config.txt

# Dry-run the live overlay parameters before installing or binding anything.
mkdir "$verify_dir/miso" "$verify_dir/panel"
(cd "$verify_dir/miso" && sudo -n dtoverlay -D spi0-2cs no_miso)
(cd "$verify_dir/panel" && sudo -n dtoverlay -D mipi-dbi-spi spi0-0 write-only speed=24000000 'compatible=gimbal-st7789\0panel-mipi-dbi-spi' width=240 height=320 reset-gpio=25 dc-gpio=24)
test -s "$verify_dir/miso/dry_run.dtbo"
test -s "$verify_dir/panel/dry_run.dtbo"
sudo -n dtc -I dtb -O dts "$verify_dir/panel/dry_run.dtbo" 2>/dev/null | grep -Fq 'gimbal-st7789'

install_owned() {
  source=$1
  destination=$2
  expected=$3
  mode=$4
  previous_expected=${5:-}
  if sudo -n test -e "$destination"; then
    current="$(sudo -n sha256sum "$destination" | awk '{print $1}')"
    if [ "$current" = "$expected" ]; then return; fi
    if [ -z "$previous_expected" ] || [ "$current" != "$previous_expected" ]; then
      echo "Refusing to replace unrecognized file: $destination" >&2
      exit 1
    fi
    temporary="${destination}.gimbal-update.$$"
    sudo -n install -o root -g root -m "$mode" "$source" "$temporary"
    sudo -n mv "$temporary" "$destination"
    test "$(sudo -n sha256sum "$destination" | awk '{print $1}')" = "$expected"
    return
  fi
  temporary="${destination}.gimbal-new.$$"
  sudo -n install -o root -g root -m "$mode" "$source" "$temporary"
  sudo -n mv "$temporary" "$destination"
  test "$(sudo -n sha256sum "$destination" | awk '{print $1}')" = "$expected"
}

install_owned "$display" /usr/local/sbin/pan-tilt-gimbal-tft-display "$display_hash" 0755
install_owned "$firmware" /lib/firmware/gimbal-st7789.bin "$firmware_hash" 0644
install_owned "$config_fragment" /boot/firmware/gimbal-st7789.txt "$config_hash" 0644 15960f971fb799870b7e7728743052861539ccd72d8caa3d7b1804c279ed15d9

# Release MISO and bind the kernel DRM panel driver live; the existing unit owns BL.
gpio17_before="$(sudo -n pinctrl get 17)"
if ! sudo -n dtoverlay -l | grep -Fq 'spi0-2cs'; then sudo -n dtoverlay spi0-2cs no_miso; fi
if sudo -n dtoverlay -l | grep -Fq 'backlight-gpio=9'; then sudo -n dtoverlay -r mipi-dbi-spi; fi
if ! sudo -n dtoverlay -l | grep -Fq 'mipi-dbi-spi'; then
  sudo -n dtoverlay mipi-dbi-spi spi0-0 write-only speed=24000000 'compatible=gimbal-st7789\0panel-mipi-dbi-spi' width=240 height=320 reset-gpio=25 dc-gpio=24
fi
driver_path=''
for attempt in $(seq 1 30); do
  if [ -L /sys/bus/spi/devices/spi0.0/driver ]; then driver_path="$(readlink -f /sys/bus/spi/devices/spi0.0/driver)"; fi
  if [ "$(basename "$driver_path")" = panel-mipi-dbi-spi ]; then break; fi
  sleep 1
done
if [ "$(basename "$driver_path")" != panel-mipi-dbi-spi ]; then dmesg | tail -80 >&2; exit 1; fi

sudo -n systemd-analyze verify "$unit"
install_owned "$unit" /etc/systemd/system/pan-tilt-gimbal-tft-display.service "$unit_hash" 0644
sudo -n systemctl daemon-reload
sudo -n systemctl enable --now pan-tilt-gimbal-tft-display.service
test "$(systemctl is-enabled pan-tilt-gimbal-tft-display.service)" = enabled
test "$(systemctl is-active pan-tilt-gimbal-tft-display.service)" = active

# Back up boot config once, then add the include atomically; never reboot here.
boot_config=/boot/firmware/config.txt
include_line='include gimbal-st7789.txt'
if ! grep -Fqx "$include_line" "$boot_config"; then
  if grep -Eq '^[[:space:]]*include[[:space:]].*gimbal-st7789' "$boot_config"; then echo 'Found an unowned TFT include in config.txt' >&2; exit 1; fi
  backup=/boot/firmware/config.txt.gimbal-st7789.bak
  if ! sudo -n test -e "$backup"; then sudo -n cp -a "$boot_config" "$backup"; fi
  temporary="$(sudo -n mktemp /boot/firmware/.config.txt.gimbal.XXXXXX)"
  sudo -n sh -c 'cat "$1" > "$2"' sh "$boot_config" "$temporary"
  sudo -n sh -c 'printf "\n%s\n" "$2" >> "$1"' sh "$temporary" "$include_line"
  sudo -n chown --reference="$boot_config" "$temporary"
  sudo -n chmod --reference="$boot_config" "$temporary"
  sudo -n mv "$temporary" "$boot_config"
fi
[ "$(grep -Fc "$include_line" "$boot_config")" -eq 1 ]

# fbcon can draw its blinking VT cursor over the rendered status image. Hide it
# for future boots; use the same atomic, backup-first update as config.txt.
cmdline=/boot/firmware/cmdline.txt
cursor_arg='vt.global_cursor_default=0'
cmdline_backup=/boot/firmware/cmdline.txt.gimbal-st7789.bak
save_cmdline() {
  content=$1
  if ! sudo -n test -e "$cmdline_backup"; then sudo -n cp -a "$cmdline" "$cmdline_backup"; fi
  temporary="$(sudo -n mktemp /boot/firmware/.cmdline.txt.gimbal.XXXXXX)"
  sudo -n sh -c 'printf "%s" "$1" > "$2"' sh "$content" "$temporary"
  sudo -n chown --reference="$cmdline" "$temporary"
  sudo -n chmod --reference="$cmdline" "$temporary"
  sudo -n mv "$temporary" "$cmdline"
}

cmdline_line_count="$(sudo -n awk 'END { print NR }' "$cmdline")"
if [ "$cmdline_line_count" -eq 2 ]; then
  first_line="$(sudo -n awk 'NR == 1 { print; exit }' "$cmdline")"
  second_line="$(sudo -n awk 'NR == 2 { print; exit }' "$cmdline" | awk '{$1=$1; print}')"
  if [ -z "$first_line" ] || [ "$second_line" != "$cursor_arg" ]; then
    echo 'Refusing to rewrite a multi-line cmdline.txt with unrecognized content' >&2
    exit 1
  fi
  first_cursor_args="$(printf '%s' "$first_line" | grep -Eo 'vt[.]global_cursor_default=[^[:space:]]+' || true)"
  first_cursor_count="$(printf '%s' "$first_cursor_args" | awk 'NF { count++ } END { print count + 0 }')"
  first_cursor_arg="$(printf '%s' "$first_cursor_args" | awk 'NF { print; exit }')"
  if [ "$first_cursor_count" -gt 1 ] || { [ -n "$first_cursor_arg" ] && [ "$first_cursor_arg" != "$cursor_arg" ]; }; then
    echo 'Refusing to rewrite conflicting virtual-terminal cursor settings' >&2
    exit 1
  fi
  if [ -z "$first_cursor_arg" ]; then first_line="$first_line $cursor_arg"; fi
  save_cmdline "$first_line"
elif [ "$cmdline_line_count" -ne 1 ]; then
  echo 'Expected cmdline.txt to contain exactly one non-empty line' >&2
  exit 1
fi

if ! sudo -n grep -Fqw "$cursor_arg" "$cmdline"; then
  if sudo -n grep -Eq '(^|[[:space:]])vt[.]global_cursor_default=' "$cmdline"; then
    echo 'Found a conflicting virtual-terminal cursor setting in cmdline.txt' >&2
    exit 1
  fi
  cmdline_content="$(sudo -n cat "$cmdline")"
  if [ -z "$cmdline_content" ]; then
    echo 'Refusing to append to an empty cmdline.txt' >&2
    exit 1
  fi
  save_cmdline "$cmdline_content $cursor_arg"
fi
[ "$(sudo -n awk 'END { print NR }' "$cmdline")" -eq 1 ]
[ "$(sudo -n grep -Eo 'vt[.]global_cursor_default=[^[:space:]]+' "$cmdline" | wc -l | tr -d ' ')" -eq 1 ]
[ "$(sudo -n grep -ow "$cursor_arg" "$cmdline" | wc -l | tr -d ' ')" -eq 1 ]

gpio17_after="$(sudo -n pinctrl get 17)"
printf '%s\n' "$gpio17_after"
test "$gpio17_before" = "$gpio17_after"
printf '%s\n' "$gpio17_after" | grep -Fq 'GPIO17 = output'
echo "PI_TFT_RUNTIME_OK driver=$driver_path service=active GPIO17_unchanged=yes"
echo "PI_TFT_BOOT_CONFIG_OK backups=/boot/firmware/config.txt.gimbal-st7789.bak,/boot/firmware/cmdline.txt.gimbal-st7789.bak reboot_required=yes reboot_performed=no"
REMOTE
