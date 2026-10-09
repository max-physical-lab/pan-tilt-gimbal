#!/usr/bin/env bash
set -euo pipefail

# Persist the verified TFT backlight signal on Lyra without changing any
# motor-control GPIOs or the existing API service.
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
target="${1:-chenliangyu@100.99.30.38}"
helper="$repo_root/deploy/host-scripts/pan-tilt-gimbal-tft-backlight-on.sh"
unit="$repo_root/deploy/units/pan-tilt-gimbal-tft-backlight.service"
helper_hash="$(shasum -a 256 "$helper" | awk '{print $1}')"
unit_hash="$(shasum -a 256 "$unit" | awk '{print $1}')"
remote_helper="/tmp/pan-tilt-gimbal-tft-backlight-on.deploy.$$"
remote_unit="/tmp/pan-tilt-gimbal-tft-backlight.service.deploy.$$"

scp -q "$helper" "$target:$remote_helper"
scp -q "$unit" "$target:$remote_unit"

ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" sh -s -- \
  "$remote_helper" "$remote_unit" "$helper_hash" "$unit_hash" <<'REMOTE'
set -eu
remote_helper=$1
remote_unit=$2
expected_helper_hash=$3
expected_unit_hash=$4
live_helper=/usr/local/sbin/pan-tilt-gimbal-tft-backlight-on
live_unit=/etc/systemd/system/pan-tilt-gimbal-tft-backlight.service
staged_helper="/usr/local/sbin/.pan-tilt-gimbal-tft-backlight-on.new.$$"
staged_unit="/etc/systemd/system/.pan-tilt-gimbal-tft-backlight.service.new.$$"
verify_dir="$(mktemp -d /tmp/pan-tilt-gimbal-tft-backlight-verify.XXXXXX)"
cleanup() {
  rm -f "$remote_helper" "$remote_unit" "$staged_helper" "$staged_unit"
  if [ ! -e "$live_unit" ]; then
    sudo -n rm -f "$live_helper" || true
  fi
  rmdir "$verify_dir" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

test -s "$remote_helper"
test -s "$remote_unit"
test "$(sha256sum "$remote_helper" | awk '{print $1}')" = "$expected_helper_hash"
test "$(sha256sum "$remote_unit" | awk '{print $1}')" = "$expected_unit_hash"
if [ -e "$live_helper" ] || [ -e "$live_unit" ]; then
  echo "Refusing to replace existing backlight files" >&2
  exit 1
fi

sudo -n install -o root -g root -m 0755 "$remote_helper" "$staged_helper"
sudo -n mv "$staged_helper" "$live_helper"
sudo -n install -o root -g root -m 0644 "$remote_unit" "$verify_dir/pan-tilt-gimbal-tft-backlight.service"
sudo -n systemd-analyze verify "$verify_dir/pan-tilt-gimbal-tft-backlight.service"
sudo -n install -o root -g root -m 0644 "$remote_unit" "$staged_unit"
sudo -n mv "$staged_unit" "$live_unit"
test "$(sha256sum "$live_helper" | awk '{print $1}')" = "$expected_helper_hash"
test "$(sha256sum "$live_unit" | awk '{print $1}')" = "$expected_unit_hash"

sudo -n systemctl daemon-reload
sudo -n systemctl enable --now pan-tilt-gimbal-tft-backlight.service
test "$(systemctl is-enabled pan-tilt-gimbal-tft-backlight.service)" = enabled
test "$(systemctl is-active pan-tilt-gimbal-tft-backlight.service)" = active
state="$(sudo -n pinctrl get 9)"
printf '%s\n' "$state"
printf '%s\n' "$state" | grep -Fq '| hi'
printf '%s\n' "$state" | grep -Fq 'GPIO9 = output'
echo "PI_TFT_BACKLIGHT_DEPLOY_OK helper_hash=$expected_helper_hash unit_hash=$expected_unit_hash"
REMOTE
