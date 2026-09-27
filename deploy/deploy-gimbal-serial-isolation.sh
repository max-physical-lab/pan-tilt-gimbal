#!/usr/bin/env bash
set -euo pipefail

# Deploy the complete Lyra transport ownership boundary:
#   - Pan-Tilt Gimbal API owns the identified CANable2 device.
#   - Stewart's ESP32 service is stopped/disabled on this Pi.
#   - Stewart source rejects CANable even if someone starts that service later.
#
# This is intentionally explicit and Pi-specific. It does not touch GPIO17 or
# send a motor command; the API startup guard only keeps/relaxes CAN state.

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
stewart_root="${STEWART_ROOT:-$repo_root/../stewart-platform}"
target="${1:-chenliangyu@100.99.30.38}"
remote_stewart="/home/chenliangyu/project/stewart-platform"

test -s "$stewart_root/server.js"
test -s "$stewart_root/src/serial_transport_policy.js"

remote_server_tmp="/tmp/stewart-server.js.deploy.$$"
remote_policy_tmp="/tmp/serial_transport_policy.js.deploy.$$"

ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" sh -s <<'REMOTE'
set -eu
if sudo -n systemctl cat stewart-platform.service >/dev/null 2>&1; then
  sudo -n systemctl disable --now stewart-platform.service
fi
REMOTE

scp -q "$stewart_root/server.js" "$target:$remote_server_tmp"
scp -q "$stewart_root/src/serial_transport_policy.js" "$target:$remote_policy_tmp"
ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" sh -s -- \
  "$remote_server_tmp" "$remote_policy_tmp" "$remote_stewart" <<'REMOTE'
set -eu
server_tmp=$1
policy_tmp=$2
remote_stewart=$3
install -o chenliangyu -g chenliangyu -m 0644 "$server_tmp" "$remote_stewart/.server.js.new"
install -o chenliangyu -g chenliangyu -m 0644 "$policy_tmp" "$remote_stewart/src/.serial_transport_policy.js.new"
mv -f "$remote_stewart/.server.js.new" "$remote_stewart/server.js"
mv -f "$remote_stewart/src/.serial_transport_policy.js.new" "$remote_stewart/src/serial_transport_policy.js"
rm -f "$server_tmp" "$policy_tmp"
REMOTE

"$repo_root/deploy/deploy-api-atomic.sh" "$target"

ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" sh -s <<'REMOTE'
set -eu
test "$(systemctl is-active pan-tilt-gimbal-api.service)" = active
test "$(systemctl is-enabled pan-tilt-gimbal-api.service)" = enabled
stewart_enabled="$(systemctl is-enabled stewart-platform.service 2>/dev/null || true)"
test "$stewart_enabled" = disabled || test "$stewart_enabled" = not-found
test "$(systemctl is-active stewart-platform.service 2>/dev/null || true)" != active
fuser -s /dev/ttyACM0
status="$(curl -fsS --max-time 3 http://100.99.30.38:8765/api/status)"
printf '%s' "$status" | grep -q '"exclusive_claimed": true'
printf '%s' "$status" | grep -q '"online": true'
echo "PI_SERIAL_ISOLATION_OK"
REMOTE
