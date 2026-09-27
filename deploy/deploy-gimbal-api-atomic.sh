#!/usr/bin/env bash
set -euo pipefail

# Deploy the Pi API and its CAN transport with verified replacements.
# This prevents a power loss during deployment from leaving a zero-byte live
# Python file. The caller must already have passwordless SSH and sudo -n.

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
target="${1:-chenliangyu@100.99.30.38}"
source_file="$repo_root/tools/gimbal_control_api.py"
can_source="$repo_root/src/gimbalctl/gimbal_can.py"
service_file="$repo_root/deploy/pan-tilt-gimbal-api.service"
local_api_hash="$(shasum -a 256 "$source_file" | awk '{print $1}')"
local_can_hash="$(shasum -a 256 "$can_source" | awk '{print $1}')"
local_service_hash="$(shasum -a 256 "$service_file" | awk '{print $1}')"
remote_api_tmp="/tmp/gimbal_control_api.py.deploy.$$"
remote_can_tmp="/tmp/gimbal_can.py.deploy.$$"
remote_service_tmp="/tmp/pan-tilt-gimbal-api.service.deploy.$$"

scp -q "$source_file" "$target:$remote_api_tmp"
scp -q "$can_source" "$target:$remote_can_tmp"
scp -q "$service_file" "$target:$remote_service_tmp"
ssh -o BatchMode=yes -o ConnectTimeout=8 "$target" sh -s -- \
  "$remote_api_tmp" "$remote_can_tmp" "$remote_service_tmp" \
  "$local_api_hash" "$local_can_hash" "$local_service_hash" <<'REMOTE'
set -eu
remote_api_tmp=$1
remote_can_tmp=$2
remote_service_tmp=$3
expected_api_hash=$4
expected_can_hash=$5
expected_service_hash=$6
live_api='/home/chenliangyu/pan-tilt-gimbal/tools/gimbal_control_api.py'
live_can='/home/chenliangyu/pan-tilt-gimbal/src/gimbalctl/gimbal_can.py'
live_service='/etc/systemd/system/pan-tilt-gimbal-api.service'
staged_api='/home/chenliangyu/pan-tilt-gimbal/tools/.gimbal_control_api.py.new'
staged_can='/home/chenliangyu/pan-tilt-gimbal/src/gimbalctl/.gimbal_can.py.new'
staged_service="/tmp/pan-tilt-gimbal-api.service.new.$$"

test -s "$remote_api_tmp"
test -s "$remote_can_tmp"
test -s "$remote_service_tmp"
test "$(sha256sum "$remote_api_tmp" | awk '{print $1}')" = "$expected_api_hash"
test "$(sha256sum "$remote_can_tmp" | awk '{print $1}')" = "$expected_can_hash"
test "$(sha256sum "$remote_service_tmp" | awk '{print $1}')" = "$expected_service_hash"
sudo -n install -o chenliangyu -g chenliangyu -m 0755 "$remote_api_tmp" "$staged_api"
sudo -n install -o chenliangyu -g chenliangyu -m 0644 "$remote_can_tmp" "$staged_can"
sudo -n install -o root -g root -m 0644 "$remote_service_tmp" "$staged_service"
sudo -n mv -f "$staged_api" "$live_api"
sudo -n mv -f "$staged_can" "$live_can"
sudo -n mv -f "$staged_service" "$live_service"
test "$(sha256sum "$live_api" | awk '{print $1}')" = "$expected_api_hash"
test "$(sha256sum "$live_can" | awk '{print $1}')" = "$expected_can_hash"
test "$(sha256sum "$live_service" | awk '{print $1}')" = "$expected_service_hash"
sudo -n systemctl daemon-reload
sudo -n systemctl enable pan-tilt-gimbal-api.service
sudo -n systemctl restart pan-tilt-gimbal-api.service
sleep 3
test "$(systemctl is-active pan-tilt-gimbal-api.service)" = active
test "$(sha256sum "$live_api" | awk '{print $1}')" = "$expected_api_hash"
test "$(sha256sum "$live_can" | awk '{print $1}')" = "$expected_can_hash"
sudo -n pinctrl get 17 >/dev/null
rm -f "$remote_api_tmp" "$remote_can_tmp" "$remote_service_tmp"
echo "API_DEPLOY_OK api_hash=$expected_api_hash can_hash=$expected_can_hash service_hash=$expected_service_hash"
REMOTE
