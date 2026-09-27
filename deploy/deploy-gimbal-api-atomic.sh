#!/usr/bin/env bash
set -euo pipefail

printf '%s\n' \
  'Refusing legacy API deployment: the split control runtime requires an approved maintenance-window release adapter.' \
  'Use deploy/release-gimbal.sh plan/verify; API and CAN-core apply are intentionally not enabled by this wrapper.' >&2
exit 64
