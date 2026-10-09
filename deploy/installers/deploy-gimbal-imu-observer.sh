#!/usr/bin/env bash
set -euo pipefail

printf '%s\n' \
  'Refusing legacy observer deployment: it delegates to the retired monolithic API deployer.' \
  'Use deploy/release-gimbal.sh; no API, CAN, IMU, GPIO, or experiment service was changed.' >&2
exit 64
