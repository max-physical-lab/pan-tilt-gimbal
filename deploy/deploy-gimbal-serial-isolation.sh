#!/usr/bin/env bash
set -euo pipefail

printf '%s\n' \
  'Refusing legacy serial-isolation deployment: it used to stop/disable the Stewart service and replace files without a verified ownership handoff.' \
  'No service, source file, GPIO, CAN device, or motor state was changed.' \
  'Use a reviewed release manifest; the initial CAN-owner cutover is not yet enabled.' >&2
exit 64
