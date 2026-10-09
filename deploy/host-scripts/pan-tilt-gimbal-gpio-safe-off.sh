#!/bin/sh
set -eu

# Fail-safe boot state: do not energise the motor supply merely because the Pi
# rebooted. GPIO17 is the active-high LR7843 gate. GPIO26 is an independent
# fan control and is intentionally not changed by this motor-only safeguard.
PINCTRL="$(command -v pinctrl || true)"
if [ -z "$PINCTRL" ]; then
  echo "pinctrl is not installed" >&2
  exit 1
fi

"$PINCTRL" set 17 op dl
