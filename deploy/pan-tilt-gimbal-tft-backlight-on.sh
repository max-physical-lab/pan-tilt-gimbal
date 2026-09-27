#!/bin/sh
set -eu

# GPIO9 is wired to the TFT BL input. The display only uses SPI MOSI/SCLK;
# it does not read MISO, so GPIO9 is intentionally repurposed as backlight.
PINCTRL=/usr/bin/pinctrl
GREP=/usr/bin/grep

if [ ! -x "$PINCTRL" ]; then
  echo "pinctrl is not installed at $PINCTRL" >&2
  exit 1
fi

"$PINCTRL" set 9 op dh
state="$("$PINCTRL" get 9)"
printf '%s\n' "$state"

printf '%s\n' "$state" | "$GREP" -Fq '| hi'
printf '%s\n' "$state" | "$GREP" -Fq 'GPIO9 = output'
