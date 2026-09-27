#!/bin/sh
set -eu

# NetworkManager already owns the saved Wi-Fi profile.  This watchdog only
# nudges that existing profile when wlan0 is no longer connected; it never
# changes credentials or creates a new connection.
device_state="$(/usr/bin/nmcli -t -f GENERAL.STATE device show wlan0 2>/dev/null || true)"
case "$device_state" in
  *"100 (connected)"*) exit 0 ;;
esac

/usr/bin/nmcli radio wifi on >/dev/null 2>&1 || true
/usr/bin/nmcli device connect wlan0 >/dev/null 2>&1 || true
