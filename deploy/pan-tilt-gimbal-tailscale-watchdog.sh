#!/bin/sh
set -eu

# A normal `tailscale status` succeeds whenever the local backend is running.
# If it fails, restart only the existing daemon.  We deliberately do not call
# `tailscale up`: that could require a fresh login or alter node settings.
if /usr/bin/tailscale status >/dev/null 2>&1; then
  exit 0
fi

/usr/bin/systemctl restart tailscaled.service
/usr/bin/sleep 2
if ! /usr/bin/tailscale status >/dev/null 2>&1; then
  /usr/bin/logger -t pan-tilt-gimbal-tailscale-watchdog "tailscale is still unavailable after daemon restart"
  exit 1
fi
