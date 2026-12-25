#!/usr/bin/env python3
"""Leave the Pi cooling fan at full output if its API service stops (but not on a reboot or power-off)."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.hardware.fan_outputs import default_fan_output, nidec_full_output  # noqa: E402
from gimbalctl.hardware.gpio import GpioError  # noqa: E402


def system_is_shutting_down() -> bool:
    """True while systemd is halting, powering off or rebooting.

    The service stopping for a shutdown is not a fault: the pins reset on reboot, and forcing 100 %
    for the last seconds is an audible burst that protects nothing. Any doubt means a normal stop.
    """

    try:
        state = subprocess.run(
            ["systemctl", "is-system-running"], capture_output=True, text=True, timeout=3, check=False
        ).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return False
    return state == "stopping"


def main() -> int:
    if system_is_shutting_down():
        print("[gimbal-fan-failsafe] system is shutting down; leaving the fans as they are", flush=True)
        return 0
    failed = False
    for label, full_output in (("Pi board", lambda: default_fan_output().set_duty(255)), ("Nidec pair", nidec_full_output)):
        try:
            duty = full_output()
        except GpioError as exc:
            sys.stderr.write(f"[gimbal-fan-failsafe] cannot set {label} to full output: {exc}\n")
            failed = True
            continue
        print(f"[gimbal-fan-failsafe] {label}: output={duty}", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
