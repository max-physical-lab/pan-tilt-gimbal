#!/usr/bin/env python3
"""Leave the Pi cooling fan at full output if its API service stops."""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.fan import default_fan_output  # noqa: E402
from gimbalctl.gpio import GpioError  # noqa: E402


def main() -> int:
    try:
        output = default_fan_output()
        duty = output.set_duty(255)
    except GpioError as exc:
        sys.stderr.write(f"[gimbal-fan-failsafe] cannot turn cooling on: {exc}\n")
        return 1
    print(
        f"[gimbal-fan-failsafe] {getattr(output, 'driver', 'unknown')} cooling output={duty}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
