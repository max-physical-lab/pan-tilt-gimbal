#!/usr/bin/env python3
"""Leave the Pi cooling fan at full output if its API service stops."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from gimbalctl.hardware.fan_outputs import NidecFanOutput, default_fan_output  # noqa: E402
from gimbalctl.hardware.gpio import GpioError  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--all",
        action="store_true",
        help="apply full output to both the Pi board fan and the Nidec pair",
    )
    parser.add_argument("--nidec", action="store_true", help="apply full output to the Nidec fan pair")
    args = parser.parse_args([] if argv is None else argv)
    outputs = []
    if args.all or not args.nidec:
        outputs.append(("Pi board", default_fan_output))
    if args.all or args.nidec:
        # Plain Q3 on/off through pinctrl: a failsafe must not depend on the
        # gate-PWM thread or hold a libgpiod line after it exits.
        outputs.append(("Nidec pair", lambda: NidecFanOutput(speed_control="on_off")))

    failed = False
    for label, factory in outputs:
        try:
            output = factory()
            duty = output.set_duty(255)
        except GpioError as exc:
            sys.stderr.write(f"[gimbal-fan-failsafe] cannot set {label} to full output: {exc}\n")
            failed = True
            continue
        print(
            f"[gimbal-fan-failsafe] {label}: {getattr(output, 'driver', 'unknown')} output={duty}",
            flush=True,
        )
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
