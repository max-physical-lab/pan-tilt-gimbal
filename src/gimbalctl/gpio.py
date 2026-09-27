"""Static Raspberry Pi GPIO output control through the ``pinctrl`` utility.

This helper serves GPIO17's motor-power switch. GPIO26 is separately owned by
the kernel PWM fan controller and must not be read or written here while PWM is
active. A control-signal readback is not a measurement of motor voltage, fan
RPM, or airflow.
"""

from __future__ import annotations

import re
import shutil
import subprocess
from dataclasses import dataclass


class GpioError(RuntimeError):
    """A GPIO tool or GPIO operation failed."""


@dataclass(frozen=True)
class GpioState:
    pin: int
    physical_level: int
    logical_on: bool
    raw: str


class PinctrlLine:
    def __init__(self, pin: int, *, active_high: bool = True, executable: str | None = None) -> None:
        if pin < 0:
            raise ValueError("GPIO pin must be non-negative")
        self.pin = pin
        self.active_high = active_high
        self.executable = executable or shutil.which("pinctrl") or "/usr/bin/pinctrl"

    def read(self) -> GpioState:
        result = self._run("get", str(self.pin))
        output = result.stdout.strip()
        match = re.search(r"=\s*([01])\s*$", output, re.MULTILINE)
        if match is None:
            match = re.search(r"\b(hi|lo)\b", output, re.IGNORECASE)
            if match is None:
                raise GpioError(f"cannot parse pinctrl output for GPIO{self.pin}: {output!r}")
            physical_level = 1 if match.group(1).casefold() == "hi" else 0
        else:
            physical_level = int(match.group(1))
        logical_on = bool(physical_level) if self.active_high else not bool(physical_level)
        return GpioState(
            pin=self.pin,
            physical_level=physical_level,
            logical_on=logical_on,
            raw=output,
        )

    def set(self, logical_on: bool) -> GpioState:
        physical_high = logical_on if self.active_high else not logical_on
        self._run("set", str(self.pin), "op", "dh" if physical_high else "dl")
        return self.read()

    def _run(self, *args: str) -> subprocess.CompletedProcess[str]:
        try:
            result = subprocess.run(
                [self.executable, *args],
                capture_output=True,
                text=True,
                timeout=2,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise GpioError(f"GPIO{self.pin} pinctrl failed: {exc}") from exc
        if result.returncode != 0:
            detail = (result.stderr or result.stdout).strip()
            raise GpioError(f"GPIO{self.pin} pinctrl exited {result.returncode}: {detail}")
        return result
