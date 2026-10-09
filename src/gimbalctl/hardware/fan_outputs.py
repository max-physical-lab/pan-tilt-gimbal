"""Fan output drivers: sysfs PWM, GPIO on/off, hardware PWM and the Nidec gate output."""

from __future__ import annotations

import os
import struct
import threading
import time
from pathlib import Path
from typing import Callable, Protocol

from gimbalctl.hardware.fan_constants import (
    DEFAULT_OUTPUT_MODE,
    FAN_GPIO,
    GPIO_OPEN_DRAIN_FLAGS,
    HARDWARE_PWM_DRIVER,
    NIDEC_GATE_PWM_HZ,
    NIDEC_GATE_PWM_HZ_CHOICES,
    NIDEC_POWER_GPIO,
    NIDEC_PWM_GPIO,
    NIDEC_SPEED_CONTROL_MODES,
    PWM_PERIOD_NS,
    PWM_ROOT,
    _HARDWARE_PWM_LOCK,
)
from gimbalctl.hardware.fan_pins import NIDEC_SPEED_CONTROL, hardware_pwm_pin
from gimbalctl.hardware.gpio import GpioError, PinctrlLine


class FanOutput(Protocol):
    def set_duty(self, duty: int) -> int: ...

    def read_duty(self) -> int: ...


class PwmSysfsOutput:
    """Drive the GPIO PWM through the kernel PWM sysfs interface."""

    driver = "linux_pwm_sysfs"
    variable_speed = True

    def __init__(
        self,
        pwm_root: Path = PWM_ROOT,
        period_ns: int = PWM_PERIOD_NS,
        *,
        gpio: int = FAN_GPIO,
        initial_duty: int = 255,
        require_open_drain: bool = False,
    ) -> None:
        if isinstance(period_ns, bool) or not isinstance(period_ns, int) or period_ns <= 0:
            raise ValueError("PWM period must be a positive integer")
        if isinstance(gpio, bool) or not isinstance(gpio, int) or gpio < 0:
            raise ValueError("PWM GPIO must be a non-negative integer")
        if isinstance(initial_duty, bool) or not isinstance(initial_duty, int) or not 0 <= initial_duty <= 255:
            raise ValueError("initial PWM duty must be an integer from 0 to 255")
        self._gpio = gpio
        self._period_ns = period_ns
        self._initial_duty = initial_duty
        self._chip = self._find_chip(
            pwm_root, gpio=gpio, require_open_drain=require_open_drain
        )
        self._pwm_dir = self._chip / "pwm0"
        self._export_if_needed()
        self._duty_path = self._pwm_dir / "duty_cycle"
        self._period_path = self._pwm_dir / "period"
        self._polarity_path = self._pwm_dir / "polarity"
        self._enable_path = self._pwm_dir / "enable"
        self._lock = threading.RLock()
        self._configure_initial()

    @staticmethod
    def _find_chip(
        root: Path, *, gpio: int = FAN_GPIO, require_open_drain: bool = False
    ) -> Path:
        matches = []
        for chip in sorted(root.glob("pwmchip*")):
            try:
                driver = (chip / "device" / "driver").resolve().name
                channels = int((chip / "npwm").read_text(encoding="ascii").strip())
            except OSError:
                continue
            except ValueError:
                continue
            if driver != "pwm-gpio" or channels < 1:
                continue
            try:
                gpio_specifier = (chip / "device" / "of_node" / "gpios").read_bytes()
            except OSError as exc:
                raise GpioError(
                    f"cannot verify the GPIO assigned to {chip.name}: {exc}"
                ) from exc
            # Raspberry Pi's bcm2835 GPIO provider uses two argument cells:
            # BCM line offset and flags, preceded by the provider phandle.
            if len(gpio_specifier) != 12:
                raise GpioError(
                    f"cannot verify the GPIO assigned to {chip.name}: "
                    f"unexpected gpios property size {len(gpio_specifier)}"
                )
            _, gpio_offset, gpio_flags = struct.unpack(">III", gpio_specifier)
            if gpio_offset == gpio:
                if require_open_drain and gpio_flags != GPIO_OPEN_DRAIN_FLAGS:
                    raise GpioError(
                        f"GPIO{gpio} PWM is not configured as open drain; "
                        "install the dedicated Nidec PWM overlay"
                    )
                matches.append(chip)
        if len(matches) != 1:
            detail = "missing" if not matches else "ambiguous"
            raise GpioError(
                f"GPIO{gpio} software PWM driver is {detail}; "
                "verify the dedicated pwm-gpio overlay and device-tree pin mapping"
            )
        return matches[0]

    def _export_if_needed(self) -> None:
        if self._pwm_dir.exists():
            return
        try:
            (self._chip / "export").write_text("0", encoding="ascii")
        except OSError as exc:
            if not self._pwm_dir.exists():
                raise GpioError(f"cannot export GPIO{self._gpio} PWM channel: {exc}") from exc
        deadline = time.monotonic() + 1.0
        while not self._pwm_dir.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not self._pwm_dir.exists():
            raise GpioError(f"GPIO{self._gpio} PWM channel did not appear after export")

    def _configure_initial(self) -> None:
        try:
            with self._lock:
                self._configure_duty_locked(self._initial_duty)
            actual = self.read_duty()
        except (OSError, ValueError) as exc:
            raise GpioError(f"cannot configure GPIO{self._gpio} PWM output: {exc}") from exc
        if actual != self._initial_duty:
            raise GpioError(
                f"GPIO{self._gpio} PWM initial read-back was {actual}/255; "
                f"requested {self._initial_duty}/255"
            )

    def _configure_full_locked(self) -> None:
        self._configure_duty_locked(255)

    def _configure_duty_locked(self, duty: int) -> None:
        raw_duty = round(self._period_ns * duty / 255)
        self._configure_duty_ns_locked(raw_duty)

    def _configure_duty_ns_locked(self, duty_ns: int) -> None:
        if int(self._enable_path.read_text(encoding="ascii").strip()) != 0:
            self._enable_path.write_text("0", encoding="ascii")
        self._polarity_path.write_text("normal", encoding="ascii")
        self._period_path.write_text(str(self._period_ns), encoding="ascii")
        self._duty_path.write_text(str(duty_ns), encoding="ascii")
        self._enable_path.write_text("1", encoding="ascii")

    def set_duty(self, duty: int) -> int:
        if isinstance(duty, bool) or not isinstance(duty, int) or not 0 <= duty <= 255:
            raise ValueError("PWM duty must be an integer from 0 to 255")
        duty_ns = round(self._period_ns * duty / 255)
        self.set_duty_ns(duty_ns)
        return round(duty_ns * 255 / self._period_ns)

    def set_duty_ns(self, duty_ns: int) -> int:
        """Set the kernel PWM sysfs duty in its native integer-nanosecond unit."""

        if isinstance(duty_ns, bool) or not isinstance(duty_ns, int) or not 0 <= duty_ns <= self._period_ns:
            raise ValueError(f"PWM duty must be an integer from 0 to {self._period_ns} ns")
        with self._lock:
            try:
                enabled = int(self._enable_path.read_text(encoding="ascii").strip())
                period = int(self._period_path.read_text(encoding="ascii").strip())
                polarity = self._polarity_path.read_text(encoding="ascii").strip()
                # Recover a disabled or externally altered output through a
                # full-cooling state before applying a lower requested duty.
                if enabled != 1 or period != self._period_ns or polarity != "normal":
                    self._configure_full_locked()
                period = int(self._period_path.read_text(encoding="ascii").strip())
                self._duty_path.write_text(str(duty_ns), encoding="ascii")
                actual = self.read_duty_ns()
            except (OSError, ValueError) as exc:
                raise GpioError(f"cannot set GPIO{self._gpio} PWM duty: {exc}") from exc
            if actual != duty_ns:
                raise GpioError(
                    f"GPIO{self._gpio} PWM read-back mismatch: requested {duty_ns} ns, got {actual} ns"
                )
            return actual

    def read_duty(self) -> int:
        return round(self.read_duty_ns() * 255 / self._period_ns)

    def read_duty_ns(self) -> int:
        with self._lock:
            try:
                period = int(self._period_path.read_text(encoding="ascii").strip())
                raw_duty = int(self._duty_path.read_text(encoding="ascii").strip())
                enabled = int(self._enable_path.read_text(encoding="ascii").strip())
                polarity = self._polarity_path.read_text(encoding="ascii").strip()
                if period != self._period_ns or enabled != 1 or polarity != "normal":
                    raise ValueError("PWM period, enable, or polarity differs from configuration")
                if period <= 0 or not 0 <= raw_duty <= period:
                    raise ValueError("PWM read-back is outside its configured range")
                return raw_duty
            except (OSError, ValueError) as exc:
                raise GpioError(f"cannot read GPIO{self._gpio} PWM duty: {exc}") from exc


class GpioOnOffOutput:
    f"""Drive the existing GPIO{FAN_GPIO} fan switch without pretending it is PWM."""

    driver = "gpio_on_off"
    variable_speed = False

    def __init__(self, line: PinctrlLine | None = None) -> None:
        self._line = line if line is not None else PinctrlLine(FAN_GPIO)
        self._lock = threading.Lock()

    def set_duty(self, duty: int) -> int:
        if isinstance(duty, bool) or not isinstance(duty, int) or not 0 <= duty <= 255:
            raise ValueError("fan output must be an integer from 0 to 255")
        with self._lock:
            state = self._line.set(duty > 0)
            actual = 255 if state.logical_on else 0
            expected = 255 if duty > 0 else 0
            if actual != expected:
                raise GpioError(
                    f"GPIO{FAN_GPIO} fan switch read-back was {actual}, expected {expected}"
                )
            return actual

    def read_duty(self) -> int:
        with self._lock:
            return 255 if self._line.read().logical_on else 0


class HardwarePwm:
    """Owner of the Pi 4's PWM0 peripheral for every fan pin.

    The pins on one channel (GPIO12/18 or GPIO13/19) carry the same waveform, so a
    shared channel runs at the largest duty any of its pins asks for. A pin that
    asks for zero is forced low through ``pinctrl`` instead, which stops it
    independently of the channel. All pins share one frequency.
    """

    def __init__(
        self,
        pwm_root: Path = PWM_ROOT,
        *,
        frequency_hz: int = NIDEC_GATE_PWM_HZ,
        line_factory: Callable[[int], PinctrlLine] = PinctrlLine,
    ) -> None:
        self._root = pwm_root
        self._line_factory = line_factory
        self._frequency_hz = self._validated_frequency(frequency_hz)
        self._lock = threading.RLock()
        self._chip: Path | None = None
        self._claims: dict[int, dict[int, float]] = {}
        self._pin_mode: dict[int, str] = {}

    @staticmethod
    def _validated_frequency(frequency_hz: int) -> int:
        if (
            isinstance(frequency_hz, bool)
            or not isinstance(frequency_hz, int)
            or frequency_hz not in NIDEC_GATE_PWM_HZ_CHOICES
        ):
            choices = ", ".join(str(item) for item in NIDEC_GATE_PWM_HZ_CHOICES)
            raise ValueError(f"PWM frequency must be one of: {choices} Hz")
        return frequency_hz

    @property
    def frequency_hz(self) -> int:
        return self._frequency_hz

    def set_frequency(self, frequency_hz: int) -> None:
        frequency = self._validated_frequency(frequency_hz)
        with self._lock:
            self._frequency_hz = frequency
            for channel in sorted(self._claims):
                self._apply_channel_locked(channel)

    def set_pin(self, pin: int, fraction: float) -> None:
        spec = hardware_pwm_pin(pin)
        if spec is None:
            raise GpioError(f"GPIO{pin} has no hardware PWM")
        if isinstance(fraction, bool) or not isinstance(fraction, (int, float)) or not 0.0 <= float(fraction) <= 1.0:
            raise ValueError("PWM duty must be between 0 and 1")
        channel, alt, _ = spec
        with self._lock:
            claims = self._claims.setdefault(channel, {})
            if fraction <= 0.0:
                claims.pop(pin, None)
                self._apply_channel_locked(channel)
                if self._pin_mode.get(pin) != "low":
                    self._line_factory(pin).set(False)
                    self._pin_mode[pin] = "low"
                return
            claims[pin] = float(fraction)
            self._apply_channel_locked(channel)
            if self._pin_mode.get(pin) != "pwm":
                self._line_factory(pin).set_alt(alt)
                self._pin_mode[pin] = "pwm"

    def hold_full(self, pin: int) -> None:
        """Leave the pin driven high through ``pinctrl``, which keeps the fan at full output."""

        spec = hardware_pwm_pin(pin)
        if spec is None:
            raise GpioError(f"GPIO{pin} has no hardware PWM")
        with self._lock:
            self._claims.setdefault(spec[0], {}).pop(pin, None)
            self._line_factory(pin).set(True)
            self._pin_mode[pin] = "high"
            self._apply_channel_locked(spec[0])

    def pin_status(self, pin: int) -> dict[str, object]:
        spec = hardware_pwm_pin(pin)
        if spec is None:
            raise GpioError(f"GPIO{pin} has no hardware PWM")
        channel = spec[0]
        with self._lock:
            claims = dict(self._claims.get(channel, {}))
            mode = self._pin_mode.get(pin)
            status: dict[str, object] = {
                "pin": pin,
                "channel": channel,
                "method": "hardware_pwm",
                "mode": mode,
                "frequency_hz": self._frequency_hz,
                "frequency_choices_hz": list(NIDEC_GATE_PWM_HZ_CHOICES),
                "requested_fraction": claims.get(pin, 0.0),
                "effective_fraction": max(claims.values(), default=0.0) if mode == "pwm" else (1.0 if mode == "high" else 0.0),
                "shared_with": sorted(other for other in claims if other != pin),
                "error": None,
            }
            try:
                status["function"] = self._line_factory(pin).function()
                if self._chip is not None:
                    directory = self._chip / f"pwm{channel}"
                    status["period_ns"] = int((directory / "period").read_text(encoding="ascii").strip())
                    status["duty_ns"] = int((directory / "duty_cycle").read_text(encoding="ascii").strip())
                    status["enabled"] = int((directory / "enable").read_text(encoding="ascii").strip())
            except (GpioError, OSError, ValueError) as exc:
                status["error"] = str(exc)
            return status

    def _find_chip(self) -> Path:
        if self._chip is not None:
            return self._chip
        for chip in sorted(self._root.glob("pwmchip*")):
            try:
                driver = (chip / "device" / "driver").resolve().name
                channels = int((chip / "npwm").read_text(encoding="ascii").strip())
            except (OSError, ValueError):
                continue
            if driver == HARDWARE_PWM_DRIVER and channels >= 2:
                self._chip = chip
                return chip
        raise GpioError("the hardware PWM peripheral is missing; verify the pwm overlay in config.txt")

    def _channel_dir(self, channel: int) -> Path:
        chip = self._find_chip()
        directory = chip / f"pwm{channel}"
        if not directory.exists():
            try:
                (chip / "export").write_text(str(channel), encoding="ascii")
            except OSError as exc:
                if not directory.exists():
                    raise GpioError(f"cannot export hardware PWM channel {channel}: {exc}") from exc
            deadline = time.monotonic() + 1.0
            while not directory.exists() and time.monotonic() < deadline:
                time.sleep(0.01)
            if not directory.exists():
                raise GpioError(f"hardware PWM channel {channel} did not appear after export")
        return directory

    def _apply_channel_locked(self, channel: int) -> None:
        directory = self._channel_dir(channel)
        fraction = max(self._claims.get(channel, {}).values(), default=0.0)
        period = round(1_000_000_000 / self._frequency_hz)
        duty = round(period * fraction)
        try:
            try:
                current_period = int((directory / "period").read_text(encoding="ascii").strip())
            except (OSError, ValueError):
                current_period = 0
            if current_period != period:
                # The kernel refuses a period below the programmed duty.
                (directory / "duty_cycle").write_text("0", encoding="ascii")
                (directory / "period").write_text(str(period), encoding="ascii")
            (directory / "duty_cycle").write_text(str(duty), encoding="ascii")
            (directory / "enable").write_text("1", encoding="ascii")
            actual = (
                int((directory / "period").read_text(encoding="ascii").strip()),
                int((directory / "duty_cycle").read_text(encoding="ascii").strip()),
                int((directory / "enable").read_text(encoding="ascii").strip()),
            )
        except (OSError, ValueError) as exc:
            raise GpioError(f"cannot program hardware PWM channel {channel}: {exc}") from exc
        if actual != (period, duty, 1):
            raise GpioError(f"hardware PWM channel {channel} read back {actual}, expected {(period, duty, 1)}")


_HARDWARE_PWM: HardwarePwm | None = None


def hardware_pwm() -> HardwarePwm:
    """The process-wide PWM0 owner shared by the CPU fan and the Nidec Q3 gate."""

    global _HARDWARE_PWM
    with _HARDWARE_PWM_LOCK:
        if _HARDWARE_PWM is None:
            _HARDWARE_PWM = HardwarePwm()
        return _HARDWARE_PWM


class HardwarePwmPin:
    """One fan pin on the shared PWM0 peripheral; closing leaves it at full output."""

    def __init__(self, pin: int, pwm: HardwarePwm | None = None) -> None:
        if hardware_pwm_pin(pin) is None:
            raise GpioError(f"GPIO{pin} has no hardware PWM")
        self.pin = pin
        self._pwm = pwm if pwm is not None else hardware_pwm()
        self._closed = False

    def set_duty(self, fraction: float) -> None:
        if self._closed:
            raise GpioError(f"GPIO{self.pin} hardware PWM is closed")
        self._pwm.set_pin(self.pin, fraction)

    def set_frequency(self, frequency_hz: int) -> None:
        if self._closed:
            raise GpioError(f"GPIO{self.pin} hardware PWM is closed")
        self._pwm.set_frequency(frequency_hz)

    def status(self) -> dict[str, object]:
        return self._pwm.pin_status(self.pin)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._pwm.hold_full(self.pin)


class HardwarePwmFanOutput:
    f"""Pi board fan on GPIO{FAN_GPIO}, driven by the hardware PWM peripheral."""

    driver = "linux_pwm_sysfs"
    variable_speed = True

    def __init__(self, pin: int = FAN_GPIO, pwm: HardwarePwm | None = None) -> None:
        self._pin = HardwarePwmPin(pin, pwm)
        self._duty = 255
        self._lock = threading.Lock()
        self._pin.set_duty(1.0)

    def set_duty(self, duty: int) -> int:
        if isinstance(duty, bool) or not isinstance(duty, int) or not 0 <= duty <= 255:
            raise ValueError("fan output must be an integer from 0 to 255")
        with self._lock:
            self._pin.set_duty(duty / 255)
            self._duty = duty
            return duty

    def read_duty(self) -> int:
        with self._lock:
            return self._duty

    def close(self) -> None:
        self._pin.close()


class NidecFanOutput:
    f"""Speed control plus GPIO{NIDEC_POWER_GPIO}'s fan-power cutoff for both Nidec fans.

    ``gate_pwm`` modulates the Q3 gate (the only control that works on this
    harness), ``pwm_wire`` drives the fan's 10 Hz open-drain PWM input and gates Q3
    separately, and ``on_off`` only switches Q3.
    """

    driver = "linux_pwm_sysfs"

    def __init__(
        self,
        pwm: FanOutput | None = None,
        power_gate: PinctrlLine | None = None,
        *,
        speed_control: str = NIDEC_SPEED_CONTROL,
        gate_pwm: HardwarePwmPin | None = None,
    ) -> None:
        if speed_control not in NIDEC_SPEED_CONTROL_MODES:
            raise ValueError(f"speed_control must be one of: {', '.join(NIDEC_SPEED_CONTROL_MODES)}")
        self.speed_control = speed_control
        self.variable_speed = speed_control != "on_off"
        self._power_gate = power_gate if power_gate is not None else PinctrlLine(NIDEC_POWER_GPIO)
        self._lock = threading.RLock()
        self._fraction = 0.0
        self._enabled = False
        self._gate_pwm: HardwarePwmPin | None = None
        if speed_control == "gate_pwm":
            self._gate_pwm = gate_pwm if gate_pwm is not None else HardwarePwmPin(NIDEC_POWER_GPIO)
            self._gate_pwm.set_duty(0.0)
        else:
            self._set_power(False)
        self._pwm = (
            pwm
            if pwm is not None
            else PwmSysfsOutput(
                gpio=NIDEC_PWM_GPIO,
                initial_duty=0,
                require_open_drain=True,
            )
        )
        # Only "pwm_wire" uses the fan's PWM input; otherwise it stays released
        # (full speed) and cannot fight the gate control.
        self._pwm.set_duty(0 if speed_control == "pwm_wire" else 255)

    def _set_power(self, enabled: bool) -> None:
        try:
            state = self._power_gate.set(enabled)
        except GpioError:
            raise
        if state.logical_on is not enabled:
            expected = "on" if enabled else "off"
            raise GpioError(f"GPIO{NIDEC_POWER_GPIO} Nidec power gate did not read back {expected}")

    def _apply_gate_pwm_locked(self) -> None:
        assert self._gate_pwm is not None
        self._gate_pwm.set_duty(self._fraction if self._enabled else 0.0)

    def set_duty(self, duty: int) -> int:
        if isinstance(duty, bool) or not isinstance(duty, int) or not 0 <= duty <= 255:
            raise ValueError("Nidec PWM duty must be an integer from 0 to 255")
        with self._lock:
            if self.speed_control == "on_off":
                self._set_power(duty > 0)
                return 255 if duty > 0 else 0
            if self.speed_control == "gate_pwm":
                self._fraction = duty / 255
                self._apply_gate_pwm_locked()
                return duty
            return self._pwm.set_duty(duty)

    def set_pwm_duty_ns(self, duty_ns: int) -> int:
        if isinstance(duty_ns, bool) or not isinstance(duty_ns, int) or not 0 <= duty_ns <= PWM_PERIOD_NS:
            raise ValueError(f"Nidec PWM duty must be an integer from 0 to {PWM_PERIOD_NS} ns")
        with self._lock:
            if self.speed_control == "on_off":
                raise GpioError("Nidec speed control is unavailable; the fans only switch on and off")
            if self.speed_control == "gate_pwm":
                # The normalized 0..PWM_PERIOD_NS scale is the fraction of each
                # gate-PWM period during which Q3 conducts.
                self._fraction = duty_ns / PWM_PERIOD_NS
                self._apply_gate_pwm_locked()
                return duty_ns
            setter = getattr(self._pwm, "set_duty_ns", None)
            if setter is None:
                raise GpioError("Nidec PWM backend does not support nanosecond duty control")
            return setter(duty_ns)

    def read_pwm_duty_ns(self) -> int:
        with self._lock:
            if self.speed_control == "gate_pwm":
                return round(self._fraction * PWM_PERIOD_NS)
            reader = getattr(self._pwm, "read_duty_ns", None)
            if reader is None:
                raise GpioError("Nidec PWM backend does not report nanosecond duty")
            return reader()

    def set_power_enabled(self, enabled: bool) -> None:
        if not isinstance(enabled, bool):
            raise TypeError("power enabled state must be a boolean")
        with self._lock:
            if self.speed_control == "gate_pwm":
                self._enabled = enabled
                self._apply_gate_pwm_locked()
                return
            self._set_power(enabled)

    def set_gate_frequency(self, frequency_hz: int) -> None:
        if self._gate_pwm is None:
            raise GpioError("gate PWM is not the active speed control")
        self._gate_pwm.set_frequency(frequency_hz)

    def read_duty(self) -> int:
        with self._lock:
            if self.speed_control == "gate_pwm":
                return round(self._fraction * 255)
            if self.speed_control == "on_off":
                return 255 if self._power_gate.read().logical_on else 0
            return self._pwm.read_duty()

    def gate_status(self) -> dict[str, object]:
        if self._gate_pwm is not None:
            gate_pwm = self._gate_pwm.status()
            conducting = gate_pwm.get("mode") in {"pwm", "high"}
            return {
                "gpio": NIDEC_POWER_GPIO,
                "enabled": conducting if gate_pwm.get("error") is None else None,
                "physical_level": None,
                "role": f"Q3 GPIO{NIDEC_POWER_GPIO} hardware PWM chops the low-side supply of both Nidec fans",
                "pwm": gate_pwm,
                **({"error": gate_pwm["error"]} if gate_pwm.get("error") else {}),
            }
        try:
            state = self._power_gate.read()
        except GpioError as exc:
            return {"gpio": NIDEC_POWER_GPIO, "enabled": None, "error": str(exc)}
        return {
            "gpio": NIDEC_POWER_GPIO,
            "enabled": state.logical_on,
            "physical_level": state.physical_level,
            "role": f"Q3 GPIO{NIDEC_POWER_GPIO} low-side power cutoff for both Nidec fans",
        }

    def close(self) -> None:
        if self._gate_pwm is not None:
            self._gate_pwm.close()


class _UnavailableOutput:
    driver = "unavailable"
    variable_speed = True

    def __init__(self, reason: str) -> None:
        self.reason = reason

    def set_duty(self, duty: int) -> int:
        del duty
        raise GpioError(self.reason)

    def read_duty(self) -> int:
        raise GpioError(self.reason)


def default_fan_output(mode: str | None = None) -> FanOutput:
    """Use the hardware PWM when the fan pin has it, else the verified digital switch."""

    selected = mode if mode is not None else os.environ.get(
        "GIMBAL_FAN_OUTPUT",
        "hardware_pwm" if hardware_pwm_pin(FAN_GPIO) is not None else DEFAULT_OUTPUT_MODE,
    )
    if selected == "hardware_pwm":
        try:
            return HardwarePwmFanOutput()
        except GpioError:
            # Without the PWM peripheral the fan still gets a truthful on/off switch.
            return GpioOnOffOutput()
    if selected == "gpio_on_off":
        return GpioOnOffOutput()
    if selected == "pwm_sysfs":
        return PwmSysfsOutput()
    raise GpioError(f"unsupported Pi fan output mode: {selected!r}")
