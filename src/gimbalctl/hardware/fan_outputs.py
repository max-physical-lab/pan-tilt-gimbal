"""Fan hardware: pin and PWM constants, the output drivers and the tachometer."""

from __future__ import annotations

import importlib
import struct
import threading
import time
from collections import deque
from datetime import timedelta
from pathlib import Path
from typing import Callable, Protocol

from gimbalctl.hardware.fan_pins import NIDEC_PWM_PERIOD_NS, hardware_pwm_pin, load_fan_pins
from gimbalctl.hardware.gpio import GpioError, PinctrlLine


PINS = load_fan_pins()
FAN_GPIO = PINS.cpu_fan
NIDEC_PWM_GPIO = PINS.nidec_pwm
NIDEC_POWER_GPIO = PINS.nidec_power_gate
NIDEC_TACH_GPIO = PINS.nidec_tach
NIDEC_TACH_B_GPIO = PINS.nidec_tach_b
PWM_ROOT = Path("/sys/class/pwm")
PWM_PERIOD_NS = NIDEC_PWM_PERIOD_NS
NIDEC_TACH_PULSES_PER_REVOLUTION = 1
# Bench result: the fan's blue PWM input follows a 10 Hz open-drain PWM linearly and FG stays clean;
# push-pull hardware PWM edges couple into FG.
# Fixed carrier of the Q2 MOSFET gate (Pi board fan) on the hardware PWM peripheral. The PWM block
# runs from a 50 MHz clock (20 ns per count), so 50 kHz is the highest carrier that still gives a
# whole 1000-count (10-bit) period; it is far above hearing and the period is never rewritten at runtime.
FAN_PWM_HZ = 50000
HARDWARE_PWM_DRIVER = "bcm2835-pwm"
GPIO_OPEN_DRAIN_FLAGS = 0x6
TACH_WINDOW_SECONDS = 2.0
TACH_EVENT_BUFFER = 4096  # the 16-event kernel default overflows near 600 Hz and halves the reading


class FanOutput(Protocol):
    def set_duty(self, duty: int) -> int: ...

    def read_duty(self) -> int: ...


class PwmSysfsOutput:
    """The Nidec fans' open-drain control wire, driven through the kernel PWM sysfs interface."""

    driver = "linux_pwm_sysfs"
    variable_speed = True

    def __init__(
        self,
        pwm_root: Path = PWM_ROOT,
        period_ns: int = PWM_PERIOD_NS,
        *,
        gpio: int = NIDEC_PWM_GPIO,
        initial_duty: int = 0,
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
        self._chip = self._find_chip(pwm_root, gpio=gpio)
        self._pwm_dir = self._chip / "pwm0"
        self._export_if_needed()
        self._duty_path = self._pwm_dir / "duty_cycle"
        self._period_path = self._pwm_dir / "period"
        self._polarity_path = self._pwm_dir / "polarity"
        self._enable_path = self._pwm_dir / "enable"
        self._lock = threading.RLock()
        self._configure_initial()

    @staticmethod
    def _find_chip(root: Path, *, gpio: int) -> Path:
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
                if gpio_flags != GPIO_OPEN_DRAIN_FLAGS:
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
    """Drive the Pi board fan switch without pretending it is PWM."""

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


class HardwarePwmFanOutput:
    """Pi board fan on the Pi 4's PWM0 peripheral; closing leaves it at full output.

    Zero duty forces the pin low through ``pinctrl``, which stops the fan independently of the channel.
    """

    driver = "linux_pwm_sysfs"
    variable_speed = True

    def __init__(
        self,
        pin: int = FAN_GPIO,
        pwm_root: Path = PWM_ROOT,
        *,
        line_factory: Callable[[int], PinctrlLine] = PinctrlLine,
    ) -> None:
        spec = hardware_pwm_pin(pin)
        if spec is None:
            raise GpioError(f"GPIO{pin} has no hardware PWM")
        self.pin = pin
        self._channel, self._alt = spec
        self._root = pwm_root
        self._line_factory = line_factory
        self._lock = threading.Lock()
        self._chip: Path | None = None
        self._pin_mode: str | None = None
        self._duty = 255
        self.set_duty(255)

    def set_duty(self, duty: int) -> int:
        if isinstance(duty, bool) or not isinstance(duty, int) or not 0 <= duty <= 255:
            raise ValueError("fan output must be an integer from 0 to 255")
        with self._lock:
            self._program(duty / 255)
            mode = "pwm" if duty else "low"
            if self._pin_mode != mode:
                line = self._line_factory(self.pin)
                if duty:
                    line.set_alt(self._alt)
                else:
                    line.set(False)
                self._pin_mode = mode
            self._duty = duty
            return duty

    def read_duty(self) -> int:
        with self._lock:
            return self._duty

    def close(self) -> None:
        """Leave the pin driven high through ``pinctrl``, which keeps the fan at full output."""

        with self._lock:
            self._line_factory(self.pin).set(True)
            self._pin_mode = "high"
            self._program(0.0)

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

    def _channel_dir(self) -> Path:
        channel = self._channel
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

    def _program(self, fraction: float) -> None:
        channel = self._channel
        directory = self._channel_dir()
        period = round(1_000_000_000 / FAN_PWM_HZ)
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


class NidecFanOutput:
    """The fans' 10 Hz open-drain PWM input plus the Q3 power cutoff for both Nidec fans; the controller sets the two together."""

    driver = "linux_pwm_sysfs"
    variable_speed = True

    def __init__(self, pwm: FanOutput | None = None, power_gate: PinctrlLine | None = None) -> None:
        self._power_gate = power_gate if power_gate is not None else PinctrlLine(NIDEC_POWER_GPIO)
        self._lock = threading.RLock()
        self._set_power(False)
        self._pwm = pwm if pwm is not None else PwmSysfsOutput()
        self._pwm.set_duty(0)

    def _set_power(self, enabled: bool) -> None:
        state = self._power_gate.set(enabled)
        if state.logical_on is not enabled:
            expected = "on" if enabled else "off"
            raise GpioError(f"GPIO{NIDEC_POWER_GPIO} Nidec power gate did not read back {expected}")

    def set_duty(self, duty: int) -> int:
        if isinstance(duty, bool) or not isinstance(duty, int) or not 0 <= duty <= 255:
            raise ValueError("Nidec PWM duty must be an integer from 0 to 255")
        with self._lock:
            return self._pwm.set_duty(duty)

    def set_pwm_duty_ns(self, duty_ns: int) -> int:
        if isinstance(duty_ns, bool) or not isinstance(duty_ns, int) or not 0 <= duty_ns <= PWM_PERIOD_NS:
            raise ValueError(f"Nidec PWM duty must be an integer from 0 to {PWM_PERIOD_NS} ns")
        with self._lock:
            setter = getattr(self._pwm, "set_duty_ns", None)
            if setter is None:
                raise GpioError("Nidec PWM backend does not support nanosecond duty control")
            return setter(duty_ns)

    def read_pwm_duty_ns(self) -> int:
        with self._lock:
            reader = getattr(self._pwm, "read_duty_ns", None)
            if reader is None:
                raise GpioError("Nidec PWM backend does not report nanosecond duty")
            return reader()

    def set_power_enabled(self, enabled: bool) -> None:
        if not isinstance(enabled, bool):
            raise TypeError("power enabled state must be a boolean")
        with self._lock:
            self._set_power(enabled)

    def read_duty(self) -> int:
        with self._lock:
            return self._pwm.read_duty()


def nidec_full_output() -> int:
    """Failsafe: close Q3 first, then release the PWM wire (full speed), so a missing PWM driver still cools."""

    if not PinctrlLine(NIDEC_POWER_GPIO).set(True).logical_on:
        raise GpioError(f"GPIO{NIDEC_POWER_GPIO} Nidec power gate did not read back on")
    return PwmSysfsOutput(initial_duty=255).read_duty()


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


def default_fan_output() -> FanOutput:
    """The Pi board fan: hardware PWM, or a truthful on/off switch without the PWM peripheral."""

    try:
        return HardwarePwmFanOutput()
    except GpioError:
        return GpioOnOffOutput()


class TachometerMonitor:
    """Count a fan's FG falling edges through the installed libgpiod v2 bindings."""

    def __init__(
        self,
        *,
        chip: str = "/dev/gpiochip0",
        line: int = NIDEC_TACH_GPIO,
        pulses_per_revolution: int = NIDEC_TACH_PULSES_PER_REVOLUTION,
    ) -> None:
        if isinstance(pulses_per_revolution, bool) or pulses_per_revolution <= 0:
            raise ValueError("tach pulses per revolution must be positive")
        self._chip = chip
        self._line = line
        self._pulses_per_revolution = pulses_per_revolution
        self._events: deque[float] = deque(maxlen=5000)
        self._error: str | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._request: object | None = None
        self._worker: threading.Thread | None = None

    def start(self) -> None:
        if self._worker and self._worker.is_alive():
            return
        self._stop.clear()
        self._worker = threading.Thread(target=self._run, name="nidec-tachometer", daemon=True)
        self._worker.start()

    def close(self) -> None:
        self._stop.set()
        if self._worker and self._worker is not threading.current_thread():
            self._worker.join(timeout=2.0)

    def status(self, *, now: float | None = None) -> dict[str, object]:
        current = time.monotonic() if now is None else now
        with self._lock:
            events = [event for event in self._events if current - event <= TACH_WINDOW_SECONDS]
            error = self._error
            request = self._request
            worker = self._worker
        age = round(max(0.0, current - events[-1]), 3) if events else None
        fresh = len(events) >= 2 and age is not None and age <= 1.5
        rpm = None
        if fresh:
            frequency = (len(events) - 1) / (events[-1] - events[0])
            rpm = round(frequency * 60 / self._pulses_per_revolution)
        signal_level = None
        signal_level_name = None
        signal_level_error = None
        if request is not None:
            try:
                value = request.get_value(self._line)
                value_name = getattr(value, "name", str(value).rsplit(".", 1)[-1])
                if value_name == "ACTIVE":
                    signal_level = 1
                    signal_level_name = "HIGH"
                elif value_name == "INACTIVE":
                    signal_level = 0
                    signal_level_name = "LOW"
                else:
                    signal_level_error = f"unexpected GPIO value {value!r}"
            except Exception as exc:
                signal_level_error = f"{type(exc).__name__}: {exc}"
        if error is not None:
            signal_state = "monitor_error"
        elif not worker or not worker.is_alive():
            signal_state = "worker_stopped"
        elif request is None:
            signal_state = "line_not_acquired"
        elif fresh:
            signal_state = "pulses_detected"
        elif events:
            signal_state = "pulses_stale"
        elif signal_level == 1:
            signal_state = "high_without_falling_edges"
        elif signal_level == 0:
            signal_state = "low_without_falling_edges"
        else:
            signal_state = "signal_level_unavailable"
        return {
            "gpio": self._line,
            "available": fresh,
            "rpm": rpm,
            "pulse_count_2s": len(events),
            "measurement_window_seconds": TACH_WINDOW_SECONDS,
            "pulses_per_revolution": self._pulses_per_revolution,
            "age_seconds": age,
            "error": error,
            "worker_alive": bool(worker and worker.is_alive()),
            "line_request_active": request is not None,
            "signal_level": signal_level,
            "signal_level_name": signal_level_name,
            "signal_level_error": signal_level_error,
            "signal_state": signal_state,
        }

    def _run(self) -> None:
        while not self._stop.is_set():
            request: object | None = None
            try:
                gpiod = importlib.import_module("gpiod")
                line_api = importlib.import_module("gpiod.line")
                # libgpiod 2.x exports LineSettings at the package root;
                # direction, edge, bias, and clock enums live in gpiod.line.
                settings = gpiod.LineSettings(
                    direction=line_api.Direction.INPUT,
                    edge_detection=line_api.Edge.FALLING,
                    bias=line_api.Bias.PULL_UP,
                    event_clock=line_api.Clock.MONOTONIC,
                )
                request = gpiod.request_lines(
                    self._chip,
                    consumer=f"pan-tilt-gimbal-nidec-tach-gpio{self._line}",
                    config={self._line: settings},
                    event_buffer_size=TACH_EVENT_BUFFER,
                )
                with self._lock:
                    self._request = request
                    self._error = None
                while not self._stop.is_set():
                    if request.wait_edge_events(timeout=timedelta(seconds=0.025)):
                        for event in request.read_edge_events():
                            with self._lock:
                                self._events.append(event.timestamp_ns / 1_000_000_000)
            except Exception as exc:
                with self._lock:
                    self._error = f"{type(exc).__name__}: {exc}"
            finally:
                if request is not None:
                    try:
                        request.release()
                    except Exception as exc:
                        with self._lock:
                            self._error = f"{type(exc).__name__}: {exc}"
                    with self._lock:
                        if self._request is request:
                            self._request = None
            self._stop.wait(1.0)
