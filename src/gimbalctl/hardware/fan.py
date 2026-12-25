"""Cooling control: the Pi board fan follows CPU temperature, the Nidec motor fans follow motor power.

Both share one loop (modes, manual duty, startup kick, failsafe, persisted settings). Heat in the motors
follows the electrical power they draw, so their fans are driven from the measured motor power, smoothed
with a fast attack and a slow release that mimics thermal mass. The Pi's Python never bit-bangs GPIO and
no controller accesses GPIO17 or motor CAN.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from dataclasses import asdict
from pathlib import Path
from typing import Any, Callable

from gimbalctl.hardware.fan_curves import (
    FanSettings,
    PowerFanSettings,
    PowerSmoother,
    TEMPERATURE_RANGE_C,
    auto_duty_percent,
    power_duty_percent,
    read_cpu_temperature,
)
from gimbalctl.hardware.fan_outputs import (
    NIDEC_TACH_B_GPIO,
    PWM_PERIOD_NS,
    FanOutput,
    NidecFanOutput,
    TachometerMonitor,
    _UnavailableOutput,
    default_fan_output,
    NIDEC_POWER_GPIO,
    FAN_GPIO,
)
from gimbalctl.hardware.gpio import GpioError, PinctrlLine

Settings = Any  # a frozen settings dataclass exposing ``failsafe_duty_percent``

SAMPLE_INTERVAL_SECONDS = 1.0
TEMPERATURE_MAX_AGE_SECONDS = 3.0
STARTUP_KICK_SECONDS = 1.0
POWER_MAX_AGE_SECONDS = 3.0
# A stopped fan can need more than its running duty to break away, so a start from rest is lifted to
# at least this level for the kick window. It is a modest lift, not full speed: a 100% kick is the
# audible burst on every boot, restart and stop->run.
STARTUP_KICK_DUTY_PERCENT = 60
NIDEC_STARTUP_KICK_DUTY_PERCENT = 30


class CoolingLoop:
    """Mode, manual, startup-kick, failsafe and settings-persistence machinery shared by every cooling loop.

    A subclass supplies the control signal: ``_observe_locked`` refreshes it, ``_auto_duty_locked`` maps it to
    a duty, and ``_signal_status_locked`` reports it.
    """

    def __init__(
        self,
        output: FanOutput | None,
        *,
        settings: Settings,
        state_path: Path | None,
        clock: Callable[[], float],
        sample_interval: float,
        startup_kick_seconds: float,
        startup_kick_duty_percent: int,
    ) -> None:
        if sample_interval <= 0 or startup_kick_seconds < 0:
            raise ValueError("fan controller timing parameters are invalid")
        self._output = output if output is not None else default_fan_output()
        self._settings = settings
        self._state_path = state_path
        self._clock = clock
        self._sample_interval = sample_interval
        self._startup_kick_seconds = startup_kick_seconds
        self._startup_kick_duty_percent = startup_kick_duty_percent
        # The selected mode intentionally resets to Auto after a service or Pi
        # restart. Persistent Manual Off must never silently disable cooling.
        self._mode = "auto"
        self._manual_duty_percent = 0
        self._manual_pwm_duty_ns: int | None = None
        self._desired_duty = 100
        self._requested_duty_percent = 100
        self._kick_until = 0.0
        self._output_error: str | None = None
        self._failsafe = False
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._worker: threading.Thread | None = None

    # -- the control signal: supplied by the subclass ------------------------------------------------------------
    def _parse_settings(self, raw: object, base: Settings | None) -> Settings:
        raise NotImplementedError

    def _observe_locked(self, now: float) -> bool:
        """Refresh the control signal; True when it is fresh enough for Auto to act on."""
        raise NotImplementedError

    def _auto_duty_locked(self, now: float, was_running: bool) -> int:
        raise NotImplementedError

    def _signal_status_locked(self, now: float) -> dict[str, object]:
        raise NotImplementedError

    def _failsafe_reason_locked(self) -> str:
        raise NotImplementedError

    # -- lifecycle -----------------------------------------------------------------------------------------------
    def start(self) -> None:
        """Apply the first sample at once; with no fresh sample the failsafe duty applies."""

        with self._lock:
            if self._worker and self._worker.is_alive():
                return
            self._kick_until = self._clock() + self._startup_kick_seconds
            self._sample_and_apply_locked()
            self._stop.clear()
            self._worker = threading.Thread(
                target=self._run, name="gimbal-fan-control", daemon=True
            )
            self._worker.start()

    def close(self) -> None:
        self._stop.set()
        worker = self._worker
        if worker and worker is not threading.current_thread():
            worker.join(timeout=max(2.0, self._sample_interval * 2))
        close_output = getattr(self._output, "close", None)
        if callable(close_output):
            try:
                close_output()
            except GpioError:
                pass

    def status(self) -> dict[str, object]:
        with self._lock:
            now = self._clock()
            try:
                duty = self._output.read_duty()
                output_error = None
            except GpioError as exc:
                duty = None
                output_error = str(exc)
            status = {
                "driver": getattr(self._output, "driver", "unknown"),
                "output_configured": output_error is None,
                "mode": self._mode,
                "requested_duty_percent": self._requested_duty_percent,
                "duty_percent": round(duty * 100 / 255, 1) if isinstance(duty, int) else None,
                "failsafe": self._failsafe,
                "failsafe_reason": self._failsafe_reason_locked() if self._failsafe else None,
                "output_error": self._output_error or output_error,
                "settings": asdict(self._settings),
            }
            status.update(self._signal_status_locked(now))
            return status

    # -- commands ------------------------------------------------------------------------------------------------
    def set_mode(self, mode: str) -> dict[str, object]:
        if mode not in {"auto", "on", "off"}:
            raise ValueError("mode must be one of: auto, on, off")
        with self._lock:
            self._mode = mode
            self._manual_pwm_duty_ns = None
            self._sample_and_apply_locked()
            return self.status()

    def set_manual_duty(self, duty_percent: int) -> dict[str, object]:
        if (
            isinstance(duty_percent, bool)
            or not isinstance(duty_percent, int)
            or not 0 <= duty_percent <= 100
        ):
            raise ValueError("duty_percent must be an integer from 0 to 100")
        with self._lock:
            self._mode = "manual"
            self._manual_duty_percent = duty_percent
            self._manual_pwm_duty_ns = None
            self._sample_and_apply_locked()
            return self.status()

    def set_manual_pwm_duty_ns(self, duty_ns: int) -> dict[str, object]:
        del duty_ns
        raise GpioError("nanosecond PWM control is available only for the Nidec output")

    def update_settings(self, raw: object) -> dict[str, object]:
        with self._lock:
            updated = self._parse_settings(raw, self._settings)
            self._persist_settings(updated)
            self._settings = updated
            self._sample_and_apply_locked()
            return self.status()

    # -- the loop ------------------------------------------------------------------------------------------------
    def _run(self) -> None:
        while not self._stop.wait(self._sample_interval):
            with self._lock:
                self._sample_and_apply_locked()

    def _sample_and_apply_locked(self) -> None:
        now = self._clock()
        fresh = self._observe_locked(now)
        self._failsafe = self._mode == "auto" and not fresh
        if self._mode == "manual" and self._manual_pwm_duty_ns is not None:
            self._requested_duty_percent = self._manual_pwm_duty_ns * 100 / PWM_PERIOD_NS
            self._apply_pwm_duty_ns_locked(self._manual_pwm_duty_ns)
            return
        was_running = self._desired_duty > 0
        if self._mode == "on":
            requested = 100
        elif self._mode == "off":
            requested = 0
        elif self._mode == "manual":
            requested = self._manual_duty_percent
        elif not fresh:
            requested = self._settings.failsafe_duty_percent
        else:
            requested = self._auto_duty_locked(now, was_running)

        if requested > 0 and self._desired_duty == 0:
            self._kick_until = now + self._startup_kick_seconds
        if requested > 0 and now < self._kick_until:
            requested = max(requested, self._startup_kick_duty_percent)
        self._requested_duty_percent = requested
        self._apply_duty_locked(round(requested * 255 / 100))

    def _apply_pwm_duty_ns_locked(self, duty_ns: int) -> None:
        setter = getattr(self._output, "set_pwm_duty_ns", None)
        if setter is None:
            self._output_error = "PWM backend does not support nanosecond duty control"
            return
        try:
            applied_ns = setter(duty_ns)
            self._desired_duty = round(applied_ns * 255 / PWM_PERIOD_NS)
            self._output_error = None
        except (GpioError, OSError, ValueError) as exc:
            self._output_error = str(exc)

    def _apply_duty_locked(self, duty: int) -> None:
        try:
            applied = self._output.set_duty(duty)
            self._desired_duty = applied
            self._output_error = None
        except GpioError as exc:
            self._output_error = str(exc)
            # One immediate best-effort full-duty retry protects against a
            # transient userspace write error; the kernel PWM remains alive.
            if duty != 255:
                try:
                    self._output.set_duty(255)
                    self._desired_duty = 100
                    self._output_error = f"{exc}; full-duty fallback applied"
                except GpioError as fallback_exc:
                    self._output_error = f"{exc}; full-duty fallback failed: {fallback_exc}"

    # -- persistence ---------------------------------------------------------------------------------------------
    def _load_settings(self, default: Settings) -> Settings:
        if self._state_path is None:
            return default
        try:
            payload = json.loads(self._state_path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return default
        except (OSError, json.JSONDecodeError) as exc:
            raise GpioError(f"cannot read fan settings: {exc}") from exc
        if not isinstance(payload, dict):
            raise GpioError("fan settings file must contain an object")
        try:
            return self._parse_settings(payload, None)
        except ValueError as exc:
            raise GpioError(f"invalid saved fan settings: {exc}") from exc

    def _persist_settings(self, settings: Settings) -> None:
        if self._state_path is None:
            return
        parent = self._state_path.parent
        try:
            parent.mkdir(parents=True, exist_ok=True)
            temporary = self._state_path.with_name(f".{self._state_path.name}.{os.getpid()}.tmp")
            with temporary.open("w", encoding="utf-8") as stream:
                json.dump(asdict(settings), stream, separators=(",", ":"), sort_keys=True)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            temporary.chmod(0o600)
            os.replace(temporary, self._state_path)
        except OSError as exc:
            raise GpioError(f"cannot persist fan settings: {exc}") from exc


class FanController(CoolingLoop):
    """Pi board fan: CPU temperature to duty over the shared control loop."""

    def __init__(
        self,
        output: FanOutput | None = None,
        *,
        temperature_reader: Callable[[], float] = read_cpu_temperature,
        state_path: Path | None = None,
        clock: Callable[[], float] = time.monotonic,
        sample_interval: float = SAMPLE_INTERVAL_SECONDS,
        temperature_max_age: float = TEMPERATURE_MAX_AGE_SECONDS,
        startup_kick_seconds: float = STARTUP_KICK_SECONDS,
        startup_kick_duty_percent: int = STARTUP_KICK_DUTY_PERCENT,
    ) -> None:
        if temperature_max_age <= 0:
            raise ValueError("fan controller timing parameters are invalid")
        self._temperature_reader = temperature_reader
        self._temperature_max_age = temperature_max_age
        self._temperature_c: float | None = None
        self._temperature_at: float | None = None
        self._temperature_error: str | None = None
        super().__init__(
            output,
            settings=FanSettings(),
            state_path=state_path,
            clock=clock,
            sample_interval=sample_interval,
            startup_kick_seconds=startup_kick_seconds,
            startup_kick_duty_percent=startup_kick_duty_percent,
        )
        self._settings = self._load_settings(FanSettings())

    def _parse_settings(self, raw: object, base: FanSettings | PowerFanSettings | None) -> FanSettings:
        assert base is None or isinstance(base, FanSettings)
        return FanSettings.parse(raw, base=base)

    def _observe_locked(self, now: float) -> bool:
        try:
            temperature = float(self._temperature_reader())
            if (
                not math.isfinite(temperature)
                or not TEMPERATURE_RANGE_C[0] <= temperature <= TEMPERATURE_RANGE_C[1]
            ):
                raise ValueError("temperature is outside the configured sensor range")
            self._temperature_c = temperature
            self._temperature_at = now
            self._temperature_error = None
        except (OSError, OverflowError, ValueError, TypeError) as exc:
            self._temperature_error = str(exc) or type(exc).__name__
        return self._temperature_fresh(now)

    def _temperature_fresh(self, now: float) -> bool:
        return (
            self._temperature_at is not None
            and now - self._temperature_at <= self._temperature_max_age
            and self._temperature_c is not None
        )

    def _auto_duty_locked(self, now: float, was_running: bool) -> int:
        assert self._temperature_c is not None and isinstance(self._settings, FanSettings)
        return auto_duty_percent(self._temperature_c, self._settings, was_running=was_running)

    def _signal_status_locked(self, now: float) -> dict[str, object]:
        settings = self._settings
        assert isinstance(settings, FanSettings)
        fresh = self._temperature_fresh(now)
        age = round(max(0.0, now - self._temperature_at), 2) if self._temperature_at is not None else None
        return {
            "pin": FAN_GPIO,
            "temperature_source": "pi_cpu_thermal_sensor",
            "temperature_c": round(self._temperature_c, 1) if fresh and self._temperature_c is not None else None,
            "temperature_age_seconds": age,
            "temperature_available": fresh,
            "temperature_error": self._temperature_error if not fresh else None,
            "over_target": bool(fresh and self._temperature_c is not None and self._temperature_c >= settings.target_temperature_c),
        }

    def _failsafe_reason_locked(self) -> str:
        return "cpu_temperature_unavailable"


class NidecFanController(CoolingLoop):
    """Nidec motor-cooling adapter: motor power (INA3221) to fan duty over the shared control loop."""

    def __init__(
        self,
        *,
        power_source: Callable[[], float],
        state_path: Path = Path("/var/lib/pan-tilt-gimbal-fan-api/nidec-power.json"),
        output: FanOutput | None = None,
        tachometer: TachometerMonitor | None = None,
        tachometer_b: TachometerMonitor | None = None,
        clock: Callable[[], float] = time.monotonic,
        sample_interval: float = SAMPLE_INTERVAL_SECONDS,
        power_max_age: float = POWER_MAX_AGE_SECONDS,
        startup_kick_seconds: float = 1.0,
        startup_kick_duty_percent: int = NIDEC_STARTUP_KICK_DUTY_PERCENT,
    ) -> None:
        self._power_source = power_source
        self._power_max_age = power_max_age
        self._smoother = PowerSmoother()
        self._power_raw_w: float | None = None
        self._power_at: float | None = None
        self._power_error: str | None = None
        self._tachometer = tachometer if tachometer is not None else TachometerMonitor()
        self._tachometer_b = tachometer_b if tachometer_b is not None else TachometerMonitor(line=NIDEC_TACH_B_GPIO)
        self._nidec_output: NidecFanOutput | None = None
        if output is None:
            gate = PinctrlLine(NIDEC_POWER_GPIO)
            try:
                self._nidec_output = NidecFanOutput(power_gate=gate)
                selected_output: FanOutput = self._nidec_output
            except GpioError as exc:
                reason = str(exc)
                # With the PWM GPIO unavailable its open-circuit PWM input requests
                # full speed; turn Q3 on so that this independent fallback works.
                try:
                    gate.set(True)
                except GpioError as gate_error:
                    reason = f"{reason}; power gate fallback failed: {gate_error}"
                selected_output = _UnavailableOutput(reason)
        else:
            selected_output = output
            self._nidec_output = output if isinstance(output, NidecFanOutput) else None

        super().__init__(
            selected_output,
            settings=PowerFanSettings(),
            state_path=state_path,
            clock=clock,
            sample_interval=sample_interval,
            startup_kick_seconds=startup_kick_seconds,
            startup_kick_duty_percent=startup_kick_duty_percent,
        )
        self._settings = self._load_settings(PowerFanSettings())

    def _parse_settings(self, raw: object, base: FanSettings | PowerFanSettings | None) -> PowerFanSettings:
        assert base is None or isinstance(base, PowerFanSettings)
        return PowerFanSettings.parse(raw, base=base)

    def start(self) -> None:
        self._tachometer.start()
        self._tachometer_b.start()
        # Never decide blind at boot: give the power monitor its first reading before the first duty is applied.
        waiter = getattr(self._power_source, "wait_first_sample", None)
        if callable(waiter):
            waiter(5.0)
        super().start()

    def close(self) -> None:
        super().close()
        self._tachometer.close()
        self._tachometer_b.close()

    def _observe_locked(self, now: float) -> bool:
        try:
            watts = float(self._power_source())
            if not math.isfinite(watts) or watts < 0.0:
                raise ValueError("motor power reading is not a finite non-negative number")
            self._power_raw_w = watts
            self._power_at = now
            self._power_error = None
            assert isinstance(self._settings, PowerFanSettings)
            self._smoother.update(watts, now, self._settings)
        except (OSError, OverflowError, ValueError, TypeError) as exc:
            self._power_error = str(exc) or type(exc).__name__
        return self._power_fresh(now)

    def _power_fresh(self, now: float) -> bool:
        return self._power_at is not None and now - self._power_at <= self._power_max_age and self._smoother.value is not None

    def _auto_duty_locked(self, now: float, was_running: bool) -> int:
        assert self._smoother.value is not None and isinstance(self._settings, PowerFanSettings)
        return power_duty_percent(self._smoother.value, self._settings, was_running=was_running)

    def _failsafe_reason_locked(self) -> str:
        return "power_unavailable"

    def _signal_status_locked(self, now: float) -> dict[str, object]:
        settings = self._settings
        assert isinstance(settings, PowerFanSettings)
        fresh = self._power_fresh(now)
        smoothed = self._smoother.value
        return {
            "power_source": "INA3221 motor_1 + motor_2",
            "power_w": round(smoothed, 2) if fresh and smoothed is not None else None,
            "power_raw_w": round(self._power_raw_w, 2) if fresh and self._power_raw_w is not None else None,
            "power_age_seconds": round(max(0.0, now - self._power_at), 2) if self._power_at is not None else None,
            "power_available": fresh,
            "power_error": self._power_error if not fresh else None,
        }

    def set_manual_pwm_duty_ns(self, duty_ns: int) -> dict[str, object]:
        if isinstance(duty_ns, bool) or not isinstance(duty_ns, int) or not 0 <= duty_ns <= PWM_PERIOD_NS:
            raise ValueError(f"duty_ns must be an integer from 0 to {PWM_PERIOD_NS}")
        with self._lock:
            self._mode = "manual"
            self._manual_pwm_duty_ns = duty_ns
            self._manual_duty_percent = round(duty_ns * 100 / PWM_PERIOD_NS)
            self._requested_duty_percent = duty_ns * 100 / PWM_PERIOD_NS
            self._failsafe = False
            self._apply_pwm_duty_ns_locked(duty_ns)
            return self.status()

    def _apply_duty_locked(self, duty: int) -> None:
        super()._apply_duty_locked(duty)
        self._gate_locked(self._desired_duty > 0)

    def _apply_pwm_duty_ns_locked(self, duty_ns: int) -> None:
        super()._apply_pwm_duty_ns_locked(duty_ns)
        if self._output_error is None:
            self._gate_locked(duty_ns > 0)

    def _gate_locked(self, on: bool) -> None:
        """Q3 is on whenever a duty is asked for. A gate that does not answer is reported and must not end the loop's thread."""

        if self._nidec_output is None:
            return
        try:
            self._nidec_output.set_power_enabled(on)
        except GpioError as exc:
            self._output_error = str(exc)

    def status(self) -> dict[str, object]:
        status = super().status()
        status["tachometer"] = self._tachometer.status()
        status["tachometer_b"] = self._tachometer_b.status()
        if self._nidec_output is not None:
            try:
                status["duty_percent"] = round(self._nidec_output.read_pwm_duty_ns() * 100 / PWM_PERIOD_NS, 6)
            except GpioError:
                pass
        return status
