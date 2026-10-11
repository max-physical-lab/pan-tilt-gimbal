"""Control loop shared by every cooling output: modes, manual duty, startup kick, failsafe and persisted settings.

A subclass supplies the control signal (CPU temperature for the Pi board fan, motor power for the Nidec pair)
and the settings type; this module knows nothing about either.
"""

from __future__ import annotations

import json
import os
import threading
from dataclasses import asdict
from pathlib import Path
from typing import Any, Callable

from gimbalctl.hardware.fan_constants import PWM_PERIOD_NS
from gimbalctl.hardware.fan_outputs import FanOutput, default_fan_output
from gimbalctl.hardware.gpio import GpioError

Settings = Any  # a frozen settings dataclass exposing ``failsafe_duty_percent``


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
        cooling_target: str,
        control_pin: int,
        profile_configured: bool = True,
        profile_error: str | None = None,
        status_reader: Callable[[], dict[str, object]] | None = None,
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
        self._cooling_target = cooling_target
        self._control_pin = control_pin
        self._profile_configured = profile_configured
        self._profile_error = profile_error
        self._status_reader = status_reader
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
        self._last_updated_at: float | None = None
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
            driver = getattr(self._output, "driver", "unknown")
            status = {
                "pin": self._control_pin,
                "cooling_target": self._cooling_target,
                "enabled": isinstance(duty, int) and duty > 0,
                "physical_level": None,
                "output_configured": output_error is None,
                "driver": driver,
                "control_capability": (
                    "variable_speed"
                    if getattr(self._output, "variable_speed", False)
                    else "on_off"
                ),
                "mode": self._mode,
                "manual_duty_percent": self._manual_duty_percent if self._mode == "manual" else None,
                "requested_duty_percent": self._requested_duty_percent,
                "duty_percent": round(duty * 100 / 255, 1) if isinstance(duty, int) else None,
                "automatic_profile_configured": self._profile_configured,
                "profile_error": self._profile_error,
                "failsafe": self._failsafe,
                "failsafe_reason": self._failsafe_reason_locked() if self._failsafe else None,
                "output_error": self._output_error or output_error,
                "feedback": (
                    "GPIO output read-back; fan RPM is not measured"
                    if driver == "gpio_on_off"
                    else "PWM duty read-back; fan RPM is not measured"
                ),
                "settings": asdict(self._settings),
            }
            status.update(self._signal_status_locked(now))
            if self._status_reader is not None:
                try:
                    status.update(self._status_reader())
                except (OSError, ValueError, GpioError) as exc:
                    status["hardware_status_error"] = str(exc)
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

    def set_enabled(self, enabled: bool) -> dict[str, object]:
        if not isinstance(enabled, bool):
            raise TypeError("enabled must be a boolean")
        return self.set_mode("on" if enabled else "off")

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
            self._profile_configured = True
            self._profile_error = None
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
        profile_ready = self._profile_configured
        self._failsafe = self._mode == "auto" and (not fresh or not profile_ready)
        if self._mode == "manual" and self._manual_pwm_duty_ns is not None:
            self._requested_duty_percent = self._manual_pwm_duty_ns * 100 / PWM_PERIOD_NS
            self._apply_pwm_duty_ns_locked(self._manual_pwm_duty_ns)
            self._last_updated_at = now
            return
        was_running = self._desired_duty > 0
        if self._mode == "on":
            requested = 100
        elif self._mode == "off":
            requested = 0
        elif self._mode == "manual":
            requested = self._manual_duty_percent
        elif not fresh or not profile_ready:
            requested = self._settings.failsafe_duty_percent
        else:
            requested = self._auto_duty_locked(now, was_running)

        if requested > 0 and self._desired_duty == 0:
            self._kick_until = now + self._startup_kick_seconds
        if requested > 0 and now < self._kick_until:
            requested = max(requested, self._startup_kick_duty_percent)
        self._requested_duty_percent = requested
        self._apply_duty_locked(round(requested * 255 / 100))
        self._last_updated_at = now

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
