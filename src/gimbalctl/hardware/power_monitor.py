"""INA3221 three-channel voltage / current / power monitor on the shared I2C1 bus.

``deploy/config/power-monitor.json`` is shipped inside each fan-control release and names the
bus, the address, the on-board shunt value and what each channel measures. ``invert`` flips the
current sign of a channel whose IN+/IN- leads are swapped, so wiring slips never reach the pages.

The sampler runs in its own thread and only reads: a missing chip or a bus error becomes
``available: false`` with the reason and never reaches the thermal control that hosts it.
"""

from __future__ import annotations

import fcntl
import json
import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

CONFIG_ENV = "GIMBAL_POWER_MONITOR_FILE"
CONFIG_RELATIVE_PATH = "deploy/config/power-monitor.json"
I2C_SLAVE = 0x0703
REG_CONFIG = 0x00
REG_SHUNT = (0x01, 0x03, 0x05)
REG_BUS = (0x02, 0x04, 0x06)
CONFIG_AVG16 = 0x7527  # three channels on, 16-sample average, 1.1 ms conversions, continuous
SHUNT_LSB_V = 40e-6
BUS_LSB_V = 8e-3
SATURATED_COUNTS = 4090  # 13-bit shunt register full scale is +-4095 (+-163.8 mV)
SAMPLE_INTERVAL_SECONDS = 0.5
STALE_AFTER_SECONDS = 3.0


@dataclass(frozen=True)
class ChannelConfig:
    id: str
    label: str
    invert: bool


@dataclass(frozen=True)
class PowerConfig:
    bus: int
    address: int
    shunt_ohm: float
    channels: tuple[ChannelConfig, ChannelConfig, ChannelConfig]


def load_power_config(path: Path | None = None) -> PowerConfig:
    path = path or Path(os.environ.get(CONFIG_ENV) or Path(__file__).resolve().parents[3] / CONFIG_RELATIVE_PATH)
    raw = json.loads(path.read_text(encoding="utf-8"))
    address = int(str(raw["address"]), 0)
    shunt_ohm = float(raw["shunt_ohm"])
    channels = tuple(ChannelConfig(str(c["id"]), str(c["label"]), c.get("invert") is True) for c in raw["channels"])
    if not 0x40 <= address <= 0x43:
        raise ValueError("address must be 0x40..0x43 (INA3221 A0 strap)")
    if not 0 < shunt_ohm <= 10:
        raise ValueError("shunt_ohm must be a positive resistance in ohms")
    if len(channels) != 3 or len({c.id for c in channels}) != 3:
        raise ValueError("exactly three channels with distinct ids are required")
    return PowerConfig(int(raw["bus"]), address, shunt_ohm, channels)  # type: ignore[arg-type]


def channel_reading(shunt_raw: int, bus_raw: int, shunt_ohm: float, invert: bool) -> dict[str, Any]:
    """One channel from its two signed 16-bit registers (data sits in bits 15..3)."""
    shunt_counts, bus_counts = shunt_raw >> 3, bus_raw >> 3
    volts = bus_counts * BUS_LSB_V
    amps = shunt_counts * SHUNT_LSB_V / shunt_ohm * (-1 if invert else 1)
    return {
        "volts": round(volts, 3),
        "amps": round(amps, 4),
        "watts": round(volts * amps, 3),
        "shunt_saturated": abs(shunt_counts) >= SATURATED_COUNTS,
    }


class Ina3221:
    """Register access over /dev/i2c-N; registers are big-endian, so no SMBus byte swap is applied."""

    def __init__(self, bus: int, address: int) -> None:
        self._fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR)
        try:
            fcntl.ioctl(self._fd, I2C_SLAVE, address)
        except OSError:
            os.close(self._fd)
            raise

    def configure(self) -> None:
        os.write(self._fd, bytes((REG_CONFIG, CONFIG_AVG16 >> 8, CONFIG_AVG16 & 0xFF)))

    def read_register(self, register: int) -> int:
        os.write(self._fd, bytes((register,)))
        data = os.read(self._fd, 2)
        if len(data) != 2:
            raise OSError("short INA3221 register read")
        return int.from_bytes(data, "big", signed=True)

    def close(self) -> None:
        os.close(self._fd)


class PowerMonitor:
    def __init__(
        self,
        config: PowerConfig,
        *,
        device_factory: Callable[[int, int], Any] = Ina3221,
        clock: Callable[[], float] = time.monotonic,
        interval: float = SAMPLE_INTERVAL_SECONDS,
    ) -> None:
        self._config = config
        self._device_factory = device_factory
        self._clock = clock
        self._interval = interval
        self._lock = threading.Lock()
        self._sample: tuple[float, list[dict[str, Any]]] | None = None
        self._error: str | None = "no sample yet"
        self._stop = threading.Event()
        self._first_result = threading.Event()  # set by the first sample or the first failure
        self._thread = threading.Thread(target=self._run, name="power-monitor", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2)

    def wait_first_sample(self, timeout: float) -> None:
        """Let a consumer that must not act blind (the fan) wait for the first reading or the first failure."""
        self._first_result.wait(timeout)

    def channel_watts(self, ids: tuple[str, ...]) -> float:
        """Summed power of the named channels (never negative); raises ValueError when there is no fresh reading."""
        status = self.status()
        if not status["available"]:
            raise ValueError(f"motor power unavailable: {status['error']}")
        by_id = {channel["id"]: channel for channel in status["channels"]}
        missing = [name for name in ids if name not in by_id]
        if missing:
            raise ValueError(f"power channel(s) not configured: {', '.join(missing)}")
        return max(0.0, sum(by_id[name]["watts"] for name in ids))

    def sample_once(self, device: Any) -> list[dict[str, Any]]:
        readings = []
        for channel, shunt_reg, bus_reg in zip(self._config.channels, REG_SHUNT, REG_BUS):
            shunt_raw = device.read_register(shunt_reg)
            reading = channel_reading(shunt_raw, device.read_register(bus_reg), self._config.shunt_ohm, channel.invert)
            readings.append({"id": channel.id, "label": channel.label, **reading})
        return readings

    def _run(self) -> None:
        device = None
        while True:
            try:
                if device is None:
                    device = self._device_factory(self._config.bus, self._config.address)
                    device.configure()
                readings = self.sample_once(device)
                with self._lock:
                    self._sample, self._error = (self._clock(), readings), None
            except OSError as exc:
                with self._lock:
                    self._error = f"INA3221 0x{self._config.address:02x} on i2c-{self._config.bus}: {exc}"
                if device is not None:
                    device.close()
                    device = None
            self._first_result.set()
            if self._stop.wait(self._interval):
                break
        if device is not None:
            device.close()

    def status(self) -> dict[str, Any]:
        with self._lock:
            sample, error = self._sample, self._error
        age = None if sample is None else round(self._clock() - sample[0], 3)
        fresh = sample is not None and age is not None and age <= STALE_AFTER_SECONDS and error is None
        channels = sample[1] if fresh else []
        return {
            "available": fresh,
            "error": None if fresh else (error or "stale sample"),
            "age_seconds": age,
            "address": f"0x{self._config.address:02x}",
            "shunt_ohm": self._config.shunt_ohm,
            "channels": channels,
            "total_watts": round(sum(c["watts"] for c in channels), 3) if channels else None,
            "feedback": "INA3221 register read-back; not a calibrated instrument",
        }
