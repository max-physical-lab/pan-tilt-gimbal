"""INA3221 three-channel voltage / current / power monitor on the shared I2C1 bus.

``deploy/config/power-monitor.json`` is shipped inside each fan-control release and names the
bus, the address, the on-board shunt value and what each channel measures. ``invert`` flips the
current sign of a channel whose IN+/IN- leads are swapped, so wiring slips never reach the pages.

The sampler runs in its own thread and only reads: a missing chip or a bus error becomes
``available: false`` with the reason and never reaches the thermal control that hosts it.

The read rate is an operator setting (``PowerRateSettings``). Each rate maps to a fixed
averaging / conversion-time profile written to the chip so that it converts at least as fast as
it is read; a faster read rate therefore trades current resolution for bandwidth. The INA3221
has no register auto-increment and the controller allows one register read per transfer, so
above 20 Hz only the channels marked ``fast`` in the config (the motors) are read every cycle;
the others and all bus voltages are refreshed at 20 Hz and held in between.
"""

from __future__ import annotations

import collections
import ctypes
import json
import logging
import math
import os
import threading
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from gimbalctl.hardware import i2c_budget
from gimbalctl.hardware.sensor_history import TieredHistory

LOGGER = logging.getLogger("pan-tilt-gimbal.power-monitor")

CONFIG_ENV = "GIMBAL_POWER_MONITOR_FILE"
CONFIG_RELATIVE_PATH = "deploy/config/power-monitor.json"
I2C_RDWR = 0x0707
I2C_M_RD = 0x0001
REG_CONFIG = 0x00
REG_SHUNT = (0x01, 0x03, 0x05)
REG_BUS = (0x02, 0x04, 0x06)
CONFIG_AVG16 = 0x7527  # three channels on, 16-sample average, 1.1 ms conversions, continuous
SHUNT_LSB_V = 40e-6
BUS_LSB_V = 8e-3
SATURATED_COUNTS = 4090  # 13-bit shunt register full scale is +-4095 (+-163.8 mV)
SAMPLE_INTERVAL_SECONDS = 0.5
STALE_AFTER_SECONDS = 3.0
ERROR_RETRY_SECONDS = 0.05
CATCH_UP_PERIODS = 8  # a sampler this far behind stops catching up and re-anchors its schedule
BUS_REFRESH_HZ = i2c_budget.INA3221_SLOW_REGISTER_HZ  # also the rate for channels not marked fast
HISTORY_SAMPLES = 4096
HISTORY_FINE_ROWS = 50_000  # about a minute of full-rate rows at 800 Hz for the chart history
HISTORY_SIGNALS = ("amps", "volts", "watts")
MIN_SETTINGS_INTERVAL_SECONDS = 2.0
MAX_HISTORY_POINTS = 1000
HISTORY_WINDOW_SECONDS = 3600.0
MAX_SAMPLES_REQUEST = 2048

# read_hz -> CONFIG register word. Bit fields: channels 14..12, AVG 11..9, VBUS CT 8..6,
# VSH CT 5..3, mode 2..0 (continuous shunt and bus). Each profile keeps the whole three-channel
# conversion cycle under 90% of the read period (so every read sees fresh data) and then spends
# the remaining time on the longest shunt integration for the best current resolution; 2 Hz is
# the historical 16-average / 1.1 ms profile, kept bit-for-bit.
RATE_PROFILES: dict[int, int] = {
    2: CONFIG_AVG16,
    10: 0x74E7,   # 16 avg, shunt 1.1 ms, bus 588 us: 81 ms cycle
    50: 0x72A7,   # 4 avg, shunt 1.1 ms, bus 332 us: 17 ms cycle
    200: 0x70A7,  # no averaging, shunt 1.1 ms, bus 332 us: 4.3 ms cycle
    800: 0x700F,  # no averaging, shunt 204 us, bus 140 us: 1.03 ms cycle
}
DEFAULT_READ_HZ = 2
_AVERAGES = (1, 4, 16, 64, 128, 256, 512, 1024)
_CONVERSION_US = (140, 204, 332, 588, 1100, 2116, 4156, 8244)


def conversion_cycle_seconds(word: int) -> float:
    """Time for the chip to convert all three channels once under a CONFIG word."""
    averages = _AVERAGES[(word >> 9) & 0x7]
    bus_us = _CONVERSION_US[(word >> 6) & 0x7]
    shunt_us = _CONVERSION_US[(word >> 3) & 0x7]
    return 3 * averages * (bus_us + shunt_us) * 1e-6


@dataclass(frozen=True)
class PowerRateSettings:
    read_hz: int = DEFAULT_READ_HZ

    def __post_init__(self) -> None:
        if isinstance(self.read_hz, bool) or not isinstance(self.read_hz, int) or self.read_hz not in RATE_PROFILES:
            raise ValueError(f"read_hz must be one of {sorted(RATE_PROFILES)}")

    @property
    def config_word(self) -> int:
        return RATE_PROFILES[self.read_hz]

    @property
    def period_seconds(self) -> float:
        return 1.0 / self.read_hz

    def occupancy(self, bus_hz: int, fast_channels: int = 3) -> float:
        return i2c_budget.ina3221_occupancy(self.read_hz, bus_hz, fast_channels)

    def validate_for_bus(self, bus_hz: int, fast_channels: int = 3) -> None:
        i2c_budget.require_share(
            "INA3221", self.occupancy(bus_hz, fast_channels), i2c_budget.INA3221_BUS_SHARE, bus_hz
        )

    def as_dict(self, bus_hz: int | None = None, fast_channels: int = 3) -> dict[str, Any]:
        document: dict[str, Any] = {
            "read_hz": self.read_hz,
            "config_word": f"0x{self.config_word:04x}",
            "chip_cycle_ms": round(conversion_cycle_seconds(self.config_word) * 1000, 3),
        }
        if bus_hz is not None:
            document["bus_clock_hz"] = bus_hz
            document["bus_occupancy_estimate"] = round(self.occupancy(bus_hz, fast_channels), 3)
        return document

    @classmethod
    def from_mapping(cls, raw: object) -> "PowerRateSettings":
        if not isinstance(raw, dict):
            raise TypeError("settings must be a JSON object")
        unknown = set(raw) - {"read_hz"}
        if unknown:
            raise ValueError(f"unknown setting(s): {', '.join(sorted(unknown))}")
        return cls(read_hz=raw.get("read_hz", DEFAULT_READ_HZ))  # type: ignore[arg-type]


def load_power_rate(path: Path) -> PowerRateSettings:
    try:
        return PowerRateSettings.from_mapping(json.loads(path.read_text(encoding="utf-8")))
    except FileNotFoundError:
        return PowerRateSettings()


def save_power_rate(path: Path, settings: PowerRateSettings) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
        handle.write(json.dumps({"read_hz": settings.read_hz}) + "\n")
        handle.flush()
        os.fsync(handle.fileno())
    temporary.replace(path)


@dataclass(frozen=True)
class ChannelConfig:
    id: str
    label: str
    invert: bool
    fast: bool = True  # read every cycle above 20 Hz; a slow channel is refreshed at 20 Hz and held


@dataclass(frozen=True)
class PowerConfig:
    bus: int
    address: int
    shunt_ohm: float
    channels: tuple[ChannelConfig, ChannelConfig, ChannelConfig]

    @property
    def fast_count(self) -> int:
        return sum(channel.fast for channel in self.channels)


def load_power_config(path: Path | None = None) -> PowerConfig:
    path = path or Path(os.environ.get(CONFIG_ENV) or Path(__file__).resolve().parents[3] / CONFIG_RELATIVE_PATH)
    raw = json.loads(path.read_text(encoding="utf-8"))
    address = int(str(raw["address"]), 0)
    shunt_ohm = float(raw["shunt_ohm"])
    channels = tuple(
        ChannelConfig(str(c["id"]), str(c["label"]), c.get("invert") is True, c.get("fast") is not False)
        for c in raw["channels"]
    )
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


class _Message(ctypes.Structure):
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("length", ctypes.c_uint16),
        ("buffer", ctypes.POINTER(ctypes.c_uint8)),
    ]


class _Transfer(ctypes.Structure):
    _fields_ = [("messages", ctypes.POINTER(_Message)), ("count", ctypes.c_uint32)]


class Ina3221:
    """Register access over /dev/i2c-N; registers are big-endian, so no SMBus byte swap is applied.

    Every access is one I2C_RDWR transfer, so the register pointer and its data cannot be
    separated by another transaction on the shared bus, and no per-descriptor slave address is
    needed (a plain write(2) without I2C_SLAVE would go to address 0 and be NACKed). The bcm2835
    controller accepts at most one write followed by one read per transfer, so a cycle that needs
    several registers costs one transfer each.
    """

    def __init__(self, bus: int, address: int) -> None:
        self._address = address
        self._libc = ctypes.CDLL(None, use_errno=True)
        self._fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR | os.O_CLOEXEC)

    def _transfer(self, messages: Any) -> None:
        request = _Transfer(messages, len(messages))
        if self._libc.ioctl(self._fd, I2C_RDWR, ctypes.byref(request)) != len(messages):
            error = ctypes.get_errno()
            raise OSError(error, os.strerror(error) if error else "short INA3221 transfer")

    def configure(self, word: int = CONFIG_AVG16) -> None:
        payload = (ctypes.c_uint8 * 3)(REG_CONFIG, word >> 8, word & 0xFF)
        self._transfer((_Message * 1)(_Message(self._address, 0, 3, payload)))

    def read_register(self, register: int) -> int:
        pointer = (ctypes.c_uint8 * 1)(register)
        data = (ctypes.c_uint8 * 2)()
        self._transfer((_Message * 2)(
            _Message(self._address, 0, 1, pointer),
            _Message(self._address, I2C_M_RD, 2, data),
        ))
        return int.from_bytes(bytes(data), "big", signed=True)

    def close(self) -> None:
        os.close(self._fd)


class PowerMonitor:
    def __init__(
        self,
        config: PowerConfig,
        *,
        device_factory: Callable[[int, int], Any] = Ina3221,
        clock: Callable[[], float] = time.monotonic,
        interval: float | None = None,
        settings: PowerRateSettings | None = None,
        settings_path: Path | None = None,
        bus_hz: int | None = None,
    ) -> None:
        self._config = config
        self._device_factory = device_factory
        self._clock = clock
        self._interval_override = interval  # tests drive the loop faster than any real rate
        self._settings = settings or PowerRateSettings()
        self._settings_path = settings_path
        self._bus_hz = bus_hz or i2c_budget.read_bus_clock_hz()
        self._lock = threading.Lock()
        self._sample: tuple[float, list[int], list[int]] | None = None
        self._error: str | None = "no sample yet"
        self._pending_word: int | None = None
        self._history: collections.deque[tuple[float, int, int, int]] = collections.deque(maxlen=HISTORY_SAMPLES)
        self._intervals: collections.deque[float] = collections.deque(maxlen=HISTORY_SAMPLES)
        self.source_id = uuid.uuid4().hex  # a new process means new monotonic times; clients must reload
        self._tiers = TieredHistory(
            [f"{channel.id}.{signal}" for channel in config.channels for signal in HISTORY_SIGNALS],
            fine_rows=HISTORY_FINE_ROWS,
        )
        self._scales = [SHUNT_LSB_V / config.shunt_ohm * (-1 if channel.invert else 1) for channel in config.channels]
        self._rate_epoch = 0
        self._history_errors = 0
        self._last_settings_change = -MIN_SETTINGS_INTERVAL_SECONDS
        self._cycles = 0
        self._repeats = 0
        self._missed = 0
        self._late = 0
        self._read_seconds = 0.0
        self._started_at: float | None = None
        self._stop = threading.Event()
        self._first_result = threading.Event()  # set by the first sample or the first failure
        self._thread = threading.Thread(target=self._run, name="power-monitor", daemon=True)

    @property
    def settings(self) -> PowerRateSettings:
        return self._settings

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2)

    def wait_first_sample(self, timeout: float) -> None:
        """Let a consumer that must not act blind (the fan) wait for the first reading or the first failure."""
        self._first_result.wait(timeout)

    def update_settings(self, payload: object) -> dict[str, Any]:
        """Validate, persist and apply a new read rate without restarting the sampler."""
        new = PowerRateSettings.from_mapping(payload)
        new.validate_for_bus(self._bus_hz, self._config.fast_count)
        with self._lock:
            changed = new != self._settings
            wait = self._last_settings_change + MIN_SETTINGS_INTERVAL_SECONDS - self._clock()
            if changed and wait > 0:
                raise PermissionError(f"read rate was just changed; wait {wait:.1f} s")
            if self._settings_path is not None:
                save_power_rate(self._settings_path, new)
            self._settings = new
            if changed:
                self._pending_word = new.config_word
                self._reset_statistics()
                self._rate_epoch += 1
                self._last_settings_change = self._clock()
        if changed:
            LOGGER.info("power monitor read rate changed to %s Hz", new.read_hz)
        return self.settings_view()

    def settings_view(self) -> dict[str, Any]:
        return {
            **self._settings.as_dict(self._bus_hz, self._config.fast_count),
            "fast_channels": [channel.id for channel in self._config.channels if channel.fast],
            "supported_read_hz": sorted(RATE_PROFILES),
        }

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

    def _readings(self, shunt_raw: list[int], bus_raw: list[int]) -> list[dict[str, Any]]:
        return [
            {"id": channel.id, "label": channel.label,
             **channel_reading(shunt, bus, self._config.shunt_ohm, channel.invert)}
            for channel, shunt, bus in zip(self._config.channels, shunt_raw, bus_raw)
        ]

    def _reset_statistics(self) -> None:
        self._intervals.clear()
        self._cycles = self._repeats = self._missed = self._late = 0
        self._read_seconds = 0.0
        self._started_at = None

    def _period(self) -> float:
        return self._interval_override if self._interval_override is not None else self._settings.period_seconds

    def _run(self) -> None:
        device = None
        bus_raw: list[int] = []
        shunts: list[int] = [0, 0, 0]
        next_slow_at = 0.0
        previous_shunts: list[int] | None = None
        previous_at: float | None = None
        next_tick = self._clock()
        while True:
            try:
                if device is None:
                    device = self._device_factory(self._config.bus, self._config.address)
                    device.configure(self._settings.config_word)
                    bus_raw, next_slow_at, previous_shunts, previous_at = [], 0.0, None, None
                with self._lock:
                    word, self._pending_word = self._pending_word, None
                if word is not None:
                    device.configure(word)
                started = self._clock()
                # At or below the slow rate every register is read every cycle.
                slow_due = not bus_raw or started >= next_slow_at or self._period() >= 1.0 / BUS_REFRESH_HZ
                shunts = list(shunts)
                for index, register in enumerate(REG_SHUNT):
                    if self._config.channels[index].fast or slow_due:
                        shunts[index] = device.read_register(register)
                if slow_due:
                    bus_raw = [device.read_register(register) for register in REG_BUS]
                    next_slow_at = started + 1.0 / BUS_REFRESH_HZ
                finished = self._clock()
                with self._lock:
                    self._sample, self._error = (finished, shunts, list(bus_raw)), None
                    self._history.append((finished, *(value >> 3 for value in shunts)))
                    if self._started_at is None:
                        self._started_at = finished
                    self._cycles += 1
                    self._read_seconds += finished - started
                    if previous_shunts is not None and shunts == previous_shunts:
                        self._repeats += 1
                    if previous_at is not None:
                        self._intervals.append(finished - previous_at)
                previous_shunts, previous_at = shunts, finished
                self._record(finished, shunts, bus_raw)
            except OSError as exc:
                with self._lock:
                    self._error = f"INA3221 0x{self._config.address:02x} on i2c-{self._config.bus}: {exc}"
                if device is not None:
                    device.close()
                    device = None
                self._first_result.set()
                if self._stop.wait(max(self._period(), ERROR_RETRY_SECONDS)):
                    break
                next_tick = self._clock()
                continue
            self._first_result.set()
            next_tick += self._period()
            delay = next_tick - self._clock()
            if delay > 0:
                if self._stop.wait(delay):
                    break
            else:
                # Behind schedule (typically waiting out an IMU FIFO burst on the shared bus): keep the
                # schedule and catch up with back-to-back reads; only a long stall re-anchors it.
                with self._lock:
                    if -delay > CATCH_UP_PERIODS * self._period():
                        self._missed += 1
                        next_tick = self._clock()
                    else:
                        self._late += 1
                if self._stop.is_set():
                    break
        if device is not None:
            device.close()

    def _record(self, moment: float, shunts: list[int], bus_raw: list[int]) -> None:
        """Feed the chart history. A failure here is counted and never stops the sampler or the fan control."""
        try:
            row: list[float] = []
            for scale, shunt, bus in zip(self._scales, shunts, bus_raw):
                amps = (shunt >> 3) * scale
                volts = (bus >> 3) * BUS_LSB_V
                row += (amps, volts, volts * amps)
            self._tiers.append(moment, row)
        except Exception:  # noqa: BLE001 - history is best effort
            self._history_errors += 1

    def history(self, *, window: float, max_points: int, since: float | None, signal: str) -> dict[str, Any]:
        """Per-channel mean/min/max of `signal` over the window, newest data at the end.

        `since` is a cursor: pass back the previous reply's `cursor` to receive only newer rows.
        `volts` and `watts` use the most recent bus-voltage reading (it refreshes at 20 Hz), so a
        fast-moving watts curve is current times a held voltage: an estimate, not a measurement.
        """
        if signal not in HISTORY_SIGNALS:
            raise ValueError(f"signal must be one of {list(HISTORY_SIGNALS)}")
        if not 1 <= max_points <= MAX_HISTORY_POINTS:
            raise ValueError(f"max_points must be 1..{MAX_HISTORY_POINTS}")
        if since is not None and not math.isfinite(since):
            raise ValueError("since must be a finite time")
        if not 0 < window <= HISTORY_WINDOW_SECONDS:
            raise ValueError(f"window must be 0..{HISTORY_WINDOW_SECONDS:g} seconds")
        ids = [channel.id for channel in self._config.channels]
        read = self._tiers.read(window=window, max_points=max_points, since=since,
                                columns=[f"{channel}.{signal}" for channel in ids])
        times = read["t"]
        return {
            "source_id": self.source_id,
            "server_monotonic": self._clock(),
            "signal": signal,
            "channels": ids,
            "read_hz": self._settings.read_hz,
            "rate_epoch": self._rate_epoch,
            "tier": read["tier"],
            "cursor": read["last_t"] if read["last_t"] is not None else since,
            "t": times,
            "series": {
                channel: {key: read[key][f"{channel}.{signal}"] for key in ("mean", "min", "max")}
                for channel in ids
            },
        }

    def sampling_view(self) -> dict[str, Any]:
        with self._lock:
            intervals = sorted(self._intervals)
            cycles, repeats, missed, late = self._cycles, self._repeats, self._missed, self._late
            read_seconds, started_at = self._read_seconds, self._started_at
            last = self._sample[0] if self._sample else None
        view: dict[str, Any] = {
            "target_hz": self._settings.read_hz,
            "cycles": cycles,
            "missed_deadlines": missed,
            "late_cycles": late,
            "repeat_fraction": round(repeats / cycles, 4) if cycles else None,
            "mean_read_ms": round(1000 * read_seconds / cycles, 3) if cycles else None,
            "history_errors": self._history_errors,
        }
        if len(intervals) >= 2 and last is not None and started_at is not None and last > started_at:
            view["achieved_hz"] = round((cycles - 1) / (last - started_at), 2)
            view["interval_ms_p50"] = round(1000 * intervals[len(intervals) // 2], 3)
            view["interval_ms_p99"] = round(1000 * intervals[int(len(intervals) * 0.99)], 3)
            view["interval_ms_max"] = round(1000 * intervals[-1], 3)
        return view

    def recent_samples(self, count: int) -> dict[str, Any]:
        """The newest shunt-current counts (all channels) with their read-completion times."""
        if not 1 <= count <= MAX_SAMPLES_REQUEST:
            raise ValueError(f"count must be 1..{MAX_SAMPLES_REQUEST}")
        with self._lock:
            rows = list(self._history)[-count:]
        amps_per_count = SHUNT_LSB_V / self._config.shunt_ohm
        signs = [-1 if channel.invert else 1 for channel in self._config.channels]
        return {
            "channels": [channel.id for channel in self._config.channels],
            "amps_per_count": amps_per_count,
            "invert": signs,
            "time_monotonic": [row[0] for row in rows],
            "shunt_counts": [list(row[1:]) for row in rows],
        }

    def status(self) -> dict[str, Any]:
        with self._lock:
            sample, error = self._sample, self._error
        age = None if sample is None else round(self._clock() - sample[0], 3)
        fresh = sample is not None and age is not None and age <= STALE_AFTER_SECONDS and error is None
        channels = self._readings(sample[1], sample[2]) if fresh and sample is not None else []
        return {
            "available": fresh,
            "error": None if fresh else (error or "stale sample"),
            "age_seconds": age,
            "address": f"0x{self._config.address:02x}",
            "shunt_ohm": self._config.shunt_ohm,
            "channels": channels,
            "total_watts": round(sum(c["watts"] for c in channels), 3) if channels else None,
            "feedback": "INA3221 register read-back; not a calibrated instrument",
            "rate": self.settings_view(),
            "sampling": self.sampling_view(),
        }
