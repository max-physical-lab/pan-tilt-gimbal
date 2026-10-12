"""Hardware-independent LSM6DS3 FIFO logic: rate settings, timestamp reconstruction, reduction.

The sensor writes accelerometer/gyro sets to its 8 kB FIFO at the output data rate; the
observer drains it in short batches instead of polling every sample. Because a batch is read
long after its samples were produced, per-sample times are reconstructed from the running
sample count and a clock model rather than taken from the read time. The module has no I2C,
filesystem-owner or network dependency beyond the small settings file helpers.
"""

from __future__ import annotations

import json
import os
import struct
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

from gimbalctl.hardware import i2c_budget
from gimbalctl.hardware.imu import GYRO_DPS_PER_LSB, ImuSample

# CTRL1_XL / CTRL2_G ODR_x[3:0] code and FIFO_CTRL5 ODR_FIFO[3:0] share one table on the LSM6DS3.
ODR_CODES: dict[int, int] = {52: 0x3, 104: 0x4, 208: 0x5, 416: 0x6, 833: 0x7, 1660: 0x8}
ODR_NOMINAL_HZ: dict[int, float] = {
    52: 52.0833,
    104: 104.1667,
    208: 208.3333,
    416: 416.6667,
    833: 833.3333,
    1660: 1666.6667,
}
# Measured on the gimbal's part: the sensor clock runs this much above the datasheet nominal.
ODR_CLOCK_RATIO = 1.0133
# FIFO mode runs the accelerometer at +-8 g (CTRL1_XL FS_XL = 0b11). At +-2 g the 100-400 Hz vibration of the
# fans at full speed clips the gravity axis (peaks beyond 2 g), which shifts the averaged value by ~0.3 g and
# reads as IMU activity; the part's low-ODR polling mode filters that before the converter and is unaffected.
FIFO_ACCEL_FS_BITS = 0x0C
FIFO_ACCEL_G_PER_LSB = 0.000244
POLL_ODR_HZ = 52  # the legacy data-ready polling mode; every faster rate uses the FIFO
DEFAULT_STREAM_HZ = 52
STREAM_HZ_CHOICES = (52, 104, 208, 416)  # delivery rates operators may select; never below 52
# Every ODR is the 1666.67 Hz base divided by a power of two, so ODR/stream is an exact integer that
# is read from this table rather than from the rounded nominal frequencies.
RATE_STEPS: dict[int, int] = {52: 1, 104: 2, 208: 4, 416: 8, 833: 16, 1660: 32}
STREAM_SETTINGS_FILE = "stream-settings.json"
SET_WORDS = 6
SET_BYTES = 12
MIN_BATCH_MS = 2
MAX_BATCH_MS = 20
DEFAULT_BATCH_MS = 5
RAW_RECORD_HEADER = struct.Struct("<dHHf")  # first-set time, set count, flags, set period
RAW_FLAG_GAP_BEFORE = 0x0001
FIFO_CAPACITY_SETS = 682  # 4096 words of 8 kB FIFO
OFFSET_SLEW_PER_SET = 0.0005  # fraction of a set period the clock offset may move per set


@dataclass(frozen=True)
class ImuRateSettings:
    odr_hz: int = POLL_ODR_HZ
    batch_ms: int = DEFAULT_BATCH_MS
    stream_hz: int = DEFAULT_STREAM_HZ

    def __post_init__(self) -> None:
        if self.odr_hz not in ODR_CODES:
            raise ValueError(f"odr_hz must be one of {sorted(ODR_CODES)}")
        if isinstance(self.batch_ms, bool) or not isinstance(self.batch_ms, int):
            raise ValueError("batch_ms must be an integer")
        if not MIN_BATCH_MS <= self.batch_ms <= MAX_BATCH_MS:
            raise ValueError(f"batch_ms must be {MIN_BATCH_MS}..{MAX_BATCH_MS}")
        if isinstance(self.stream_hz, bool) or not isinstance(self.stream_hz, int):
            raise ValueError("stream_hz must be an integer")
        if self.stream_hz not in STREAM_HZ_CHOICES:
            raise ValueError(f"stream_hz must be one of {list(STREAM_HZ_CHOICES)}")
        if self.stream_hz > self.odr_hz:
            raise ValueError(f"stream_hz {self.stream_hz} cannot exceed odr_hz {self.odr_hz}; lower stream_hz too")

    @property
    def mode(self) -> str:
        return "poll" if self.odr_hz == POLL_ODR_HZ else "fifo"

    @property
    def odr_code(self) -> int:
        return ODR_CODES[self.odr_hz]

    @property
    def decimation(self) -> int:
        """Sets averaged into one stream sample (1 when the sensor already runs at the stream rate)."""
        return RATE_STEPS[self.odr_hz] // RATE_STEPS[self.stream_hz]

    @property
    def effective_hz(self) -> float:
        return ODR_NOMINAL_HZ[self.odr_hz] * ODR_CLOCK_RATIO

    @property
    def stream_effective_hz(self) -> float:
        """Measured delivery rate: the sensor clock runs slightly above its nominal ODR."""
        return self.effective_hz / self.decimation

    def occupancy(self, bus_hz: int) -> float:
        if self.mode == "poll":
            return i2c_budget.imu_poll_occupancy(self.odr_hz, bus_hz)
        return i2c_budget.imu_fifo_occupancy(self.effective_hz, self.batch_ms, bus_hz)

    def validate_for_bus(self, bus_hz: int) -> None:
        if bus_hz > i2c_budget.LSM6DS3_MAX_BUS_HZ:
            raise ValueError("the LSM6DS3 supports at most a 400 kHz I2C clock")
        i2c_budget.require_share("IMU", self.occupancy(bus_hz), i2c_budget.IMU_BUS_SHARE, bus_hz)

    def as_dict(self) -> dict[str, object]:
        return {
            "odr_hz": self.odr_hz,
            "batch_ms": self.batch_ms,
            "mode": self.mode,
            "stream_hz": self.stream_hz,
            "stream_decimation": self.decimation,
            "expected_odr_hz": round(self.effective_hz, 2),
            "expected_stream_hz": round(self.stream_effective_hz, 2),
        }

    @classmethod
    def from_mapping(cls, raw: object, *, base: "ImuRateSettings | None" = None) -> "ImuRateSettings":
        if not isinstance(raw, dict):
            raise ValueError("settings must be a JSON object")
        unknown = set(raw) - {"odr_hz", "batch_ms", "stream_hz"}
        if unknown:
            raise ValueError(f"unknown setting(s): {', '.join(sorted(unknown))}")
        base = base or cls()
        odr = raw.get("odr_hz", base.odr_hz)
        if isinstance(odr, bool) or not isinstance(odr, int):
            raise ValueError("odr_hz must be an integer")
        return cls(
            odr_hz=odr,
            batch_ms=raw.get("batch_ms", base.batch_ms),
            stream_hz=raw.get("stream_hz", base.stream_hz),
        )


def load_rate_settings(
    path: Path,
    default: ImuRateSettings | None = None,
    *,
    stream_path: Path | None = None,
) -> ImuRateSettings:
    """Persisted settings, or the default when none were ever saved. A corrupt rate file is an error.

    The sensor rate lives in `path` (the two keys older releases read, tolerated here if extra keys
    appear) and the delivery rate in `stream_path`, a file older releases never open, so rolling back
    to a release without `stream_hz` returns to 52 Hz instead of crash-looping on an unknown key. The
    delivery rate is a safe lower-rate preference, so an unreadable or inconsistent stream file falls
    back to the default rather than keeping the observer from starting.
    """
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        base = default or ImuRateSettings()
    else:
        raw = json.loads(text)
        if not isinstance(raw, dict):
            raise ValueError("settings must be a JSON object")
        base = ImuRateSettings.from_mapping({key: raw[key] for key in ("odr_hz", "batch_ms") if key in raw})
    if stream_path is None:
        return base
    try:
        stored = json.loads(stream_path.read_text(encoding="utf-8"))
        return ImuRateSettings.from_mapping({"stream_hz": stored["stream_hz"]}, base=base)
    except (OSError, ValueError, KeyError, TypeError):
        return ImuRateSettings.from_mapping({"stream_hz": DEFAULT_STREAM_HZ}, base=base)


def _write_json_atomic(path: Path, document: dict[str, object]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
        handle.write(json.dumps(document) + "\n")
        handle.flush()
        os.fsync(handle.fileno())
    temporary.replace(path)


def save_rate_settings(path: Path, settings: ImuRateSettings, *, stream_path: Path | None = None) -> None:
    """Persist both files; a crash between them is safe because an inconsistent pair loads as 52 Hz."""
    if stream_path is not None and settings.stream_hz != DEFAULT_STREAM_HZ:
        _write_json_atomic(stream_path, {"stream_hz": settings.stream_hz})
    _write_json_atomic(path, {"odr_hz": settings.odr_hz, "batch_ms": settings.batch_ms})
    if stream_path is not None and settings.stream_hz == DEFAULT_STREAM_HZ:
        stream_path.unlink(missing_ok=True)


def decode_fifo_sets(block: bytes) -> list[tuple[int, int, int, int, int, int]]:
    """Whole gyro-then-accelerometer sets (little-endian int16 words) from a FIFO read."""
    if len(block) % SET_BYTES:
        raise ValueError(f"FIFO block of {len(block)} bytes is not a whole number of sets")
    return list(struct.iter_unpack("<6h", block))


class FifoClock:
    """Reconstruct per-sample times from a running count and batch read-completion times.

    A sample cannot be read before it exists, so for every batch k the last sample's time is at
    most the read-completion time r_k. With period T estimated from the long-run slope of r_k
    against the count N_k, the offset is the lower envelope `min(r_k - N_k*T)`: the batch that
    was read soonest after production anchors the line and scheduler jitter only ever moves
    reads later. Absolute times therefore lag the physical event by roughly the transfer
    latency (a few ms); relative timing between samples is accurate to the clock model.
    """

    def __init__(self, nominal_hz: float, *, window_seconds: float = 4.0) -> None:
        self._prior_period = 1.0 / (nominal_hz * ODR_CLOCK_RATIO)
        self._period = self._prior_period
        self._window = window_seconds
        self._points: deque[tuple[int, float]] = deque()
        self._count = 0
        self._last_time: float | None = None
        self._newest: float | None = None  # reconstructed time of the most recent set

    @property
    def period(self) -> float:
        return self._period

    @property
    def measured_hz(self) -> float:
        return 1.0 / self._period

    def reset(self) -> None:
        self._points.clear()
        self._count = 0
        self._last_time = None
        self._newest = None
        self._period = self._prior_period

    def stamp(self, read_done: float, new_sets: int) -> list[float]:
        if new_sets <= 0:
            return []
        first_index = self._count + 1
        self._count += new_sets
        self._points.append((self._count, read_done))
        while len(self._points) > 2 and read_done - self._points[0][1] > self._window:
            self._points.popleft()
        first_count, first_read = self._points[0]
        span = read_done - first_read
        if span >= 1.0 and self._count > first_count:
            estimate = span / (self._count - first_count)
            # Reject an estimate that disagrees with the prior by more than the part's tolerance.
            if abs(estimate / self._prior_period - 1.0) < 0.05:
                self._period = estimate
        # Time of the newest set implied by the lower envelope of all reads in the window.
        target = min(read - count * self._period for count, read in self._points) + self._count * self._period
        if self._newest is None:
            newest = target
        else:
            # Follow the envelope slowly so a lucky low-latency read cannot bunch timestamps.
            predicted = self._newest + new_sets * self._period
            limit = OFFSET_SLEW_PER_SET * self._period * new_sets
            newest = predicted + max(-limit, min(limit, target - predicted))
        # Causality: a set cannot be newer than the read that returned it. A start-up backlog or a
        # long stall can leave the slewed line ahead of the reads; clamp instead of reporting the future.
        newest = min(newest, read_done)
        self._newest = newest
        times: list[float] = []
        floor = self._last_time
        for index in range(first_index, self._count + 1):
            value = newest - (self._count - index) * self._period
            if floor is not None and value <= floor:
                value = floor + 0.01 * self._period
            times.append(value)
            floor = value
        self._last_time = floor
        return times


class TriangleReducer:
    """Decimate by `factor` with a triangular window two blocks long (two cascaded boxcars).

    A plain boxcar has only a 13 dB first sidelobe, so strong vibration (the fans at full speed put
    over 1 g near 200 Hz on the sensor) aliases into the stream; the triangular window has roughly
    twice the stopband attenuation in dB at the same passband width. Every output is a weighted mean
    of the 2*factor-1 sets whose peak weight is the last set of a block, which is the time stamped on
    it, so it appears one output period after that time. The first block yields nothing.
    """

    def __init__(self, factor: int) -> None:
        if factor < 1:
            raise ValueError("factor must be positive")
        self._factor = factor
        self.reset()

    def reset(self) -> None:
        self._finishing = [0] * SET_WORDS  # output of the previous block: its ramp-up plus this block's ramp-down
        self._starting = [0] * SET_WORDS  # output of this block: its ramp-up so far
        self._position = 0
        self._blocks = 0
        self._peak_time = 0.0  # time of the last set of the previous block

    def push(
        self,
        sets: Sequence[Sequence[int]],
        times: Sequence[float],
        *,
        read_seconds: float = 0.0,
    ) -> list[ImuSample]:
        out: list[ImuSample] = []
        factor = self._factor
        for values, moment in zip(sets, times):
            position = self._position
            rise, fall = position + 1, factor - 1 - position
            finishing, starting = self._finishing, self._starting
            for axis in range(SET_WORDS):
                value = values[axis]
                starting[axis] += rise * value
                finishing[axis] += fall * value
            self._position = position + 1
            if self._position == factor:
                if self._blocks:
                    out.append(self._emit(self._peak_time, read_seconds))
                self._peak_time = moment
                self._finishing, self._starting = self._starting, [0] * SET_WORDS
                self._position = 0
                self._blocks += 1
        return out

    def _emit(self, moment: float, read_seconds: float) -> ImuSample:
        norm = self._factor * self._factor
        mean = [total / norm for total in self._finishing]
        raw = tuple(round(value) for value in mean)
        return ImuSample(
            monotonic=moment,
            gyro_dps=tuple(value * GYRO_DPS_PER_LSB for value in mean[:3]),
            accel_g=tuple(value * FIFO_ACCEL_G_PER_LSB for value in mean[3:]),
            gyro_monotonic=moment,
            accel_monotonic=moment,
            i2c_read_seconds=read_seconds,
            gyro_raw=raw[:3],
            accel_raw=raw[3:],
        )


def read_raw_capture(path: Path) -> tuple[list[float], list[tuple[int, int, int, int, int, int]], int]:
    """Full-rate sets and their reconstructed times from a raw capture file, plus its gap count."""
    data = path.read_bytes()
    times: list[float] = []
    sets: list[tuple[int, int, int, int, int, int]] = []
    gaps = 0
    offset = 0
    while offset < len(data):
        if offset + RAW_RECORD_HEADER.size > len(data):
            raise ValueError("truncated raw capture header")
        first, count, flags, period = RAW_RECORD_HEADER.unpack_from(data, offset)
        offset += RAW_RECORD_HEADER.size
        body = data[offset:offset + count * SET_BYTES]
        if len(body) != count * SET_BYTES:
            raise ValueError("truncated raw capture record")
        offset += count * SET_BYTES
        gaps += 1 if flags & RAW_FLAG_GAP_BEFORE else 0
        times.extend(first + index * period for index in range(count))
        sets.extend(decode_fifo_sets(body))
    return times, sets, gaps


def sets_in(diff_words: int) -> int:
    """Whole sets available for a FIFO word count; a trailing partial set stays for the next read."""
    return diff_words // SET_WORDS


__all__ = [
    "TriangleReducer",
    "FifoClock",
    "ImuRateSettings",
    "DEFAULT_STREAM_HZ",
    "ODR_CODES",
    "RATE_STEPS",
    "STREAM_HZ_CHOICES",
    "STREAM_SETTINGS_FILE",
    "decode_fifo_sets",
    "load_rate_settings",
    "read_raw_capture",
    "save_rate_settings",
    "sets_in",
]
