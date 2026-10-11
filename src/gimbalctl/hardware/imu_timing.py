"""Window sizes, thresholds and gate bands derived from the IMU stream rate.

The observer's downstream pipeline used to hard-code 52 Hz in count-based constants (deque sizes,
edge windows, gap thresholds, release-gate bands). They are all functions of the operator-selected
`stream_hz`, so they live here as one derivation. Only the IMU observer imports this module; other
components read the rate from the observer's published status and apply their own time-based rules.
"""

from __future__ import annotations

from dataclasses import dataclass

from gimbalctl.hardware.imu_fifo import ODR_CLOCK_RATIO, ODR_NOMINAL_HZ, STREAM_HZ_CHOICES

REFERENCE_STREAM_HZ = 52  # the rate every count-based constant below was tuned at
RATE_WINDOW_SECONDS = 2.0  # observed-rate and 1 s summary deque headroom
BASELINE_DEQUE_SECONDS = 10.0  # twice BASELINE_WINDOW_SECONDS so a closed window never starves the span test
EDGE_SECONDS = 40 / REFERENCE_STREAM_HZ  # gravity start/end averaging span of the stationary-baseline test
CAPTURE_FLUSH_SECONDS = 1.0
GAP_FACTOR = 1.5  # a sample interval beyond this many periods counts as missed samples
GATE_TOLERANCE = 0.15
REFERENCE_BAND_HZ = (45.0, 58.0)  # the release gates' historical 52 Hz acceptance band, kept exactly
MIN_PROBE_SAMPLES = 20
RECENT_RAW_SAMPLES = 104  # journal event payload size; deliberately independent of the stream rate


@dataclass(frozen=True)
class StreamTiming:
    """Everything that scales with the stream rate, from the integer setting."""

    stream_hz: int

    def __post_init__(self) -> None:
        if self.stream_hz not in STREAM_HZ_CHOICES:
            raise ValueError(f"stream_hz must be one of {list(STREAM_HZ_CHOICES)}")

    @property
    def effective_hz(self) -> float:
        return ODR_NOMINAL_HZ[self.stream_hz] * ODR_CLOCK_RATIO

    @property
    def period_seconds(self) -> float:
        return 1.0 / self.effective_hz

    @property
    def gap_seconds(self) -> float:
        return GAP_FACTOR * self.period_seconds

    @property
    def rate_window_samples(self) -> int:
        return round(RATE_WINDOW_SECONDS * self.stream_hz)

    @property
    def summary_window_samples(self) -> int:
        return self.rate_window_samples

    @property
    def baseline_window_samples(self) -> int:
        return round(BASELINE_DEQUE_SECONDS * self.stream_hz)

    @property
    def edge_samples(self) -> int:
        return round(EDGE_SECONDS * self.stream_hz)

    @property
    def capture_flush_samples(self) -> int:
        return round(CAPTURE_FLUSH_SECONDS * self.stream_hz)

    @property
    def probe_samples(self) -> int:
        """Samples a release probe should read: the historical 20 at 52 Hz, a full second otherwise."""
        return MIN_PROBE_SAMPLES if self.stream_hz == REFERENCE_STREAM_HZ else self.stream_hz

    @property
    def gate_gap_seconds(self) -> float:
        """Largest tolerated sample gap; the 52 Hz value is the gates' historical 1.5 / 52."""
        return GAP_FACTOR / REFERENCE_STREAM_HZ if self.stream_hz == REFERENCE_STREAM_HZ else self.gap_seconds

    @property
    def gate_band_hz(self) -> tuple[float, float]:
        if self.stream_hz == REFERENCE_STREAM_HZ:
            return REFERENCE_BAND_HZ
        return (self.effective_hz * (1.0 - GATE_TOLERANCE), self.effective_hz * (1.0 + GATE_TOLERANCE))

    def as_dict(self) -> dict[str, object]:
        low, high = self.gate_band_hz
        return {
            "stream_hz": self.stream_hz,
            "gate_band_hz": [round(low, 2), round(high, 2)],
            "gap_seconds": round(self.gap_seconds, 6),
        }


__all__ = ["RECENT_RAW_SAMPLES", "REFERENCE_STREAM_HZ", "StreamTiming"]
