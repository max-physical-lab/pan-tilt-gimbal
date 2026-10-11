"""Bounded multi-resolution sample history shared by the IMU observer and the power monitor.

A sampler appends rows at up to a few kHz; the web charts want anything from the last second at full
rate to the last hour. Three tiers cover that without unbounded memory: the newest rows at the
sampling rate, a 10 Hz tier and a 1 Hz tier that keep each bucket's mean, minimum and maximum so a
spike survives zooming out. Aggregation happens while appending (a handful of float operations per
row); a read copies the slice it needs under the lock and reduces it outside, choosing the finest
tier that keeps the work near the requested point count so a chart poll cannot starve the sampler
thread of the interpreter lock. Times are float64 (monotonic seconds are ~1e5, where float32 is
only ~8 ms fine), values float32; a NaN value means "not measured in this row" and is skipped.
"""

from __future__ import annotations

import bisect
import math
import threading
from array import array
from typing import Sequence

NAN = float("nan")
READ_ROWS_PER_POINT = 4  # a read prefers a tier that needs at most this many source rows per returned point
MID_PERIOD_SECONDS = 0.1
COARSE_PERIOD_SECONDS = 1.0
MID_ROWS = 6_000  # ten minutes at 10 Hz
COARSE_ROWS = 3_600  # one hour at 1 Hz


class _Ring:
    """Fixed-capacity ring of equally long float columns, addressed in chronological order."""

    def __init__(self, capacity: int, width: int, time_code: str = "d", value_code: str = "f") -> None:
        codes = [time_code] + [value_code] * (width - 1)
        self.capacity = capacity
        self.columns = [array(code, bytes(array(code).itemsize * capacity)) for code in codes]
        self.head = 0
        self.size = 0

    def append(self, row: Sequence[float]) -> None:
        head = self.head
        for column, value in zip(self.columns, row):
            column[head] = value
        self.head = (head + 1) % self.capacity
        self.size = min(self.size + 1, self.capacity)

    def _physical(self, logical: int) -> int:
        return (self.head - self.size + logical) % self.capacity

    def time_at(self, logical: int) -> float:
        return self.columns[0][self._physical(logical)]

    def first_after(self, moment: float) -> int:
        """Logical index of the first row strictly newer than `moment`."""
        return bisect.bisect_right(range(self.size), moment, key=self.time_at)

    def copy_from(self, start: int) -> list[array]:
        count = self.size - start
        if count <= 0:
            return [array(column.typecode) for column in self.columns]
        first = self._physical(start)
        out = []
        for column in self.columns:
            if first + count <= self.capacity:
                out.append(column[first:first + count])
            else:
                out.append(column[first:] + column[:count - (self.capacity - first)])
        return out


class _Accumulator:
    """Running mean, minimum and maximum per column for the bucket being built."""

    def __init__(self, width: int) -> None:
        self.width = width
        self.reset()

    def reset(self) -> None:
        self.low = [math.inf] * self.width
        self.high = [-math.inf] * self.width
        self.total = [0.0] * self.width
        self.count = [0] * self.width
        self.time_sum = 0.0
        self.rows = 0

    def add(self, moment: float, values: Sequence[float]) -> None:
        self.time_sum += moment
        self.rows += 1
        low, high, total, count = self.low, self.high, self.total, self.count
        for index, value in enumerate(values):
            if value != value:  # NaN: this column was not measured in this row
                continue
            if value < low[index]:
                low[index] = value
            if value > high[index]:
                high[index] = value
            total[index] += value
            count[index] += 1

    def merge(self, moment: float, count: Sequence[int], mean: Sequence[float], low: Sequence[float],
              high: Sequence[float], rows: int) -> None:
        self.time_sum += moment * rows
        self.rows += rows
        for index in range(self.width):
            if not count[index]:
                continue
            self.low[index] = min(self.low[index], low[index])
            self.high[index] = max(self.high[index], high[index])
            self.total[index] += mean[index] * count[index]
            self.count[index] += count[index]

    def finish(self) -> tuple[float, int, list[float], list[float], list[float]]:
        mean = [self.total[i] / self.count[i] if self.count[i] else NAN for i in range(self.width)]
        low = [self.low[i] if self.count[i] else NAN for i in range(self.width)]
        high = [self.high[i] if self.count[i] else NAN for i in range(self.width)]
        return self.time_sum / self.rows, self.rows, mean, low, high


class TieredHistory:
    """Thread-safe history of `columns`, appended in time order."""

    def __init__(self, columns: Sequence[str], *, fine_rows: int, mid_rows: int = MID_ROWS,
                 coarse_rows: int = COARSE_ROWS) -> None:
        self.columns = tuple(columns)
        width = len(self.columns)
        self._lock = threading.Lock()
        self._fine = _Ring(fine_rows, 1 + width)
        # Aggregated rows: time, bucket row count, then mean/min/max for each column (count per column
        # is folded into the mean by treating an unmeasured column as NaN).
        self._mid = _Ring(mid_rows, 2 + 3 * width)
        self._coarse = _Ring(coarse_rows, 2 + 3 * width)
        self._mid_acc = _Accumulator(width)
        self._coarse_acc = _Accumulator(width)
        self._mid_bucket: int | None = None
        self._coarse_bucket: int | None = None
        self.appended = 0

    def append(self, moment: float, values: Sequence[float]) -> None:
        with self._lock:
            self._fine.append((moment, *values))
            self.appended += 1
            bucket = int(moment / MID_PERIOD_SECONDS)
            if self._mid_bucket is not None and bucket != self._mid_bucket:
                self._close_mid()
            self._mid_bucket = bucket
            self._mid_acc.add(moment, values)

    def _close_mid(self) -> None:
        moment, rows, mean, low, high = self._mid_acc.finish()
        counts = list(self._mid_acc.count)
        self._mid.append((moment, rows, *mean, *low, *high))
        coarse_bucket = int(moment / COARSE_PERIOD_SECONDS)
        if self._coarse_bucket is not None and coarse_bucket != self._coarse_bucket:
            self._close_coarse()
        self._coarse_bucket = coarse_bucket
        self._coarse_acc.merge(moment, counts, mean, low, high, rows)
        self._mid_acc.reset()

    def _close_coarse(self) -> None:
        moment, rows, mean, low, high = self._coarse_acc.finish()
        self._coarse.append((moment, rows, *mean, *low, *high))
        self._coarse_acc.reset()

    def latest_time(self) -> float | None:
        with self._lock:
            return self._fine.time_at(self._fine.size - 1) if self._fine.size else None

    def read(
        self,
        *,
        window: float,
        max_points: int,
        since: float | None = None,
        columns: Sequence[str] | None = None,
    ) -> dict[str, object]:
        """Rows from the last `window` seconds (and newer than `since`) reduced to `max_points` buckets.

        `columns` limits the reduction (and the payload) to the named columns.
        """
        wanted = tuple(columns) if columns is not None else self.columns
        unknown = set(wanted) - set(self.columns)
        if unknown:
            raise ValueError(f"unknown column(s): {', '.join(sorted(unknown))}")
        with self._lock:
            if not self._fine.size:
                return self._empty(wanted)
            newest = self._fine.time_at(self._fine.size - 1)
            floor = newest - window
            if since is not None:
                floor = max(floor, since)
            tier, source, start = self._choose(floor, max_points)
            rows = source.copy_from(start)
        return self._reduce(tier, rows, wanted, max_points)

    @staticmethod
    def _reaches(ring: _Ring, floor: float) -> bool:
        """True when the ring still holds everything newer than `floor` (it has not wrapped past it)."""
        return ring.size < ring.capacity or ring.time_at(0) <= floor

    def _choose(self, floor: float, max_points: int) -> tuple[str, _Ring, int]:
        """The finest tier that reaches back to `floor` and needs only a few rows per returned point."""
        budget = READ_ROWS_PER_POINT * max_points
        tiers = (("fine", self._fine), ("mid", self._mid), ("coarse", self._coarse))
        fallback: tuple[str, _Ring, int] | None = None
        for name, ring in tiers:
            if not ring.size:
                continue
            start = ring.first_after(floor)
            if not self._reaches(ring, floor):
                continue
            fallback = (name, ring, start)
            if ring.size - start <= budget:
                return fallback
        if fallback is not None:
            return fallback
        return "coarse", self._coarse, self._coarse.first_after(floor)

    @staticmethod
    def _empty(wanted: Sequence[str]) -> dict[str, object]:
        return {"tier": "fine", "t": [], "last_t": None, "mean": {c: [] for c in wanted},
                "min": {c: [] for c in wanted}, "max": {c: [] for c in wanted}, "rows": 0}

    def _reduce(self, tier: str, rows: list[array], wanted: Sequence[str], max_points: int) -> dict[str, object]:
        width = len(self.columns)
        index_of = {name: i for i, name in enumerate(self.columns)}
        times = rows[0]
        total = len(times)
        if tier == "fine":
            mean_cols = {name: rows[1 + index_of[name]] for name in wanted}
            low_cols, high_cols, weights = mean_cols, mean_cols, None
        else:
            weights = rows[1]
            mean_cols = {name: rows[2 + index_of[name]] for name in wanted}
            low_cols = {name: rows[2 + width + index_of[name]] for name in wanted}
            high_cols = {name: rows[2 + 2 * width + index_of[name]] for name in wanted}
        buckets = min(max_points, total)
        out_t: list[float] = []
        out = {key: {name: [] for name in wanted} for key in ("mean", "min", "max")}
        for bucket in range(buckets):
            lo, hi = bucket * total // buckets, (bucket + 1) * total // buckets
            out_t.append(round(sum(times[lo:hi]) / (hi - lo), 6))
            for name in wanted:
                means = [(v, 1.0 if weights is None else weights[lo + k]) for k, v in enumerate(mean_cols[name][lo:hi]) if v == v]
                lows = [v for v in low_cols[name][lo:hi] if v == v]
                highs = [v for v in high_cols[name][lo:hi] if v == v]
                weight = sum(w for _, w in means)
                out["mean"][name].append(round(sum(v * w for v, w in means) / weight, 5) if weight else None)
                out["min"][name].append(round(min(lows), 5) if lows else None)
                out["max"][name].append(round(max(highs), 5) if highs else None)
        # `last_t` is the exact time of the newest row used, so a client cursor never re-reads a row
        # that rounding made look newer than the rounded `t` it was shown.
        return {"tier": tier, "t": out_t, "rows": total, "last_t": times[-1] if total else None, **out}


__all__ = ["TieredHistory"]
