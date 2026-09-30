"""Bounded in-memory history and replayable fan-out for panel telemetry.

The store owns no hardware handles and never writes history to disk. Recent IMU
samples remain raw; older values are reduced to one-second per-signal extrema.
"""

from __future__ import annotations

from collections import OrderedDict, deque
from datetime import datetime, timezone
import json
import math
import queue
import re
import threading
import uuid
from typing import Any


IMU_FIELDS = (
    "gyro_x_dps", "gyro_y_dps", "gyro_z_dps",
    "accel_x_g", "accel_y_g", "accel_z_g",
)
SYSTEM_FIELDS = ("temperature_c", "load_1m", "undervoltage_now", "throttled_now")
MAX_EVENTS = 512
MAX_GAPS = 2048
MAX_STREAM_EVENTS = 512
MAX_SUBSCRIBERS = 16
SUBSCRIBER_QUEUE_SIZE = 128
MAX_EVENT_DETAILS_BYTES = 8 * 1024
MAX_EVENT_DETAILS_PREVIEW_BYTES = 2 * 1024


def _finite_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except (OverflowError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _utc_text(timestamp_ms: int) -> str:
    return datetime.fromtimestamp(timestamp_ms / 1000, timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def _timestamp_ms(value: object) -> int | None:
    if isinstance(value, bool):
        return None
    number = _finite_number(value)
    if number is not None:
        timestamp_ms = round(number)
    elif isinstance(value, str):
        try:
            parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
            if parsed.tzinfo is None:
                return None
            timestamp_ms = round(parsed.timestamp() * 1000)
        except (OverflowError, OSError, ValueError):
            return None
    else:
        return None
    try:
        datetime.fromtimestamp(timestamp_ms / 1000, timezone.utc)
    except (OverflowError, OSError, ValueError):
        return None
    return timestamp_ms


def _bounded_event_details(value: object) -> dict[str, Any]:
    if not isinstance(value, dict):
        return {}
    try:
        encoded = json.dumps(value, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode("utf-8")
    except (TypeError, ValueError, RecursionError):
        return {"unavailable": "event details are not valid JSON"}
    if len(encoded) <= MAX_EVENT_DETAILS_BYTES:
        return json.loads(encoded)
    return {
        "truncated": True,
        "original_bytes": len(encoded),
        "preview": encoded[:MAX_EVENT_DETAILS_PREVIEW_BYTES].decode("utf-8", errors="replace"),
    }


class TelemetryHistory:
    """Thread-safe bounded history shared by every client of one panel server."""

    def __init__(
        self,
        *,
        raw_imu_seconds: int = 60,
        retention_seconds: int = 6 * 60 * 60,
        imu_rate_hz: int = 52,
        max_subscribers: int = MAX_SUBSCRIBERS,
        subscriber_queue_size: int = SUBSCRIBER_QUEUE_SIZE,
        session_id: str | None = None,
    ) -> None:
        if raw_imu_seconds < 1 or retention_seconds < raw_imu_seconds or imu_rate_hz < 1:
            raise ValueError("telemetry retention and sample-rate limits are invalid")
        if max_subscribers < 1 or subscriber_queue_size < 1:
            raise ValueError("telemetry stream limits must be positive")
        if session_id is not None and not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", session_id):
            raise ValueError("session_id must be URL-safe ASCII")
        self.raw_imu_seconds = raw_imu_seconds
        self.retention_seconds = retention_seconds
        self.raw_imu_capacity = raw_imu_seconds * imu_rate_hz + imu_rate_hz
        self.session_id = session_id or uuid.uuid4().hex
        self._lock = threading.RLock()
        self._raw_imu: deque[dict[str, Any]] = deque()
        self._imu_seconds: OrderedDict[int, dict[str, Any]] = OrderedDict()
        self._system: deque[dict[str, Any]] = deque(maxlen=max(1, retention_seconds // 5 + 2))
        self._events: deque[dict[str, Any]] = deque(maxlen=MAX_EVENTS)
        self._event_keys: set[tuple[object, ...]] = set()
        self._event_sequence_highwater: int | None = None
        self._gaps: deque[dict[str, Any]] = deque(maxlen=MAX_GAPS)
        self._stream_events: deque[dict[str, Any]] = deque(maxlen=MAX_STREAM_EVENTS)
        self._subscribers: set[queue.Queue[dict[str, Any]]] = set()
        self._max_subscribers = max_subscribers
        self._subscriber_queue_size = subscriber_queue_size
        self._cursor = 0
        self._latest_imu_source: str | None = None
        self._latest_imu_sequence: int | None = None
        self._latest_imu_timestamp_ms: int | None = None
        self._latest_timestamp_ms: int | None = None
        self._source_status: dict[str, dict[str, Any]] = {
            "imu": {"connected": False, "error": "not_started"},
            "system": {"connected": False, "error": "not_sampled"},
            "events": {"connected": False, "error": "not_sampled"},
        }
        self._dropped_imu_samples = 0
        self._out_of_order_imu_samples = 0

    def append_imu(self, payload: dict[str, Any]) -> bool:
        """Accept one validated observer SSE sample; return false if malformed."""
        source_id = payload.get("source_id")
        sequence = payload.get("sequence")
        timestamp_ms = _timestamp_ms(payload.get("timestamp_ms"))
        if not isinstance(source_id, str) or not source_id or len(source_id) > 128:
            return False
        if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 1 or timestamp_ms is None:
            return False
        gyro = payload.get("gyro_dps")
        accel = payload.get("accel_g")
        values: dict[str, float | None] = {}
        for prefix, vector in (("gyro", gyro), ("accel", accel)):
            if not isinstance(vector, list) or len(vector) != 3:
                vector = [None, None, None]
            for axis, value in zip(("x", "y", "z"), vector, strict=True):
                values[f"{prefix}_{axis}_{'dps' if prefix == 'gyro' else 'g'}"] = _finite_number(value)
        if not any(value is not None for value in values.values()):
            return False

        with self._lock:
            gap_reason = None
            if self._latest_imu_source is not None and source_id != self._latest_imu_source:
                gap_reason = "source_changed"
            elif self._latest_imu_sequence is not None and sequence != self._latest_imu_sequence + 1:
                gap_reason = "sequence_gap"
            reported_drop = payload.get("dropped_before")
            if isinstance(reported_drop, int) and not isinstance(reported_drop, bool):
                if reported_drop > self._dropped_imu_samples:
                    self._dropped_imu_samples = reported_drop
                    gap_reason = gap_reason or "subscriber_drop"
            if self._latest_imu_timestamp_ms is not None and timestamp_ms < self._latest_imu_timestamp_ms:
                self._out_of_order_imu_samples += 1
                self._record_gap_locked(timestamp_ms, "out_of_order_sample")
                return False
            if gap_reason:
                self._record_gap_locked(timestamp_ms, gap_reason)
            sample = {
                "timestamp_ms": timestamp_ms,
                "source_id": source_id,
                "sequence": sequence,
                "gap_before": bool(gap_reason),
                **values,
            }
            self._latest_imu_source = source_id
            self._latest_imu_sequence = sequence
            self._latest_imu_timestamp_ms = timestamp_ms
            self._advance_time_locked(timestamp_ms)
            self._raw_imu.append(sample)
            cutoff = timestamp_ms - self.raw_imu_seconds * 1000
            while self._raw_imu and (self._raw_imu[0]["timestamp_ms"] < cutoff or len(self._raw_imu) > self.raw_imu_capacity):
                self._archive_imu_locked(self._raw_imu.popleft())
            self._prune_locked(timestamp_ms)
            self._source_status["imu"] = {"connected": True, "error": None, "source_id": source_id,
                                           "sequence": sequence, "rate_hz": _finite_number(payload.get("gyro_rate_hz"))}
            self._publish_locked("imu", {"sample": sample})
        return True

    def append_system(self, received_at_ms: int, health: dict[str, Any] | None, *, age_seconds: object = None) -> None:
        age = _finite_number(age_seconds)
        valid = isinstance(health, dict) and age is not None and 0 <= age <= 15
        timestamp_ms = round(received_at_ms - age * 1000) if valid and age is not None else int(received_at_ms)
        system: dict[str, Any] = {}
        for field in SYSTEM_FIELDS:
            value = health.get(field) if valid and health is not None else None
            system[field] = value if isinstance(value, bool) else _finite_number(value)
        sample = {"timestamp_ms": timestamp_ms, "received_at_ms": int(received_at_ms),
                  "system": system, "source_age_seconds": age}
        with self._lock:
            was_connected = self._source_status["system"].get("connected") is True
            if not valid and was_connected:
                self._record_gap_locked(sample["timestamp_ms"], "system_stale_or_unavailable")
            self._advance_time_locked(sample["timestamp_ms"])
            self._system.append(sample)
            self._prune_locked(sample["timestamp_ms"])
            self._source_status["system"] = {"connected": bool(valid), "error": None if valid else "stale_or_unavailable",
                                              "age_seconds": age}
            self._publish_locked("system", {"sample": sample})

    def append_events(
        self,
        records: list[dict[str, Any]],
        *,
        event_sequence: object = None,
        observed_at_ms: int | None = None,
    ) -> int:
        accepted = 0
        reported_sequence = (event_sequence if isinstance(event_sequence, int)
                             and not isinstance(event_sequence, bool) and event_sequence >= 0 else None)
        observed_at = int(observed_at_ms if observed_at_ms is not None else datetime.now(timezone.utc).timestamp() * 1000)
        parsed_records = []
        for record in records:
            if not isinstance(record, dict):
                continue
            timestamp_ms = _timestamp_ms(record.get("timestamp"))
            sequence = record.get("sequence")
            if timestamp_ms is None or isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 1:
                continue
            parsed_records.append((sequence, timestamp_ms, record))
        parsed_records.sort(key=lambda item: item[0])

        with self._lock:
            highwater = self._event_sequence_highwater
            if highwater is None:
                # The first snapshot establishes this process's observable boundary;
                # do not claim events from before collection began were lost.
                highwater = parsed_records[0][0] - 1 if parsed_records else reported_sequence

            for sequence, timestamp_ms, record in parsed_records:
                if highwater is not None and sequence > highwater + 1:
                    self._record_event_gap_locked(timestamp_ms, highwater + 1, sequence - 1,
                                                  timestamp_kind="next_observed_event")
                highwater = max(highwater if highwater is not None else sequence, sequence)
                event_name = str(record.get("event", "unknown"))[:128]
                key = (sequence, timestamp_ms, event_name)
                if key in self._event_keys:
                    continue
                event = {
                    "timestamp_ms": timestamp_ms,
                    "timestamp_utc": _utc_text(timestamp_ms),
                    "sequence": sequence,
                    "event": event_name,
                    "source": str(record.get("source", "unknown"))[:128],
                    "reason": str(record.get("reason", ""))[:256],
                    "details": _bounded_event_details(record.get("details")),
                }
                self._events.append(event)
                self._event_keys.add(key)
                if len(self._event_keys) > MAX_EVENTS * 2:
                    retained = {(item["sequence"], item["timestamp_ms"], item["event"]) for item in self._events}
                    self._event_keys = retained
                self._advance_time_locked(timestamp_ms)
                self._publish_locked("event", {"event": event})
                accepted += 1
            if reported_sequence is not None:
                if highwater is not None and reported_sequence > highwater:
                    self._record_event_gap_locked(observed_at, highwater + 1, reported_sequence,
                                                  timestamp_kind="detected_at")
                highwater = max(highwater if highwater is not None else reported_sequence, reported_sequence)
            self._event_sequence_highwater = highwater
            self._source_status["events"] = {
                "connected": True,
                "error": None,
                "event_sequence": reported_sequence,
            }
            if self._latest_timestamp_ms is not None:
                self._prune_locked(self._latest_timestamp_ms)
        return accepted

    def set_source_status(self, source: str, *, connected: bool, error: str | None = None, **details: Any) -> None:
        if source not in self._source_status:
            raise ValueError(f"unknown telemetry source: {source}")
        with self._lock:
            self._source_status[source] = {
                **self._source_status[source], **details,
                "connected": bool(connected), "error": error,
            }

    def query(self, *, window_seconds: int = 60, limit: int = 900, now_ms: int | None = None) -> dict[str, Any]:
        if window_seconds < 1 or window_seconds > self.retention_seconds:
            raise ValueError("window_seconds is outside the retained range")
        if limit < 1 or limit > 4096:
            raise ValueError("limit must be between 1 and 4096")
        end_ms = int(datetime.now(timezone.utc).timestamp() * 1000) if now_ms is None else int(now_ms)
        start_ms = end_ms - window_seconds * 1000
        with self._lock:
            signal_points: dict[str, list[dict[str, Any]]] = {key: [] for key in (*IMU_FIELDS, *SYSTEM_FIELDS)}
            for sample in self._raw_imu:
                timestamp_ms = sample["timestamp_ms"]
                if not start_ms <= timestamp_ms <= end_ms:
                    continue
                for key in IMU_FIELDS:
                    value = sample.get(key)
                    if value is not None:
                        signal_points[key].append({"timestamp_ms": timestamp_ms, "value": value,
                                                  "gap_before": sample["gap_before"]})
            for second, bucket in self._imu_seconds.items():
                timestamp_ms = second * 1000
                if timestamp_ms < start_ms - 1000 or timestamp_ms > end_ms:
                    continue
                for key, extrema in bucket["signals"].items():
                    for extreme in ("minimum", "maximum"):
                        value = extrema.get(extreme)
                        if value is None:
                            continue
                        signal_points[key].append({"timestamp_ms": extrema[f"{extreme}_at_ms"],
                                                   "value": value, "extreme": extreme,
                                                   "gap_before": bool(bucket.get("gap_before"))})
            for sample in self._system:
                timestamp_ms = sample["timestamp_ms"]
                if not start_ms <= timestamp_ms <= end_ms:
                    continue
                for key in SYSTEM_FIELDS:
                    value = sample["system"].get(key)
                    if value is not None:
                        signal_points[key].append({"timestamp_ms": timestamp_ms, "value": value,
                                                   "gap_before": False})
            points = {key: _downsample(series, start_ms, end_ms, limit)
                      for key, series in signal_points.items()}
            events = [dict(event) for event in self._events if start_ms <= event["timestamp_ms"] <= end_ms]
            gaps = [dict(gap) for gap in self._gaps if start_ms <= gap["timestamp_ms"] <= end_ms]
            retained_start = self._retained_start_locked()
            cursor = self._cursor
            status = {name: dict(value) for name, value in self._source_status.items()}
            latest_timestamp = self._latest_timestamp_ms
            system_count = len(self._system)
            raw_count = len(self._raw_imu)
            summary_seconds = len(self._imu_seconds)
        return {
            "status": "ok",
            "session_id": self.session_id,
            "cursor": cursor,
            "generated_at": _utc_text(end_ms),
            "window": {"start_ms": start_ms, "end_ms": end_ms, "seconds": window_seconds},
            "retained": {"start_ms": retained_start, "end_ms": latest_timestamp,
                         "raw_imu_seconds": self.raw_imu_seconds, "retention_seconds": self.retention_seconds,
                         "raw_imu_samples": raw_count, "summary_seconds": summary_seconds,
                         "system_samples": system_count},
            "sources": status,
            "series": points,
            "events": events,
            "gaps": gaps,
        }

    def subscribe(self, after_cursor: int = 0) -> tuple[queue.Queue[dict[str, Any]], bool]:
        with self._lock:
            if len(self._subscribers) >= self._max_subscribers:
                raise RuntimeError("telemetry_subscriber_limit")
            missed = after_cursor > self._cursor or bool(
                self._stream_events and after_cursor < self._stream_events[0]["cursor"] - 1
            )
            subscriber: queue.Queue[dict[str, Any]] = queue.Queue(self._subscriber_queue_size)
            subscriber.dropped_events = 0  # type: ignore[attr-defined]
            if not missed:
                for event in self._stream_events:
                    if event["cursor"] > after_cursor:
                        if subscriber.full():
                            missed = True
                            break
                        subscriber.put_nowait(event)
            self._subscribers.add(subscriber)
            return subscriber, missed

    def unsubscribe(self, subscriber: queue.Queue[dict[str, Any]]) -> None:
        with self._lock:
            self._subscribers.discard(subscriber)

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {"session_id": self.session_id, "cursor": self._cursor,
                    "subscriber_count": len(self._subscribers), "sources": self._source_status.copy(),
                    "raw_imu_samples": len(self._raw_imu), "summary_seconds": len(self._imu_seconds)}

    def _publish_locked(self, kind: str, payload: dict[str, Any]) -> None:
        self._cursor += 1
        event = {"session_id": self.session_id, "cursor": self._cursor, "kind": kind, **payload}
        self._stream_events.append(event)
        for subscriber in tuple(self._subscribers):
            if subscriber.full():
                try:
                    subscriber.get_nowait()
                    subscriber.dropped_events = getattr(subscriber, "dropped_events", 0) + 1  # type: ignore[attr-defined]
                except queue.Empty:
                    pass
            try:
                subscriber.put_nowait(event)
            except queue.Full:
                subscriber.dropped_events = getattr(subscriber, "dropped_events", 0) + 1  # type: ignore[attr-defined]

    def _record_gap_locked(self, timestamp_ms: int, reason: str, **details: Any) -> None:
        gap = {"timestamp_ms": timestamp_ms, "timestamp_utc": _utc_text(timestamp_ms), "reason": reason, **details}
        self._gaps.append(gap)
        self._publish_locked("gap", {"gap": gap})

    def _record_event_gap_locked(
        self,
        timestamp_ms: int,
        first_missing: int,
        last_missing: int,
        *,
        timestamp_kind: str,
    ) -> None:
        if last_missing < first_missing:
            return
        self._record_gap_locked(
            timestamp_ms,
            "event_sequence_gap",
            source="events",
            from_sequence=first_missing,
            to_sequence=last_missing,
            timestamp_kind=timestamp_kind,
        )

    def _advance_time_locked(self, timestamp_ms: int) -> None:
        self._latest_timestamp_ms = timestamp_ms if self._latest_timestamp_ms is None else max(self._latest_timestamp_ms, timestamp_ms)

    def _archive_imu_locked(self, sample: dict[str, Any]) -> None:
        second = sample["timestamp_ms"] // 1000
        bucket = self._imu_seconds.setdefault(second, {"signals": {}, "gap_before": False})
        bucket["gap_before"] = bucket["gap_before"] or sample["gap_before"]
        for key in IMU_FIELDS:
            value = sample.get(key)
            if value is None:
                continue
            extrema = bucket["signals"].get(key)
            if extrema is None:
                bucket["signals"][key] = {"minimum": value, "minimum_at_ms": sample["timestamp_ms"],
                                          "maximum": value, "maximum_at_ms": sample["timestamp_ms"]}
            else:
                if value < extrema["minimum"]:
                    extrema["minimum"] = value
                    extrema["minimum_at_ms"] = sample["timestamp_ms"]
                if value > extrema["maximum"]:
                    extrema["maximum"] = value
                    extrema["maximum_at_ms"] = sample["timestamp_ms"]

    def _retained_start_locked(self) -> int | None:
        candidates = []
        if self._raw_imu:
            candidates.append(self._raw_imu[0]["timestamp_ms"])
        if self._imu_seconds:
            candidates.append(next(iter(self._imu_seconds)) * 1000)
        if self._system:
            candidates.append(self._system[0]["timestamp_ms"])
        if self._events:
            candidates.append(self._events[0]["timestamp_ms"])
        return min(candidates) if candidates else None

    def _prune_locked(self, latest_ms: int) -> None:
        cutoff_ms = latest_ms - self.retention_seconds * 1000
        while self._imu_seconds and next(iter(self._imu_seconds)) * 1000 < cutoff_ms:
            self._imu_seconds.popitem(last=False)
        while self._gaps and self._gaps[0]["timestamp_ms"] < cutoff_ms:
            self._gaps.popleft()
        self._event_keys = {(event["sequence"], event["timestamp_ms"], event["event"]) for event in self._events}


def _downsample(points: list[dict[str, Any]], start_ms: int, end_ms: int, limit: int) -> list[dict[str, Any]]:
    if len(points) <= limit * 2:
        return sorted(points, key=lambda item: item["timestamp_ms"])
    bins: dict[int, list[dict[str, Any]]] = {}
    span = max(1, end_ms - start_ms)
    for point in points:
        index = min(limit - 1, max(0, (point["timestamp_ms"] - start_ms) * limit // span))
        bins.setdefault(index, []).append(point)
    reduced: list[dict[str, Any]] = []
    for index in sorted(bins):
        values = bins[index]
        valid = [item for item in values if isinstance(item.get("value"), bool)
                 or _finite_number(item.get("value")) is not None]
        if not valid:
            continue
        low = min(valid, key=lambda item: int(item["value"]) if isinstance(item["value"], bool) else item["value"])
        high = max(valid, key=lambda item: int(item["value"]) if isinstance(item["value"], bool) else item["value"])
        chosen = [low] if low is high else sorted((low, high), key=lambda item: item["timestamp_ms"])
        for item in chosen:
            reduced.append({**item, "envelope": True})
        if any(item.get("gap_before") for item in values) and reduced:
            reduced[-len(chosen)]["gap_before"] = True
    return reduced
