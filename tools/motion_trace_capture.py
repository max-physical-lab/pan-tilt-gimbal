"""Drain the CAN owner's bounded motion-feedback rings for one trial."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

from gimbalctl.motion_feedback_cycle import MotionFeedbackCycle, MotionReadbackCycleStatus
from gimbalctl.monolithic_can_owner_control import MonolithicCanOwnerControlPort


MAX_CAPTURE_ROWS_PER_STREAM = 100_000


@dataclass(frozen=True, slots=True)
class MotionTraceCursors:
    f5_sequence: int
    f5_dropped: int
    encoder_sequence: int
    cycle_id: int
    cycle_dropped: int
    encoder_trace_sequence: int
    speed_trace_sequence: int
    encoder_trace_dropped: int
    speed_trace_dropped: int


class MotionTraceCapture:
    """Copy owner/runtime rings before overwrite and retain gap evidence."""

    def __init__(self, control: MonolithicCanOwnerControlPort, owner_instance_id: str, axis: int) -> None:
        self.control = control
        self.owner_instance_id = owner_instance_id
        self.axis = axis
        self.cursors: MotionTraceCursors | None = None
        self.f5_after = 0
        self.encoder_trace_after = 0
        self.speed_trace_after = 0
        self.cycle_after = 0
        self.f5_rows: list[Mapping[str, Any]] = []
        self.encoder_trace_rows: list[Mapping[str, Any]] = []
        self.speed_trace_rows: list[Mapping[str, Any]] = []
        self.cycles: list[MotionFeedbackCycle] = []
        self.gap: str | None = None
        self.max_rows_per_stream = MAX_CAPTURE_ROWS_PER_STREAM

    def start(self, start_sequences: Mapping[int, int]) -> MotionTraceCursors:
        rows = self.control.encoder_samples_since_sequences(self.owner_instance_id, start_sequences)
        axis_window = next(window for window in rows if window.axis == self.axis)
        f5 = self.control.f5_trace(self.axis)
        encoder = self.control.encoder_trace(self.axis)
        speed = self.control.speed_trace(self.axis)
        cycles = self.control.feedback_cycles(self.axis)
        self.cursors = MotionTraceCursors(
            f5_sequence=int(f5["latest_sequence"]),
            f5_dropped=int(f5["dropped_samples"]),
            encoder_sequence=axis_window.latest_sequence,
            cycle_id=int(cycles["latest_read_cycle_id"]),
            cycle_dropped=int(cycles["dropped_cycles"]),
            encoder_trace_sequence=int(encoder["latest_sequence"]),
            speed_trace_sequence=int(speed["latest_sequence"]),
            encoder_trace_dropped=int(encoder["dropped_samples"]),
            speed_trace_dropped=int(speed["dropped_samples"]),
        )
        self.f5_after = self.cursors.f5_sequence
        self.encoder_trace_after = self.cursors.encoder_trace_sequence
        self.speed_trace_after = self.cursors.speed_trace_sequence
        self.cycle_after = self.cursors.cycle_id
        return self.cursors

    def assert_healthy(self) -> None:
        if self.cursors is None:
            raise RuntimeError("motion evidence capture has no ring cursors")
        self.drain()
        if self.gap is not None:
            raise RuntimeError(self.gap)
        current = (
            self.control.f5_trace(self.axis),
            self.control.feedback_cycles(self.axis),
            self.control.encoder_trace(self.axis),
            self.control.speed_trace(self.axis),
        )
        dropped = (
            ("F5", current[0]["dropped_samples"], self.cursors.f5_dropped),
            ("paired 0x31/0x32", current[1]["dropped_cycles"], self.cursors.cycle_dropped),
            ("encoder feedback", current[2]["dropped_samples"], self.cursors.encoder_trace_dropped),
            ("speed feedback", current[3]["dropped_samples"], self.cursors.speed_trace_dropped),
        )
        for label, actual, initial in dropped:
            if int(actual) > initial:
                raise RuntimeError(f"{label} ring overflowed during motion capture")

    def drain(self) -> None:
        if self.cursors is None:
            raise RuntimeError("motion evidence capture has no ring cursors")
        f5 = self.control.f5_trace(self.axis, after_sequence=self.f5_after, limit=2048)
        encoder = self.control.encoder_trace(
            self.axis, after_sequence=self.encoder_trace_after, limit=8192
        )
        speed = self.control.speed_trace(
            self.axis, after_sequence=self.speed_trace_after, limit=8192
        )
        cycles = self.control.feedback_cycles(
            self.axis, after_read_cycle_id=self.cycle_after, limit=8192
        )
        gaps: list[str] = []
        for label, snapshot, cursor, key in (
            ("F5", f5, self.f5_after, "samples"),
            ("encoder feedback", encoder, self.encoder_trace_after, "samples"),
            ("speed feedback", speed, self.speed_trace_after, "samples"),
            ("paired feedback", cycles, self.cycle_after, "cycles"),
        ):
            rows = snapshot[key]
            first_key = "first_available_sequence" if key == "samples" else "first_available_read_cycle_id"
            first = snapshot.get(first_key)
            if rows and first is not None and int(first) > cursor + 1:
                gaps.append(f"{label} bounded ring overwrote unread motion rows")
            sequence_key = "read_cycle_id" if key == "cycles" else "sequence"
            sequences = [int(row[sequence_key]) for row in rows]
            if sequences and (
                sequences[0] != cursor + 1
                or sequences != list(range(sequences[0], sequences[0] + len(sequences)))
            ):
                gaps.append(f"{label} motion evidence sequence has a gap")
        additions = (
            ("F5", self.f5_rows, f5["samples"]),
            ("encoder", self.encoder_trace_rows, encoder["samples"]),
            ("speed", self.speed_trace_rows, speed["samples"]),
            ("paired feedback", self.cycles, cycles["cycles"]),
        )
        for label, current, incoming in additions:
            if len(current) + len(incoming) > self.max_rows_per_stream:
                raise RuntimeError(
                    f"{label} motion capture exceeded the bounded "
                    f"{self.max_rows_per_stream}-row per-stream limit"
                )
        self.f5_rows.extend(f5["samples"])
        self.encoder_trace_rows.extend(encoder["samples"])
        self.speed_trace_rows.extend(speed["samples"])
        self.cycles.extend(_cycle_from_dict(row) for row in cycles["cycles"])
        if f5["samples"]:
            self.f5_after = int(f5["latest_sequence"])
        if encoder["samples"]:
            self.encoder_trace_after = int(encoder["latest_sequence"])
        if speed["samples"]:
            self.speed_trace_after = int(speed["latest_sequence"])
        if cycles["cycles"]:
            self.cycle_after = int(cycles["latest_read_cycle_id"])
        if gaps:
            self.gap = "; ".join(dict.fromkeys((*filter(None, (self.gap,)), *gaps)))


def _cycle_from_dict(row: Mapping[str, Any]) -> MotionFeedbackCycle:
    return MotionFeedbackCycle(
        node_id=int(row["node_id"]),
        read_cycle_id=int(row["read_cycle_id"]),
        owner_instance_id=str(row["owner_instance_id"]),
        status=MotionReadbackCycleStatus(row["status"]),
        cycle_started_monotonic_ns=int(row["cycle_started_monotonic_ns"]),
        encoder_request_started_monotonic_ns=row.get("encoder_request_started_monotonic_ns"),
        encoder_received_monotonic_ns=row.get("encoder_received_monotonic_ns"),
        coordinate_counts=row.get("coordinate_counts"),
        speed_request_started_monotonic_ns=row.get("speed_request_started_monotonic_ns"),
        speed_received_monotonic_ns=row.get("speed_received_monotonic_ns"),
        speed_rpm=row.get("speed_rpm"),
        error=row.get("error"),
    )
