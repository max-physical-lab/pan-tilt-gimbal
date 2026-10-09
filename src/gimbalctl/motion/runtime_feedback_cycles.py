"""Per-axis feedback cycle tracking and sequence validation."""

from __future__ import annotations

from typing import Any

from gimbalctl.motion.feedback_cycle import MotionFeedbackCycle


class PlannedMotionFeedbackCycleMixin:
    """Mixin for managing per-axis feedback cycle sequences."""

    def next_feedback_cycle_id(self, node_id: int) -> int:
        """Allocate a monotonic per-axis identifier for one owner read attempt."""

        self._axis(node_id)
        with self._lock:
            self._feedback_cycle_sequence[node_id] += 1
            return self._feedback_cycle_sequence[node_id]

    def record_feedback_cycle(self, cycle: MotionFeedbackCycle) -> None:
        """Append one immutable owner read cycle, including partial failures."""

        if not isinstance(cycle, MotionFeedbackCycle):
            raise TypeError("cycle must be MotionFeedbackCycle")
        self._axis(cycle.node_id)
        with self._lock:
            if cycle.read_cycle_id != self._feedback_cycle_sequence[cycle.node_id]:
                raise ValueError("read cycle ID must be the latest allocated ID for its axis")
            rows = self._feedback_cycles[cycle.node_id]
            if rows and cycle.read_cycle_id <= rows[-1].read_cycle_id:
                raise ValueError("read cycle IDs must increase within each axis")
            rows.append(cycle)

    def feedback_cycle_snapshot(
        self,
        node_id: int,
        *,
        after_read_cycle_id: int = 0,
        limit: int = 2048,
    ) -> dict[str, Any]:
        """Return bounded immutable 0x31/0x32 cycle evidence for one axis."""

        self._axis(node_id)
        if isinstance(after_read_cycle_id, bool) or not isinstance(after_read_cycle_id, int) or after_read_cycle_id < 0:
            raise ValueError("after_read_cycle_id must be a non-negative integer")
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 8192:
            raise ValueError("limit must be an integer from 1 to 8192")
        with self._lock:
            rows = tuple(self._feedback_cycles[node_id])
            first_available = rows[0].read_cycle_id if rows else self._feedback_cycle_sequence[node_id] + 1
            selected = tuple(row for row in rows if row.read_cycle_id > after_read_cycle_id)[:limit]
            return {
                "node_id": node_id,
                "first_available_read_cycle_id": first_available,
                "latest_read_cycle_id": self._feedback_cycle_sequence[node_id],
                "dropped_cycles": max(0, first_available - 1),
                "cycles": [row.as_dict() for row in selected],
                "sample_source": "single monolithic CAN owner; fresh SERVO42D 0x31 and 0x32 transactions",
            }
