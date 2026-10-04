"""Typed application boundary for one Phase 1 candidate on the existing CAN owner."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping, Protocol, Sequence

from .encoder_feedback import EncoderAxisSampleWindow
from .phase1_study_encoder_capture import EncoderSampleWindowSource


JsonMapping = Mapping[str, object]


@dataclass(frozen=True, slots=True)
class CandidateOwnerBinding:
    """Stable identity and configured feedback sources for one existing owner."""

    instance_id: str
    encoder_sources_by_axis: Mapping[int, str]


class Phase1CandidateControlPort(Protocol):
    """Candidate-only operations; implementations must reuse the active CAN owner."""

    def reserve_candidate(self, session_id: str) -> None: ...

    def abandon_candidate_reservation(self, session_id: str) -> None: ...

    def pin_owner(self, session_id: str) -> CandidateOwnerBinding: ...

    def owner_is_current(self, owner_instance_id: str) -> bool: ...

    def encoder_feedback_source(
        self, owner_instance_id: str
    ) -> EncoderSampleWindowSource | None: ...

    def encoder_samples_since_sequences(
        self, owner_instance_id: str, after_sequence_by_axis: Mapping[int, int]
    ) -> Sequence[EncoderAxisSampleWindow]: ...

    def capture_position_reference(
        self,
        axis: int,
        *,
        minimum_angle_deg: float | None,
        maximum_angle_deg: float | None,
    ) -> JsonMapping: ...

    def motion_snapshot(self) -> JsonMapping: ...

    def has_active_motion(self) -> bool: ...

    def has_reference(self, axis: int) -> bool: ...

    def axis_state(self, axis: int) -> str: ...

    def start_path(
        self,
        session_id: str,
        owner_instance_id: str,
        waypoints: list[dict[int, float]],
        *,
        t_ref_seconds: float,
        update_rate_hz: int,
    ) -> JsonMapping: ...

    def request_stop(self, axis: int) -> JsonMapping: ...

    def release_position_reference(self, axis: int) -> JsonMapping: ...

    def set_can_enabled(self, axis: int, enabled: bool) -> JsonMapping: ...

    def can_enable_confirmed(self, axis: int, enabled: bool) -> bool: ...

    def release_candidate_lease_if_safe(
        self, session_id: str, *, cleanup_confirmed: bool
    ) -> bool: ...

    def runtime_identity(self) -> JsonMapping | None: ...

    def f5_trace(self, axis: int, *, after_sequence: int = 0, limit: int | None = None) -> JsonMapping: ...

    def encoder_trace(
        self, axis: int, *, after_sequence: int = 0, limit: int | None = None
    ) -> JsonMapping: ...

    def speed_trace(self, axis: int, *, after_sequence: int = 0, limit: int | None = None) -> JsonMapping: ...

    def feedback_cycles(
        self, axis: int, *, after_read_cycle_id: int = 0, limit: int | None = None
    ) -> JsonMapping: ...
