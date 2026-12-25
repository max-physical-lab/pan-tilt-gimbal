from __future__ import annotations

from gimbalctl.motion.axis_position_state import AxisPositionState
from gimbalctl.motion.value_types import MotionReference
from gimbalctl.motion.position_feedback import SettleFeedbackResult
from gimbalctl.motion.runtime_model import MOTION_AXIS_PROFILES


def _ready_axis() -> AxisPositionState:
    state = AxisPositionState(
        MOTION_AXIS_PROFILES[1],
        limits=MOTION_AXIS_PROFILES[1].limits,
    )
    state.capture_reference(
        coordinate_counts=0,
        motor_subdivision=16,
        limits=MOTION_AXIS_PROFILES[1].limits,
        initial_velocity_dps=0.0,
        now=1.0,
    )
    return state


def test_capture_brake_advance_and_stop_are_axis_owned_transitions() -> None:
    state = _ready_axis()
    assert state.state == "ready"
    assert state.generation == 1
    assert state.reference_coordinate_counts == 0

    state.invalidate_command()
    state.start_stop_planner(initial_state=(0.0, 4.0, 0.0, 0.0), now=2.0)
    assert state.state == "stopping"
    assert state.generation == 2
    assert state.intent_sequence == 1
    stale_generation = state.generation

    reference = state.advance(0.01, now=2.01)
    assert reference is state.last_reference
    assert reference is not None
    assert reference.position_deg > 0.0

    state.start_single_axis_stop(now=2.02)
    assert state.state == "stopping"
    assert state.generation == stale_generation + 1
    assert state.intent_sequence == 2
    assert state.target_deg == reference.position_deg
    assert not state.is_current(stale_generation)
    assert state.is_current(state.generation)


def test_settle_feedback_and_endpoint_correction_own_state_and_generation() -> None:
    state = _ready_axis()
    state.state = "settling"
    state.target_deg = 0.5
    feedback = SettleFeedbackResult(
        relative_position_degrees=0.0,
        tracking_error_degrees=0.5,
        speed_degrees_per_second=0.0,
        encoder_position_stationary=True,
        tracking_samples=0,
        stationary_feedback_samples=3,
        tracking_tolerance_met=False,
        tracking_samples_sufficient=False,
    )
    state.update_settle_feedback(
        feedback,
        now=3.0,
        coordinated_path_active=False,
    )
    assert state.state == "settling"
    assert state.last_feedback_at == 3.0
    assert state.stationary_feedback_samples == 3

    previous_generation = state.generation
    corrected = state.start_endpoint_correction(
        coordinate_counts=0,
        speed_dps=0.0,
        error_degrees=0.5,
        now=3.0,
    )
    assert corrected
    assert state.state == "moving"
    assert state.generation == previous_generation + 1
    assert state.intent_sequence == 1
    assert state.endpoint_correction_count == 1
    assert state.endpoint_correction_attempts == 1
    assert state.endpoint_correction_last_error_degrees == 0.5


def test_zero_displacement_path_cancel_invalidates_hold_generation() -> None:
    state = _ready_axis()
    state.begin_coordinated_path(
        path_id="path",
        target_deg=0.0,
        moving=False,
        planned_profile={"kind": "test"},
        first_sample=(0.0, 0.0, 0.0, 0.0),
        duration_seconds=1.0,
    )
    path_generation = state.generation
    path_sequence = state.intent_sequence
    assert state.state == "settled"

    state.invalidate_coordinated_cancel(position_deg=0.0)
    assert state.state == "settling"
    assert state.generation == path_generation + 1
    assert state.intent_sequence == path_sequence + 1
    assert state.last_reference == MotionReference(
        position_deg=0.0,
        velocity_dps=0.0,
        acceleration_dps2=0.0,
        jerk_dps3=0.0,
        active_mode=state.last_reference.active_mode,
        target=0.0,
        intent_sequence=state.intent_sequence,
        intent_age_seconds=0.0,
        stale_transition=False,
        trajectory_duration_seconds=0.0,
        trajectory_remaining_seconds=0.0,
    )


def test_coordinator_settle_decision_and_release_lifecycle() -> None:
    state = _ready_axis()
    state.state = "settling"
    feedback = SettleFeedbackResult(
        relative_position_degrees=0.0,
        tracking_error_degrees=0.0,
        speed_degrees_per_second=0.0,
        encoder_position_stationary=True,
        tracking_samples=3,
        stationary_feedback_samples=3,
        tracking_tolerance_met=True,
        tracking_samples_sufficient=True,
    )
    state.update_settle_feedback(
        feedback,
        now=4.0,
        coordinated_path_active=True,
    )
    assert state.state == "settling"
    state.mark_coordinated_settled()
    assert state.state == "settled"

    previous_generation = state.generation
    state.release_reference()
    assert state.generation == previous_generation + 1
    assert state.state == "speed"
    assert state.reference_coordinate_counts is None
    assert state.planner is None
