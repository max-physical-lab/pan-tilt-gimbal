from __future__ import annotations

import pytest

from gimbalctl.motion_axis_profiles import build_motion_axis_profiles
from gimbalctl.phase1_study_coordinator_contracts import (
    MotionCandidateCompleted,
    Phase1StudyPlan,
    RateTrialCompleted,
)
from gimbalctl.phase1_study_path import (
    CapturedEncoderReference,
    PanTiltWaypoint,
    Phase1StudyPath,
    TorqueReleaseCanaryAcknowledgement,
)


def acknowledgement() -> TorqueReleaseCanaryAcknowledgement:
    return TorqueReleaseCanaryAcknowledgement(
        "TORQUE_RELEASE_CANARY_OK",
        "2026-10-04T12:00:00Z",
    )


def test_round_trip_is_reference_forward_reverse_reference() -> None:
    path = Phase1StudyPath(
        (PanTiltWaypoint(-20, 45), PanTiltWaypoint(15, 90)),
        acknowledgement(),
    )

    assert path.round_trip_waypoints == (
        PanTiltWaypoint(0, 0),
        PanTiltWaypoint(-20, 45),
        PanTiltWaypoint(15, 90),
        PanTiltWaypoint(-20, 45),
        PanTiltWaypoint(0, 0),
    )
    assert all(
        current != previous
        for previous, current in zip(path.round_trip_waypoints, path.round_trip_waypoints[1:])
    )


def test_path_is_deeply_immutable_and_requires_one_to_twelve_waypoints() -> None:
    mutable = [PanTiltWaypoint(0, 1)]
    with pytest.raises(ValueError, match="immutable tuple"):
        Phase1StudyPath(mutable, acknowledgement())
    with pytest.raises(ValueError, match="1 to 12"):
        Phase1StudyPath((), acknowledgement())
    with pytest.raises(ValueError, match="1 to 12"):
        Phase1StudyPath(tuple(PanTiltWaypoint(0, i) for i in range(13)), acknowledgement())
    with pytest.raises(ValueError, match="duplicate consecutive"):
        Phase1StudyPath((PanTiltWaypoint(0, 0),), acknowledgement())
    with pytest.raises(ValueError, match="duplicate consecutive"):
        Phase1StudyPath((PanTiltWaypoint(0, 1), PanTiltWaypoint(0, 1)), acknowledgement())


def test_canary_is_required_and_must_be_explicitly_acknowledged() -> None:
    with pytest.raises(TypeError):
        Phase1StudyPath((PanTiltWaypoint(0, 0),))
    with pytest.raises(ValueError, match="exactly TORQUE_RELEASE_CANARY_OK"):
        TorqueReleaseCanaryAcknowledgement("yes", "2026-10-04T12:00:00+00:00")
    with pytest.raises(ValueError, match="timezone-aware"):
        TorqueReleaseCanaryAcknowledgement("TORQUE_RELEASE_CANARY_OK", "2026-10-04T12:00:00")
    with pytest.raises(ValueError, match="must use UTC"):
        TorqueReleaseCanaryAcknowledgement("TORQUE_RELEASE_CANARY_OK", "2026-10-04T12:00:00-04:00")
    with pytest.raises(TypeError):
        Phase1StudyPlan(1.0, 1.0, (1.0,))
    with pytest.raises(ValueError, match="actual 0x31 reference"):
        RateTrialCompleted((), None, None, None)
    with pytest.raises(ValueError, match="actual 0x31 reference"):
        MotionCandidateCompleted(None, None, None)


@pytest.mark.parametrize("pan", [-60.01, 60.01])
def test_pan_path_is_limited_to_sixty_degrees(pan: float) -> None:
    with pytest.raises(ValueError, match="within ±60 degrees"):
        PanTiltWaypoint(pan, 0)


def test_tilt_is_limited_by_captured_f5_field_not_an_arbitrary_degree_window() -> None:
    profiles = build_motion_axis_profiles({})
    path = Phase1StudyPath((PanTiltWaypoint(0, 180),), acknowledgement())
    center = CapturedEncoderReference(0, 0, 1.0, "2026-10-04T12:00:00+00:00")

    # A full half-turn is permitted when its actual F5 target is representable.
    coordinates = path.validate_f5_targets(center, profiles)
    assert len(coordinates) == len(path.round_trip_waypoints)
    assert coordinates[1][1] == profiles[2].target_coordinate(0, 180)

    # Tilt has no fixed degree cap, but the captured signed-24-bit margin is exact.
    edge_reference = CapturedEncoderReference(0, (1 << 23) - 1, 1.0, "2026-10-04T12:00:00+00:00")
    with pytest.raises(ValueError, match="signed-24-bit F5"):
        path.validate_f5_targets(edge_reference, profiles)


def test_f5_validation_rejects_mismatched_or_untyped_axis_profiles() -> None:
    profiles = build_motion_axis_profiles({})
    path = Phase1StudyPath((PanTiltWaypoint(0, 20),), acknowledgement())
    reference = CapturedEncoderReference(0, 0, 1.0, "2026-10-04T12:00:00+00:00")

    with pytest.raises(ValueError, match="axis 1 must have matching node_id"):
        path.validate_f5_targets(reference, {1: profiles[2], 2: profiles[1]})
    with pytest.raises(TypeError, match="axis 1 must be a MotionAxisProfile"):
        path.validate_f5_targets(reference, {1: object(), 2: profiles[2]})


def test_each_request_retains_the_same_immutable_session_path() -> None:
    path = Phase1StudyPath((PanTiltWaypoint(-10, 25),), acknowledgement())
    plan = Phase1StudyPlan(2.0, 0.5, (0.5, 0.5), path)
    assert plan.path is path
    assert path.round_trip_waypoints[0] == path.round_trip_waypoints[-1]


def test_planner_path_metrics_accept_axis_without_captured_range() -> None:
    """Tilt reports no position range until its reference is captured."""

    from gimbalctl.operator_motion_path import planner_path_metrics

    def axis(minimum, maximum):
        return {
            "max_velocity_degrees_per_second": 15.0,
            "max_acceleration_degrees_per_second_squared": 20.0,
            "max_jerk_degrees_per_second_cubed": 80.0,
            "position_range_degrees": {"minimum": minimum, "maximum": maximum},
        }

    snapshot = {"axes": {"1": axis(-90.0, 90.0), "2": axis(None, None)}}
    metrics = planner_path_metrics(snapshot, [{1: 20.0, 2: 10.0}, {1: 0.0, 2: 0.0}])
    assert metrics.minimum_duration_seconds > 0

    half_range = {"axes": {"1": axis(-90.0, 90.0), "2": axis(None, 5.0)}}
    try:
        planner_path_metrics(half_range, [{1: 20.0, 2: 10.0}])
    except ValueError as error:
        assert "invalid" in str(error)
    else:
        raise AssertionError("a half-specified range must stay invalid")
