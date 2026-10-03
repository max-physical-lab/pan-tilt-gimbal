from __future__ import annotations

import math

import pytest

from gimbalctl.phase1_study_search_policy import (
    RefinementStopReason,
    SampleResolutionStatus,
    assess_sample_resolution,
    binary_refinement_candidate,
    descending_t_ref_candidates,
    t_ref_sample_floor_seconds,
    t_ref_start_seconds,
)


def test_t_ref_start_uses_planner_minimum_only_as_scale_input() -> None:
    assert t_ref_start_seconds(planner_minimum_seconds=2.0, path_length_radians=math.pi) == 4.0
    with pytest.raises(ValueError, match="path_length_radians must be positive"):
        t_ref_start_seconds(planner_minimum_seconds=2.0, path_length_radians=0.0)


def test_candidate_sequence_includes_start_and_stops_at_ten_candidates() -> None:
    candidates = descending_t_ref_candidates(10.0)

    assert len(candidates) == 10
    assert candidates[0] == 10.0
    assert candidates[1] == pytest.approx(8.0)
    assert candidates[-1] == pytest.approx(10.0 * 0.8**9)


@pytest.mark.parametrize(
    ("passing", "failing", "used", "expected", "reason"),
    [
        (10.0, 8.0, 0, 9.0, RefinementStopReason.AVAILABLE),
        (10.0, 9.0, 0, None, RefinementStopReason.BRACKET_CLOSED),
        (10.0, 8.0, 4, None, RefinementStopReason.MAXIMUM_REFINEMENTS),
    ],
)
def test_refinement_respects_bisection_tolerance_and_limit(
    passing: float,
    failing: float,
    used: int,
    expected: float | None,
    reason: RefinementStopReason,
) -> None:
    result = binary_refinement_candidate(
        passing_t_ref_seconds=passing,
        failing_t_ref_seconds=failing,
        refinements_used=used,
    )

    assert result.next_t_ref_seconds == expected
    assert result.stop_reason is reason


def test_refinement_requires_real_failure_below_a_pass() -> None:
    with pytest.raises(ValueError, match="below the passing"):
        binary_refinement_candidate(
            passing_t_ref_seconds=8.0,
            failing_t_ref_seconds=8.0,
            refinements_used=0,
        )


def test_segment_sample_floor_uses_shortest_segment_requirement() -> None:
    floor = t_ref_sample_floor_seconds(
        path_length_radians=math.pi,
        update_rate_hz=100.0,
        segment_fractions=(0.8, 0.2),
    )

    assert floor == pytest.approx(0.25)
    assert assess_sample_resolution(t_ref_seconds=0.249, floor_seconds=floor, segment_count=2).status is (
        SampleResolutionStatus.BELOW_FLOOR
    )
    assert assess_sample_resolution(t_ref_seconds=floor, floor_seconds=floor, segment_count=2).status is (
        SampleResolutionStatus.NOT_ASSESSED
    )
    assert assess_sample_resolution(
        t_ref_seconds=floor,
        floor_seconds=floor,
        segment_count=2,
        successful_writes_per_segment=(5, 5),
    ).status is SampleResolutionStatus.AVAILABLE
    assert assess_sample_resolution(
        t_ref_seconds=floor,
        floor_seconds=floor,
        segment_count=2,
        successful_writes_per_segment=(6, 4),
    ).status is SampleResolutionStatus.INSUFFICIENT_WRITES
    with pytest.raises(ValueError, match="report every planner segment"):
        assess_sample_resolution(
            t_ref_seconds=floor,
            floor_seconds=floor,
            segment_count=2,
            successful_writes_per_segment=(5,),
        )


def test_empty_segment_list_and_nonpositive_scale_inputs_are_rejected() -> None:
    with pytest.raises(ValueError, match="must not be empty"):
        t_ref_sample_floor_seconds(
            path_length_radians=math.pi,
            update_rate_hz=100,
            segment_fractions=(),
        )
    with pytest.raises(ValueError, match=r"segment_fractions\[1\] must be positive"):
        t_ref_sample_floor_seconds(
            path_length_radians=math.pi,
            update_rate_hz=100,
            segment_fractions=(0.5, 0.0),
        )
    with pytest.raises(ValueError, match="normalized to a total of one"):
        t_ref_sample_floor_seconds(
            path_length_radians=math.pi,
            update_rate_hz=100,
            segment_fractions=(0.5, 0.6),
        )


def test_segment_fraction_sum_allows_only_float_normalization_roundoff() -> None:
    floor = t_ref_sample_floor_seconds(
        path_length_radians=math.pi,
        update_rate_hz=100,
        segment_fractions=(0.2, 0.3, 0.5000000000002),
    )

    assert floor > 0.0
