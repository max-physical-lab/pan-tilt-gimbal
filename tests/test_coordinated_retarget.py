from __future__ import annotations

import pytest

from gimbalctl.motion.coordinated_retarget import CoordinatedRetargetPlanner
from gimbalctl.motion.coordinated_retarget import _unit_interval_roots
from gimbalctl.motion.value_types import AxisLimits


def axis_limits() -> AxisLimits:
    return AxisLimits(
        max_velocity_dps=30.0,
        max_acceleration_dps2=40.0,
        max_jerk_dps3=120.0,
        minimum_angle_deg=-60.0,
        maximum_angle_deg=60.0,
    )


def _position_derivative(values: list[float], index: int, step: float, order: int) -> float:
    if order == 1:
        return (
            values[index - 2]
            - 8.0 * values[index - 1]
            + 8.0 * values[index + 1]
            - values[index + 2]
        ) / (12.0 * step)
    if order == 2:
        return (
            -values[index - 2]
            + 16.0 * values[index - 1]
            - 30.0 * values[index]
            + 16.0 * values[index + 1]
            - values[index + 2]
        ) / (12.0 * step**2)
    if order == 3:
        return (
            -values[index - 2]
            + 2.0 * values[index - 1]
            - 2.0 * values[index + 1]
            + values[index + 2]
        ) / (2.0 * step**3)
    raise ValueError("only velocity, acceleration, and jerk are supported")


def test_extrema_root_isolator_finds_simple_repeated_and_endpoint_roots() -> None:
    coefficients = (1.0,)
    expected = (0.0, 0.25, 0.25, 0.5, 0.9, 1.0)
    for root in expected:
        product = [0.0] * (len(coefficients) + 1)
        for index, coefficient in enumerate(coefficients):
            product[index] -= root * coefficient
            product[index + 1] += coefficient
        coefficients = tuple(product)

    roots = _unit_interval_roots(coefficients)

    assert roots == pytest.approx((0.0, 0.25, 0.5, 0.9, 1.0), abs=1e-9)


def test_coordinated_retarget_matches_full_initial_state_and_stops_both_axes() -> None:
    initial = {
        1: (5.0, 4.0, 2.0, 8.0),
        2: (-3.0, -2.0, 1.0, -5.0),
    }
    planner = CoordinatedRetargetPlanner(
        {1: axis_limits(), 2: axis_limits()},
        initial,
        {1: 25.0, 2: 15.0},
    )

    assert planner.sample(0.0) == initial
    assert planner.duration_seconds > 0.0
    assert planner.sample(planner.duration_seconds) == {
        1: (25.0, 0.0, 0.0, 0.0),
        2: (15.0, 0.0, 0.0, 0.0),
    }
    assert planner.snapshot()["duration_policy"] == "shortest_feasible_shared_time_from_current_state"


def test_coordinated_retarget_is_one_shared_clock_and_respects_axis_envelopes() -> None:
    limits = {
        1: axis_limits(),
        2: AxisLimits(
            max_velocity_dps=18.0,
            max_acceleration_dps2=25.0,
            max_jerk_dps3=90.0,
            minimum_angle_deg=-20.0,
            maximum_angle_deg=20.0,
        ),
    }
    planner = CoordinatedRetargetPlanner(
        limits,
        {1: (0.0, 8.0, 3.0, 10.0), 2: (0.0, -4.0, 0.0, -8.0)},
        {1: 30.0, 2: -15.0},
    )

    assert planner.duration_seconds > 0.0
    assert planner.sample(planner.duration_seconds / 2.0)[1][0] > 0.0
    assert planner.sample(planner.duration_seconds / 2.0)[2][0] < 0.0
    sample_count = 2000
    step = planner.duration_seconds / sample_count
    positions = {axis: [] for axis in limits}
    for index in range(sample_count + 1):
        sample = planner.sample(step * index)
        for axis, state in sample.items():
            positions[axis].append(state[0])
            axis_limit = limits[axis]
            assert axis_limit.minimum_angle_deg <= state[0] <= axis_limit.maximum_angle_deg
    for axis, values in positions.items():
        axis_limit = limits[axis]
        for index in range(2, sample_count - 1):
            assert abs(_position_derivative(values, index, step, 1)) <= axis_limit.max_velocity_dps * 1.002
            assert abs(_position_derivative(values, index, step, 2)) <= axis_limit.max_acceleration_dps2 * 1.002
            assert abs(_position_derivative(values, index, step, 3)) <= axis_limit.max_jerk_dps3 * 1.02


def test_coordinated_retarget_rejects_start_or_target_outside_soft_limits() -> None:
    limits = {1: axis_limits(), 2: axis_limits()}

    with pytest.raises(ValueError, match="outside the configured soft limits"):
        CoordinatedRetargetPlanner(
            limits,
            {1: (61.0, 0.0, 0.0, 0.0), 2: (0.0, 0.0, 0.0, 0.0)},
            {1: 0.0, 2: 1.0},
        )

    with pytest.raises(ValueError, match="outside the configured soft limits"):
        CoordinatedRetargetPlanner(
            limits,
            {1: (0.0, 0.0, 0.0, 0.0), 2: (0.0, 0.0, 0.0, 0.0)},
            {1: 61.0, 2: 1.0},
        )
