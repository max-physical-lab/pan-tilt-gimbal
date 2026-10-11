from __future__ import annotations

import math

import pytest

from benchmark.port import BenchmarkError
from benchmark.sphere import Origin, to_actuator, to_sphere


def _unit(theta: float, phi: float) -> tuple[float, float, float]:
    t, p = math.radians(theta), math.radians(phi)
    return math.sin(t) * math.cos(p), math.sin(t) * math.sin(p), math.cos(t)


def test_cardinal_directions_follow_the_iso_convention() -> None:
    assert to_actuator(90.0, 0.0) == (0.0, 0.0)  # the start pose: horizontal, along +x
    assert to_actuator(0.0, 123.0)[1] == 90.0 and to_actuator(180.0, 0.0)[1] == -90.0  # zenith up, nadir down
    assert to_actuator(90.0, 90.0) == (90.0, 0.0)  # +y is a quarter turn of Pan
    assert to_actuator(60.0, 0.0)[1] == 30.0  # 30 degrees closer to +z is 30 degrees of elevation


@pytest.mark.parametrize("theta", [0.0, 1.0, 45.0, 90.0, 133.0, 180.0])
@pytest.mark.parametrize("phi", [0.0, 10.0, 90.0, 179.0, 180.0, 181.0, 270.0, 359.0, 360.0])
def test_every_direction_round_trips_through_the_actuators(theta: float, phi: float) -> None:
    pan, tilt = to_actuator(theta, phi)
    assert -180.0 <= pan < 180.0 and -90.0 <= tilt <= 90.0
    back = to_sphere(pan, tilt)
    assert all(math.isclose(a, b, abs_tol=1e-5) for a, b in zip(_unit(*back), _unit(theta, phi)))


def test_ranges_are_the_iso_ones_and_anything_outside_is_refused() -> None:
    to_actuator(0.0, 0.0), to_actuator(180.0, 360.0)
    for theta, phi in ((-0.1, 0.0), (180.1, 0.0), (90.0, -0.1), (90.0, 360.1)):
        with pytest.raises(BenchmarkError, match="outside"):
            to_actuator(theta, phi)


def test_pan_is_a_bounded_window_not_an_accumulating_angle() -> None:
    assert to_actuator(90.0, 359.0)[0] == -1.0 and to_actuator(90.0, 181.0)[0] == -179.0
    assert to_actuator(90.0, 180.0)[0] == -180.0  # the seam sits at phi = 180 for the default origin
    assert to_actuator(90.0, 20.0, Origin(90.0, 30.0))[0] == -10.0  # azimuth is measured from the captured pose
