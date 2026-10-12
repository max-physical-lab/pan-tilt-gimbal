"""Continuous stimulus paths: smooth curves over the sphere, flown as one path with no stop between the waypoints.

A curve is a list of directions (theta, phi) in the ISO spherical coordinates of sphere.py, converted to Pan/Tilt
relative to the captured pose and joined by the control runtime's own planner like the random points are. Only the
geometry is chosen here; how fast it is flown is ``--t-ref`` alone.

  spiral    both axes at steady rates: 300 degrees of azimuth while climbing 50 degrees of elevation
  figure8   a closed 1:2 Lissajous loop through the start direction: continuous curvature and a self-crossing
  wander    a band-limited wander (a few sinusoids with random phases), seeded for repeatability
"""

from __future__ import annotations

import math

import numpy as np

from benchmark.points import MAX_POINTS, Point
from benchmark.port import BenchmarkError
from benchmark.sphere import PAN_WINDOW_DEG, TILT_WINDOW_DEG, Origin, to_actuator

WAYPOINTS = 32  # the planner takes MAX_POINTS (64); the Pi plans about 0.7 s per waypoint (15 points: 9.3 s, 20: 14.7 s) against a 60 s start timeout
CURVES = ("spiral", "figure8", "wander")


def _spiral() -> tuple[np.ndarray, np.ndarray]:
    u = np.linspace(0.0, 1.0, WAYPOINTS)
    return 90.0 - 50.0 * u, -150.0 + 300.0 * u


def _figure8() -> tuple[np.ndarray, np.ndarray]:
    s = np.linspace(0.0, 2.0 * math.pi, WAYPOINTS + 1)
    return 90.0 + 25.0 * np.sin(2.0 * s), 70.0 * np.sin(s)


def _wander(seed: int) -> tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    s = np.linspace(0.0, 1.0, WAYPOINTS)

    def band() -> np.ndarray:
        return sum(rng.uniform(0.3, 1.0) * np.sin(2.0 * math.pi * k * s + rng.uniform(0.0, 2.0 * math.pi)) for k in (0.7, 1.3, 2.1))

    theta, phi = band(), band()
    return 90.0 + 35.0 * theta / np.abs(theta).max(), 100.0 * phi / np.abs(phi).max()


def curve_points(name: str, seed: int = 1, origin: Origin = Origin()) -> list[Point]:
    """The waypoints of curve ``name`` (consecutive duplicates removed), refused when they leave the Pan/Tilt windows or cross the Pan seam."""
    if name == "spiral":
        theta, phi = _spiral()
    elif name == "figure8":
        theta, phi = _figure8()
    elif name == "wander":
        theta, phi = _wander(seed)
    else:
        raise BenchmarkError(f"unknown curve {name!r} ({' | '.join(CURVES)})")
    points: list[Point] = []
    here, previous_phi = (0.0, 0.0), origin.azimuth_deg  # the path starts at the captured pose, which the planner will not take as a waypoint again
    for t, p in zip(theta, phi):
        t, p = round(float(t), 4), round(float(p), 4)
        pan, tilt = to_actuator(t, p % 360.0, origin)
        if not TILT_WINDOW_DEG[0] <= tilt <= TILT_WINDOW_DEG[1] or not PAN_WINDOW_DEG[0] <= pan < PAN_WINDOW_DEG[1]:
            raise BenchmarkError(f"curve {name!r} leaves the Pan/Tilt windows from this origin")
        if abs((pan - here[0]) - (p - previous_phi)) > 180.0:
            raise BenchmarkError(f"curve {name!r} crosses the Pan window seam (phi {origin.azimuth_deg + 180.0:g}); choose another origin")
        previous_phi = p
        if math.hypot(pan - here[0], tilt - here[1]) < 1e-6:
            continue
        points.append(Point(t, p % 360.0, pan, tilt))
        here = (pan, tilt)
    if not 2 <= len(points) <= MAX_POINTS:
        raise BenchmarkError(f"curve {name!r} has {len(points)} waypoints, the planner takes 2..{MAX_POINTS}")
    return points
