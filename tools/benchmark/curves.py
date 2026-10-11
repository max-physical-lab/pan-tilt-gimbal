"""Stimulus curves for the tracking benchmark: continuous paths over the sphere, in ISO spherical coordinates.

A curve is a list of directions (theta, phi) - theta the polar angle from +z, phi the azimuth from +x (sphere.py) -
that the gimbal should sweep through without stopping. Each is converted to Pan/Tilt relative to the captured pose
and handed to the runtime as one path (at most 64 waypoints), which the runtime's planner makes smooth through every
waypoint. Only the *geometry* is chosen here; how fast it is flown is up to the planner and the run's slowdown.

The set covers what a mechanism can find hard: a pure Tilt sweep (meridian), a pure Pan sweep (parallel), both
axes at once with steady rates (spiral), curvature and self-crossing (figure-eight), a band-limited wander
(random walk) and sharp reversals, where each axis in turn has to stop and turn (zigzag).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from benchmark.port import BenchmarkError
from benchmark.sphere import Origin, to_actuator

POINTS = 48  # waypoints per curve; the planner takes 64


@dataclass(frozen=True)
class Curve:
    name: str
    points: tuple[tuple[float, float], ...]  # spherical (theta, phi) degrees in visiting order; the first is where the path starts
    spec: dict[str, Any]

    def poses(self, origin: Origin = Origin()) -> list[tuple[float, float]]:
        """The curve's (Pan, Tilt) waypoints relative to the captured pose, with consecutive duplicates removed.

        Pan lives in a fixed one-turn window (sphere.py), so a curve that wanders across the window's seam would
        have a neighbour pair 360 degrees apart and the planner would unwind a full turn between them: refused.
        """
        poses: list[tuple[float, float]] = []
        previous_phi = 0.0
        for theta, phi in self.points:
            pose = to_actuator(theta, phi % 360.0, origin)
            if poses and abs((pose[0] - poses[-1][0]) - (phi - previous_phi)) > 180.0:
                raise BenchmarkError(f"curve '{self.name}' crosses the Pan window seam (phi {origin.azimuth_deg + 180.0:g}); choose another origin")
            previous_phi = phi
            if poses and math.hypot(pose[0] - poses[-1][0], pose[1] - poses[-1][1]) < 1e-6:
                continue
            poses.append(pose)
        return poses


def _curve(name: str, theta: np.ndarray, phi: np.ndarray, **spec: Any) -> Curve:
    return Curve(name, tuple((round(float(t), 4), round(float(p), 4)) for t, p in zip(theta, phi)), {"name": name, **spec})


def meridian() -> Curve:
    """Pole to pole along one meridian: Tilt alone, from +70 to -70 degrees of elevation."""
    return _curve("meridian", np.linspace(20.0, 160.0, POINTS // 2), np.zeros(POINTS // 2))


def parallel() -> Curve:
    """Along the horizon through 300 degrees of azimuth: Pan alone."""
    return _curve("parallel", np.full(POINTS, 90.0), np.linspace(-150.0, 150.0, POINTS))


def spiral() -> Curve:
    """Both axes at steady rates: 300 degrees of azimuth while climbing 50 degrees of elevation."""
    u = np.linspace(0.0, 1.0, POINTS)
    return _curve("spiral", 90.0 - 50.0 * u, -150.0 + 300.0 * u)


def figure_eight() -> Curve:
    """A closed Lissajous 1:2 loop through the start direction: continuous curvature and a self-crossing."""
    s = np.linspace(0.0, 2.0 * math.pi, POINTS + 1)
    return _curve("figure_eight", 90.0 + 25.0 * np.sin(2.0 * s), 70.0 * np.sin(s))


def random_walk(seed: int) -> Curve:
    """A band-limited wander (a few sinusoids, random phases), seeded for repeatability."""
    rng = np.random.default_rng(seed)
    s = np.linspace(0.0, 1.0, POINTS)
    wander = lambda: sum(rng.uniform(0.3, 1.0) * np.sin(2.0 * math.pi * k * s + rng.uniform(0.0, 2.0 * math.pi)) for k in (0.7, 1.3, 2.1))  # noqa: E731
    theta, phi = wander(), wander()
    theta = 90.0 + 35.0 * theta / np.abs(theta).max()
    phi = 100.0 * phi / np.abs(phi).max()
    return _curve(f"random_walk_{seed}", theta, phi, seed=seed)


def zigzag() -> Curve:
    """Eight legs back and forth in azimuth while stepping down in elevation: every leg ends in a full reversal of Pan."""
    phi = np.array([-60.0, 60.0] * 4 + [-60.0])
    theta = np.linspace(90.0, 50.0, phi.size)
    return _curve("zigzag", theta, phi)


def standard_curves(seed: int = 1) -> list[Curve]:
    return [meridian(), parallel(), spiral(), figure_eight(), random_walk(seed), zigzag()]


def curve_suite(name: str, seed: int = 1) -> list[Curve]:
    if name == "standard":
        return standard_curves(seed)
    if name == "quick":
        return [figure_eight(), zigzag()]
    raise BenchmarkError(f"unknown tracking suite {name!r} (standard | quick)")
