"""The points a run flies through: random directions on the sphere, in ISO spherical coordinates (sphere.py)."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from benchmark.port import BenchmarkError
from benchmark.sphere import PAN_WINDOW_DEG, TILT_WINDOW_DEG, Origin, to_actuator

MAX_POINTS = 64  # the control runtime plans at most 64 waypoints in one path
MIN_STEP_DEG = 0.5  # consecutive points closer than this are redrawn: the planner refuses duplicates and the encoder could not tell them apart


@dataclass(frozen=True)
class Point:
    theta_deg: float
    phi_deg: float
    pan_deg: float
    tilt_deg: float


def random_points(count: int, seed: int, origin: Origin = Origin()) -> list[Point]:
    """``count`` directions uniform over the sphere's *area* (cos theta uniform, not theta: the poles would be oversampled)."""
    if not 1 <= count <= MAX_POINTS:
        raise BenchmarkError(f"points must be 1..{MAX_POINTS}, got {count}")
    rng = random.Random(seed)
    points: list[Point] = []
    here = (0.0, 0.0)  # the captured pose, where the first leg starts
    while len(points) < count:
        theta = round(math.degrees(math.acos(rng.uniform(-1.0, 1.0))), 4)
        phi = round(rng.uniform(0.0, 360.0), 4)
        pan, tilt = to_actuator(theta, phi, origin)
        if not TILT_WINDOW_DEG[0] <= tilt <= TILT_WINDOW_DEG[1] or not PAN_WINDOW_DEG[0] <= pan < PAN_WINDOW_DEG[1]:
            raise BenchmarkError(f"an origin at theta {origin.polar_deg:g} cannot reach the whole sphere within Tilt {TILT_WINDOW_DEG}")
        if math.hypot(pan - here[0], tilt - here[1]) >= MIN_STEP_DEG:
            points.append(Point(theta, phi, pan, tilt))
            here = (pan, tilt)
    return points
