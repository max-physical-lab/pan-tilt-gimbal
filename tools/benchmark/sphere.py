"""ISO 80000-2 spherical coordinates for the gimbal's pointing direction, and their mapping to Pan/Tilt.

A direction is a point on the unit sphere: ``theta`` is the polar (zenith) angle from +z, ``0 <= theta <= 180``
degrees; ``phi`` is the azimuth from +x towards +y, ``0 <= phi < 360`` degrees. The two actuators are the same
chart seen from the mechanism: Pan turns about the vertical axis (azimuth) and Tilt raises the line of sight
(elevation, which is ``90 - theta``). Both are commanded relative to the pose captured at the start of a run, so
the mapping needs the spherical direction of that pose (its ``Origin``); the default is the repo's nominal
zero-pose frame (see motion/pointing_geometry.py): horizontal (theta = 90) along +x (phi = 0).

    tilt = origin.polar - theta                       theta 0..180   -> tilt +90..-90 (pole to pole)
    pan  = wrap(phi - origin.azimuth) into [-180,180) phi 0..360     -> pan, one full turn

Pan is folded into a fixed one-turn window rather than accumulated, so every direction on the sphere is reached
exactly once with the cable twisted by at most half a turn either way. Hops across the window seam (phi 179 ->
181) therefore sweep almost a full turn, which is what a sweep test wants.
"""

from __future__ import annotations

from dataclasses import dataclass

from benchmark.port import BenchmarkError

THETA_RANGE_DEG = (0.0, 180.0)
PHI_RANGE_DEG = (0.0, 360.0)
PAN_WINDOW_DEG = (-180.0, 180.0)
TILT_WINDOW_DEG = (-90.0, 90.0)


@dataclass(frozen=True)
class Origin:
    """Spherical direction of the captured reference pose."""

    polar_deg: float = 90.0
    azimuth_deg: float = 0.0


def check_sphere(theta: float, phi: float) -> None:
    if not THETA_RANGE_DEG[0] <= theta <= THETA_RANGE_DEG[1]:
        raise BenchmarkError(f"theta (polar angle) {theta:g} deg is outside 0..180")
    if not PHI_RANGE_DEG[0] <= phi <= PHI_RANGE_DEG[1]:
        raise BenchmarkError(f"phi (azimuth) {phi:g} deg is outside 0..360")


def _wrap(angle: float) -> float:
    return (angle - PAN_WINDOW_DEG[0]) % 360.0 + PAN_WINDOW_DEG[0]


def to_actuator(theta: float, phi: float, origin: Origin = Origin()) -> tuple[float, float]:
    """(Pan, Tilt) degrees relative to the captured pose that point at spherical direction (theta, phi)."""
    check_sphere(theta, phi)
    return round(_wrap(phi - origin.azimuth_deg), 6), round(origin.polar_deg - theta, 6)


def to_sphere(pan: float, tilt: float, origin: Origin = Origin()) -> tuple[float, float]:
    """Spherical direction (theta, phi) of a (Pan, Tilt) pose; tilt beyond a pole is folded back onto 0..180."""
    theta = (origin.polar_deg - tilt) % 360.0
    phi = origin.azimuth_deg + pan
    if theta > 180.0:  # over the pole: the same direction on the far side
        theta = 360.0 - theta
        phi += 180.0
    return theta, phi % 360.0
