"""Analytic (Pan, Tilt) reference trajectories with exact velocity, acceleration and jerk.

Axis 0 is Pan (azimuth) and axis 1 is Tilt (elevation), both in platform degrees relative to the start pose
(sphere.py maps them to spherical theta/phi). Both axes rotate without end stops, so a reference may travel any
angle (a 360 degree sweep is just a long move). Because every reference is a closed-form function of time, its
derivatives are exact: the benchmark never differentiates the reference numerically, and a tracking error is
never blamed on the reference's own quantisation.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

AXIS_NAMES = ("pan", "tilt")

@dataclass(frozen=True)
class State:
    """Reference samples; every array is (n, 2): columns Pan and Tilt."""

    t: np.ndarray
    pos: np.ndarray  # degrees
    vel: np.ndarray  # degrees / s
    acc: np.ndarray  # degrees / s^2
    jerk: np.ndarray  # degrees / s^3


@dataclass(frozen=True)
class Limits:
    """Kinematic ceilings for generated references, per axis (Pan, Tilt)."""

    velocity_dps: tuple[float, float]
    acceleration_dps2: tuple[float, float]
    jerk_dps3: tuple[float, float]


@dataclass(frozen=True)
class Reference:
    """A time function from 0 to ``duration`` seconds; outside that range the pose is held."""

    name: str
    duration: float
    evaluate: Callable[[np.ndarray], np.ndarray] = field(repr=False)  # t (n,) -> (4, n, 2): pos, vel, acc, jerk
    meta: dict[str, object] = field(default_factory=dict)

    def __call__(self, t: np.ndarray | float) -> State:
        times = np.atleast_1d(np.asarray(t, dtype=float))
        stack = self.evaluate(times)
        return State(times, stack[0], stack[1], stack[2], stack[3])

    def sample(self, rate_hz: float) -> State:
        count = int(math.floor(self.duration * rate_hz)) + 1
        return self(np.arange(count) / rate_hz)


def smoothstep(u: np.ndarray) -> np.ndarray:
    """Septic smoothstep and its first three derivatives w.r.t. u, shape (4, n); flat outside [0, 1].

    Seventh order (like the gimbal's own planner), so position, velocity, acceleration *and jerk* are all
    zero at both ends: a move built from it has no jerk step to blame on the reference.
    """
    inside = (u > 0.0) & (u < 1.0)
    c = np.clip(u, 0.0, 1.0)
    out = np.stack([
        35 * c**4 - 84 * c**5 + 70 * c**6 - 20 * c**7,
        140 * c**3 - 420 * c**4 + 420 * c**5 - 140 * c**6,
        420 * c**2 - 1680 * c**3 + 2100 * c**4 - 840 * c**5,
        840 * c - 5040 * c**2 + 8400 * c**3 - 4200 * c**4,
    ])
    out[0] = np.where(u >= 1.0, 1.0, out[0])
    out[1:] *= inside
    return out


def _smoothstep_area(u: np.ndarray) -> np.ndarray:
    return 7 * u**5 - 14 * u**6 + 10 * u**7 - 2.5 * u**8


_grid = smoothstep(np.linspace(0.0, 1.0, 20001))
# Peak factors of a rest-to-rest septic move of distance d in time T: v = V d / T, a = A d / T^2, j = J d / T^3.
MIN_JERK_VELOCITY = float(np.max(_grid[1]))
MIN_JERK_ACCELERATION = float(np.max(np.abs(_grid[2])))
MIN_JERK_JERK = float(np.max(np.abs(_grid[3])))


def _leibniz(f: np.ndarray, w: np.ndarray) -> np.ndarray:
    """Product f*w with its first three derivatives; f and w are (4, n) stacks."""
    return np.stack([
        f[0] * w[0],
        f[1] * w[0] + f[0] * w[1],
        f[2] * w[0] + 2 * f[1] * w[1] + f[0] * w[2],
        f[3] * w[0] + 3 * f[2] * w[1] + 3 * f[1] * w[2] + f[0] * w[3],
    ])


def _ramp_envelope(t: np.ndarray, duration: float, ramp: float) -> np.ndarray:
    """0 -> 1 -> 0 envelope with septic ramps; position, velocity, acceleration and jerk all start and end at rest."""
    rise = smoothstep(t / ramp)
    rise[1:] /= np.array([ramp, ramp**2, ramp**3])[:, None]
    fall = smoothstep((duration - t) / ramp)
    fall[1:] *= np.array([-1.0 / ramp, 1.0 / ramp**2, -1.0 / ramp**3])[:, None]
    return _leibniz(rise, fall)


def _axis_stack(position: np.ndarray, velocity: np.ndarray, acceleration: np.ndarray, jerk: np.ndarray) -> np.ndarray:
    return np.stack([position, velocity, acceleration, jerk])


def _sum_of_sines(t: np.ndarray, terms: list[tuple[float, float, float]]) -> np.ndarray:
    """sum A sin(2 pi f t + phase) -> (4, n); terms are (amplitude_deg, frequency_hz, phase_rad)."""
    out = np.zeros((4, t.size))
    for amplitude, frequency, phase in terms:
        omega = 2 * math.pi * frequency
        angle = omega * t + phase
        for order in range(4):
            out[order] += amplitude * omega**order * np.sin(angle + order * math.pi / 2)
    return out


def _zero(n: int) -> np.ndarray:
    return np.zeros((4, n))


def _combine(duration: float, ramp: float, pan_terms, tilt_terms) -> Callable[[np.ndarray], np.ndarray]:
    def evaluate(t: np.ndarray) -> np.ndarray:
        envelope = _ramp_envelope(np.clip(t, 0.0, duration), duration, ramp)
        outside = (t < 0.0) | (t > duration)
        result = np.zeros((4, t.size, 2))
        for axis, terms in enumerate((pan_terms, tilt_terms)):
            if terms:
                signal = _leibniz(_sum_of_sines(np.clip(t, 0.0, duration), terms), envelope)
                signal[:, outside] = 0.0
                result[:, :, axis] = signal
        return result

    return evaluate


def min_jerk_duration(distance_deg: np.ndarray | float, limits: Limits) -> float:
    """Shortest time a synchronised rest-to-rest septic move can take within the limits."""
    distances = np.abs(np.broadcast_to(np.asarray(distance_deg, dtype=float), (2,)))
    best = 0.0
    for axis in range(2):
        d = float(distances[axis])
        if d == 0.0:
            continue
        best = max(
            best,
            MIN_JERK_VELOCITY * d / limits.velocity_dps[axis],
            math.sqrt(MIN_JERK_ACCELERATION * d / limits.acceleration_dps2[axis]),
            (MIN_JERK_JERK * d / limits.jerk_dps3[axis]) ** (1.0 / 3.0),
        )
    return best


def rest_to_rest_tour(points: list[tuple[float, float]], limits: Limits, *, dwell_s: float = 0.5, start=(0.0, 0.0)) -> Reference:
    """Ideal reference through discrete targets: septic legs sized to the limits, each followed by a dwell.

    The gimbal under test plans its own motion; this reference is the *benchmark yardstick* (the fastest
    smooth schedule the limits allow), used to score arrival-time efficiency and to size the expected dwell.
    """
    stops = [np.asarray(start, dtype=float)] + [np.asarray(p, dtype=float) for p in points]
    legs = []
    clock = dwell_s
    for a, b in zip(stops[:-1], stops[1:]):
        duration = min_jerk_duration(b - a, limits)
        legs.append((clock, clock + duration, a, b))
        clock += duration + dwell_s
    total = clock

    def evaluate(t: np.ndarray) -> np.ndarray:
        result = np.zeros((4, t.size, 2))
        result[0] = stops[0]
        for t0, t1, a, b in legs:
            span = t1 - t0
            s = smoothstep((t - t0) / span)
            d = b - a
            result[0] = np.where((t >= t0)[:, None], a + s[0][:, None] * d, result[0])
            for order in range(1, 4):
                result[order] += s[order][:, None] * d / span**order
        return result

    return Reference("rest_to_rest_tour", total, evaluate, {"legs": legs, "points": [tuple(p) for p in points]})


def lissajous(pan_amp: float, tilt_amp: float, pan_hz: float, tilt_hz: float, duration: float, *, phase: float = math.pi / 2, ramp: float = 1.0) -> Reference:
    return Reference(
        "lissajous", duration,
        _combine(duration, ramp, [(pan_amp, pan_hz, 0.0)], [(tilt_amp, tilt_hz, phase)]),
        {"spec": {"kind": "lissajous", "pan_amp": pan_amp, "tilt_amp": tilt_amp, "pan_hz": pan_hz, "tilt_hz": tilt_hz,
                  "duration": duration, "phase": phase, "ramp": ramp}},
    )


def chirp(axis: int, amplitude_deg: float, f0_hz: float, f1_hz: float, duration: float, *, ramp: float = 1.0) -> Reference:
    """Logarithmic sine sweep on one axis (an exact closed form, so its derivatives are exact too)."""
    k = math.log(f1_hz / f0_hz) / duration
    def evaluate(t: np.ndarray) -> np.ndarray:
        clipped = np.clip(t, 0.0, duration)
        phase = 2 * math.pi * f0_hz * (np.exp(k * clipped) - 1.0) / k
        inst = 2 * math.pi * f0_hz * np.exp(k * clipped)  # d phase/dt
        d_inst = k * inst
        dd_inst = k * d_inst
        s, c = np.sin(phase), np.cos(phase)
        a = amplitude_deg
        p0 = a * s
        p1 = a * c * inst
        p2 = a * (-s * inst**2 + c * d_inst)
        p3 = a * (-c * inst**3 - 3 * s * inst * d_inst + c * dd_inst)
        signal = _leibniz(_axis_stack(p0, p1, p2, p3), _ramp_envelope(clipped, duration, ramp))
        signal[:, (t < 0.0) | (t > duration)] = 0.0
        result = np.zeros((4, t.size, 2))
        result[:, :, axis] = signal
        return result
    return Reference("chirp", duration, evaluate, {"spec": {"kind": "chirp", "axis": axis, "amplitude_deg": amplitude_deg, "f0_hz": f0_hz, "f1_hz": f1_hz,
                                                     "duration": duration, "ramp": ramp}})


def smooth_random(seed: int, rms_deg: float, f_max_hz: float, duration: float, *, components: int = 24, ramp: float = 1.0) -> Reference:
    """Band-limited random motion on both axes (random phases, 1/f amplitude roll-off), reproducible from ``seed``."""
    rng = np.random.default_rng(seed)
    axes_terms = []
    for _ in range(2):
        freqs = np.sort(rng.uniform(0.05, f_max_hz, components))
        weights = 1.0 / np.maximum(freqs, 0.2)
        amps = weights / math.sqrt(np.sum(weights**2 / 2.0)) * rms_deg
        phases = rng.uniform(0.0, 2 * math.pi, components)
        axes_terms.append([(float(a), float(f), float(p)) for a, f, p in zip(amps, freqs, phases)])
    return Reference("smooth_random", duration, _combine(duration, ramp, *axes_terms), {"spec": {"kind": "smooth_random", "seed": seed, "rms_deg": rms_deg, "f_max_hz": f_max_hz,
                                                                                                "duration": duration, "components": components, "ramp": ramp}})


def constant_rate_rotation(axis: int, rate_dps: float, turns: float, *, ramp_s: float = 1.0) -> Reference:
    """Unbounded rotation at a constant rate for ``turns`` revolutions, with septic ramp-up and ramp-down."""
    cruise = max(abs(turns) * 360.0 / abs(rate_dps) - ramp_s, 0.0)  # each ramp covers rate*ramp/2 of the distance
    duration = cruise + 2 * ramp_s
    sign = math.copysign(1.0, turns)
    def evaluate(t: np.ndarray) -> np.ndarray:
        clipped = np.clip(t, 0.0, duration)
        env = _velocity_envelope(clipped, duration, ramp_s)  # value, d/dt, d2/dt2 of the unit-rate envelope
        rate = sign * abs(rate_dps)
        up = np.clip(clipped / ramp_s, 0.0, 1.0)
        down = np.clip((clipped - (duration - ramp_s)) / ramp_s, 0.0, 1.0)
        position = rate * (
            ramp_s * _smoothstep_area(up) + np.clip(clipped - ramp_s, 0.0, cruise) + ramp_s * (down - _smoothstep_area(down))
        )
        result = np.zeros((4, t.size, 2))
        result[0, :, axis] = position
        result[1, :, axis] = rate * env[0]
        result[2, :, axis] = rate * env[1]
        result[3, :, axis] = rate * env[2]
        result[:, (t < 0.0) | (t > duration), axis] = 0.0
        result[0, t > duration, axis] = rate * (cruise + ramp_s)
        return result
    return Reference("constant_rate_rotation", duration, evaluate, {"spec": {"kind": "constant_rate_rotation", "axis": axis, "rate_dps": rate_dps,
                                                                      "turns": turns, "ramp_s": ramp_s}})


def _velocity_envelope(t: np.ndarray, duration: float, ramp: float) -> np.ndarray:
    """Velocity envelope rising over ``ramp``, flat, falling over ``ramp``: (3, n) = value, d/dt, d2/dt2."""
    rise = smoothstep(t / ramp)[:3]
    rise[1:] /= np.array([ramp, ramp**2])[:, None]
    fall = smoothstep((duration - t) / ramp)[:3]
    fall[1:] *= np.array([-1.0 / ramp, 1.0 / ramp**2])[:, None]
    return np.stack([
        rise[0] * fall[0],
        rise[1] * fall[0] + rise[0] * fall[1],
        rise[2] * fall[0] + 2 * rise[1] * fall[1] + rise[0] * fall[2],
    ])


def peaks(reference: Reference, *, rate_hz: float = 2000.0) -> dict[str, tuple[float, float]]:
    """Largest |velocity|, |acceleration| and |jerk| per axis over the whole reference."""
    state = reference.sample(rate_hz)
    return {
        "velocity_dps": tuple(float(np.max(np.abs(state.vel[:, a]))) for a in range(2)),
        "acceleration_dps2": tuple(float(np.max(np.abs(state.acc[:, a]))) for a in range(2)),
        "jerk_dps3": tuple(float(np.max(np.abs(state.jerk[:, a]))) for a in range(2)),
    }


def time_scaled(reference: Reference, factor: float) -> Reference:
    """Play ``reference`` ``factor`` times slower: velocity / k, acceleration / k^2, jerk / k^3."""
    if factor <= 0:
        raise ValueError("time scale factor must be positive")

    def evaluate(t: np.ndarray) -> np.ndarray:
        inner = reference.evaluate(t / factor)
        for order in range(1, 4):
            inner[order] /= factor**order
        return inner

    base = reference.meta.get("spec")
    spec = {"kind": "time_scaled", "factor": factor, "base": base} if base is not None else None
    return Reference(reference.name, reference.duration * factor, evaluate, {**reference.meta, "time_scale": factor, "spec": spec})


def fit_to_limits(reference: Reference, limits: Limits, *, margin: float = 0.9) -> Reference:
    """Slow ``reference`` down just enough that every axis peak stays within ``margin`` of the limits."""
    found = peaks(reference)
    factor = 1.0
    for axis in range(2):
        factor = max(
            factor,
            found["velocity_dps"][axis] / (margin * limits.velocity_dps[axis]),
            math.sqrt(found["acceleration_dps2"][axis] / (margin * limits.acceleration_dps2[axis])),
            (found["jerk_dps3"][axis] / (margin * limits.jerk_dps3[axis])) ** (1.0 / 3.0),
        )
    return reference if factor <= 1.0 else time_scaled(reference, factor)


_BUILDERS: dict[str, Callable[..., Reference]] = {
    "lissajous": lambda **k: lissajous(k["pan_amp"], k["tilt_amp"], k["pan_hz"], k["tilt_hz"], k["duration"], phase=k["phase"], ramp=k["ramp"]),
    "chirp": lambda **k: chirp(k["axis"], k["amplitude_deg"], k["f0_hz"], k["f1_hz"], k["duration"], ramp=k["ramp"]),
    "smooth_random": lambda **k: smooth_random(k["seed"], k["rms_deg"], k["f_max_hz"], k["duration"], components=k["components"], ramp=k["ramp"]),
    "constant_rate_rotation": lambda **k: constant_rate_rotation(k["axis"], k["rate_dps"], k["turns"], ramp_s=k["ramp_s"]),
}


def from_spec(spec: dict) -> Reference:
    """Rebuild a reference from the JSON spec stored in a run, so analysis never depends on saved samples."""
    kind = spec["kind"]
    if kind == "time_scaled":
        return time_scaled(from_spec(spec["base"]), spec["factor"])
    if kind == "planned_path":
        from benchmark.planning import planned_reference  # the runtime's own planner; only loaded when a path run is analysed

        return planned_reference(spec)
    if kind not in _BUILDERS:
        raise ValueError(f"unknown reference kind {kind!r}")
    return _BUILDERS[kind](**{key: value for key, value in spec.items() if key != "kind"})
