"""Paired A/B statistics for benchmark runs: a change is real only if its confidence interval excludes zero."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Comparison:
    median_difference: float  # B - A; negative means B is lower (better for every "smaller is smoother" metric)
    ci_low: float
    ci_high: float
    relative_change: float  # median_difference / |median(A)|
    significant: bool


def paired_bootstrap(a: np.ndarray, b: np.ndarray, *, resamples: int = 10000, seed: int = 0, confidence: float = 0.95) -> Comparison:
    """Median of per-pair differences with a bootstrap interval; A and B are measured in matched conditions."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    if a.shape != b.shape or a.size < 3:
        raise ValueError("paired samples of equal length (at least 3) are required")
    differences = b - a
    rng = np.random.default_rng(seed)
    medians = np.median(differences[rng.integers(0, differences.size, (resamples, differences.size))], axis=1)
    tail = (1.0 - confidence) / 2.0
    low, high = np.quantile(medians, [tail, 1.0 - tail])
    median = float(np.median(differences))
    base = abs(float(np.median(a)))
    return Comparison(median, float(low), float(high), median / base if base else float("nan"), bool(low > 0 or high < 0))


def runs_needed(effect_fraction: float, noise_fraction: float, *, z_alpha: float = 1.96, z_power: float = 0.84) -> int:
    """Rough number of paired runs to detect a relative change of ``effect_fraction`` given the run-to-run spread."""
    if effect_fraction <= 0:
        raise ValueError("effect_fraction must be positive")
    return max(3, int(np.ceil(2 * ((z_alpha + z_power) * noise_fraction / effect_fraction) ** 2)))
