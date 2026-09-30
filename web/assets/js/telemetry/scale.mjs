/** Robust per-signal display ranges that retain true extrema as metadata. */

function quantile(sorted, fraction) {
  if (sorted.length === 1) return sorted[0];
  const position = (sorted.length - 1) * fraction;
  const lower = Math.floor(position);
  const upper = Math.ceil(position);
  const weight = position - lower;
  return sorted[lower] * (1 - weight) + sorted[upper] * weight;
}

function finiteValues(values) {
  return Array.from(values, value => value == null || value === '' ? null : Number(value))
    .filter(Number.isFinite)
    .sort((left, right) => left - right);
}

export function robustScale(values, {
  lowerQuantile = 0.05,
  upperQuantile = 0.95,
  paddingFraction = 0.08,
  minimumSpan = 0.1,
  symmetric = false,
  includeZero = false,
} = {}) {
  if (!(lowerQuantile >= 0 && lowerQuantile < upperQuantile && upperQuantile <= 1)) {
    throw new RangeError('quantiles must satisfy 0 <= lower < upper <= 1');
  }
  if (!(Number.isFinite(paddingFraction) && paddingFraction >= 0)
    || !(Number.isFinite(minimumSpan) && minimumSpan > 0)) {
    throw new RangeError('padding and minimum span must be finite and nonnegative');
  }
  const sorted = finiteValues(values);
  if (!sorted.length) {
    return {min: -minimumSpan / 2, max: minimumSpan / 2, actualMin: null, actualMax: null,
      clippedLow: false, clippedHigh: false, count: 0};
  }

  const actualMin = sorted[0];
  const actualMax = sorted[sorted.length - 1];
  let min = quantile(sorted, lowerQuantile);
  let max = quantile(sorted, upperQuantile);
  if (symmetric) {
    const extent = Math.max(Math.abs(min), Math.abs(max), minimumSpan / 2);
    min = -extent;
    max = extent;
  } else {
    if (includeZero) {
      min = Math.min(0, min);
      max = Math.max(0, max);
    }
    const span = max - min;
    if (span < minimumSpan) {
      const center = (min + max) / 2;
      min = center - minimumSpan / 2;
      max = center + minimumSpan / 2;
    }
    const padding = (max - min) * paddingFraction;
    min -= padding;
    max += padding;
  }

  return {
    min,
    max,
    actualMin,
    actualMax,
    clippedLow: actualMin < min,
    clippedHigh: actualMax > max,
    count: sorted.length,
  };
}
