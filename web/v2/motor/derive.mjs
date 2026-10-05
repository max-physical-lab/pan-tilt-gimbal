/**
 * Measured acceleration and jerk from encoder velocity samples.
 *
 * The drive reports velocity; acceleration and jerk are its first and second derivative on an
 * irregular time grid. Differentiating noisy data amplifies the noise (about x1/dt per order), so
 * each step is a centred difference followed by a centred moving average. The result shows the
 * shape and rough size of a, j — it is not a precision measurement.
 */
export const SMOOTH_WINDOW_SECONDS = 0.15;

/** Centred moving average over a time window on an irregular grid; keeps null gaps null. */
export function smooth(times, values, windowSeconds = SMOOTH_WINDOW_SECONDS) {
  const half = windowSeconds / 2;
  const out = new Array(values.length).fill(null);
  let lo = 0;
  let hi = 0;
  for (let i = 0; i < values.length; i += 1) {
    while (times[lo] < times[i] - half) lo += 1;
    while (hi < values.length && times[hi] <= times[i] + half) hi += 1;
    let sum = 0;
    let count = 0;
    for (let k = lo; k < hi; k += 1) {
      if (values[k] != null) { sum += values[k]; count += 1; }
    }
    out[i] = count ? sum / count : null;
  }
  return out;
}

/** d(values)/d(times) by centred differences (one-sided at the ends). */
export function differentiate(times, values) {
  const out = new Array(values.length).fill(null);
  for (let i = 0; i < values.length; i += 1) {
    const a = Math.max(0, i - 1);
    const b = Math.min(values.length - 1, i + 1);
    const dt = times[b] - times[a];
    if (dt > 0 && values[a] != null && values[b] != null) out[i] = (values[b] - values[a]) / dt;
  }
  return out;
}

/** {t, v} -> {t, v, a, j} with smoothing between derivative steps. */
export function deriveKinematics(times, velocity, windowSeconds = SMOOTH_WINDOW_SECONDS) {
  const v = smooth(times, velocity, windowSeconds);
  const a = smooth(times, differentiate(times, v), windowSeconds);
  const j = smooth(times, differentiate(times, a), windowSeconds);
  return {t: times, v, a, j};
}

/** Last value of a (possibly null-holed) series at or before time t, by linear interpolation. */
export function sampleAt(times, values, t) {
  if (!times.length || t < times[0] || t > times[times.length - 1]) return null;
  let lo = 0;
  let hi = times.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid;
  }
  const [x0, x1, y0, y1] = [times[lo], times[hi], values[lo], values[hi]];
  if (y0 == null || y1 == null) return null;
  return x1 === x0 ? y0 : y0 + ((y1 - y0) * (t - x0)) / (x1 - x0);
}
