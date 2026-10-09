/** Slider position <-> platform angular rate. One curve and one set of limits for every speed control. */
export const MAX_SPEED_RPM = 1500;
export const SLIDER_MAX = 1000;
const CURVE = 4;

export function gearRatio(axis, id) {
  const configured = Number(axis?.gear_reduction_ratio_motor_rev_per_platform_rev);
  return Number.isFinite(configured) && configured > 0 ? configured : id === 2 ? 4 : 6;
}

const maxRate = ratio => (MAX_SPEED_RPM * 2 * Math.PI) / (60 * ratio);
const minRate = ratio => (2 * Math.PI) / (60 * ratio);

export function sliderToRadS(raw, ratio) {
  const normalized = Math.max(-1, Math.min(1, Number(raw) / SLIDER_MAX));
  const magnitude = Math.abs(normalized);
  if (magnitude < 0.0005) return 0;
  const curved = Math.expm1(CURVE * magnitude) / Math.expm1(CURVE);
  return Math.sign(normalized) * (minRate(ratio) + (maxRate(ratio) - minRate(ratio)) * curved);
}

export function radSToSlider(rate, ratio) {
  const value = Math.max(-maxRate(ratio), Math.min(maxRate(ratio), Number(rate) || 0));
  if (value === 0) return 0;
  const magnitude = (Math.abs(value) - minRate(ratio)) / (maxRate(ratio) - minRate(ratio));
  const curved = Math.max(0, Math.min(1, magnitude));
  const normalized = Math.log1p(curved * Math.expm1(CURVE)) / CURVE;
  return Math.sign(value) * Math.max(1, Math.round(normalized * SLIDER_MAX));
}
