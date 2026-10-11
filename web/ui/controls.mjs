import {h} from './dom.mjs';
import {createStore} from '../core/store.mjs';

const HOLD_MS = 1200;

/** Button group; `set(value)` highlights without firing `onSelect`. */
export function segmented(options, onSelect) {
  const buttons = new Map(options.map(({value, label}) => [value, h('button', {type: 'button', onclick: () => onSelect(value)}, label)]));
  const el = h('div', {class: 'seg'}, ...buttons.values());
  return {
    el,
    set(value) {
      for (const [key, button] of buttons) button.classList.toggle('on', key === value);
    },
    setDisabled(disabled) {
      for (const button of buttons.values()) button.disabled = disabled;
    },
    setLabel(value, label) {
      const button = buttons.get(value);
      if (button && button.textContent !== label) button.textContent = label;
    },
  };
}

/**
 * Range input that owns the drag: while the user holds it (and briefly after) server updates
 * are ignored, so the thumb never fights the stream; afterwards `sync` reconciles it.
 */
export function slider({min = 0, max = 100, step = 1, onChange}) {
  const input = h('input', {type: 'range', min, max, step});
  let holdUntil = 0;
  const hold = () => { holdUntil = performance.now() + HOLD_MS; };
  input.addEventListener('input', () => { hold(); onChange(Number(input.value)); });
  input.addEventListener('pointerup', hold);
  return {
    el: input,
    sync(value) {
      if (value != null && performance.now() > holdUntil) input.value = value;
    },
  };
}

export function button(label, onClick, props = {}) {
  return h('button', {type: 'button', onclick: onClick, ...props}, label);
}

/**
 * One time window shared by every rolling chart on every page: a continuous, exponential
 * (log-scaled) span so a few seconds and a full hour are each a short drag away.
 */
export const WINDOW_MIN_S = 5;
export const WINDOW_MAX_S = 3600;
const STORAGE_KEY = 'gimbal.chartWindowSeconds';
const RESOLUTION = 1000;

export const secondsToPosition = seconds => Math.round((Math.log(seconds / WINDOW_MIN_S) / Math.log(WINDOW_MAX_S / WINDOW_MIN_S)) * RESOLUTION);
export const positionToSeconds = position => WINDOW_MIN_S * (WINDOW_MAX_S / WINDOW_MIN_S) ** (position / RESOLUTION);

/** Human label for a span: 45 秒, 5 分, 60 分. */
export const spanLabel = seconds => (seconds < 90 ? `${Math.round(seconds)} 秒` : `${Math.round(seconds / 60)} 分`);

const STEPS = [1, 2, 5, 10, 15, 30, 60, 120, 300, 600, 900, 1800, 3600];
/** Axis ticks (negative seconds, aligned to round clock steps) and their labels for a window ending now. */
export function timeAxis(windowS) {
  const step = STEPS.find(candidate => windowS / candidate <= 6) ?? STEPS.at(-1);
  const unit = windowS >= 150 ? 60 : 1;
  const ticks = [];
  for (let t = 0; t >= -windowS - 1e-9; t -= step) ticks.push(-Math.abs(t));
  return {
    label: unit === 60 ? '分（相對現在）' : '秒（相對現在）',
    range: [-windowS, 0],
    ticks,
    format: t => String(Number((t / unit).toFixed(2))),
  };
}

function load() {
  try {
    const stored = Number(localStorage.getItem(STORAGE_KEY));
    if (Number.isFinite(stored) && stored >= WINDOW_MIN_S && stored <= WINDOW_MAX_S) return stored;
  } catch { /* storage can be blocked; the default window is fine */ }
  return 300;
}

export const timeWindow = createStore(load());

export function setTimeWindow(seconds) {
  const clamped = Math.min(WINDOW_MAX_S, Math.max(WINDOW_MIN_S, seconds));
  timeWindow.set(clamped);
  try { localStorage.setItem(STORAGE_KEY, String(clamped)); } catch { /* per-viewer convenience only */ }
}

/** The control itself: one log slider with a live readout. Mount it next to any rolling chart. */
export function mountTimeWindowControl(root) {
  const readout = h('span', {class: 'v small'});
  const slider = h('input', {type: 'range', min: 0, max: RESOLUTION, step: 1, 'aria-label': '圖表時間範圍'});
  slider.addEventListener('input', () => setTimeWindow(positionToSeconds(Number(slider.value))));
  root.append(h('div', {class: 'timewin'}, h('span', {class: 'l'}, '時間範圍 ', readout), slider));
  return timeWindow.subscribe(seconds => {
    readout.textContent = spanLabel(seconds);
    if (document.activeElement !== slider) slider.value = secondsToPosition(seconds);
  });
}

/**
 * Bucket-average samples by time so a 1 h window draws ~a pixel per point instead of 36 000, whatever
 * the density (server history is sparse, the live stream dense). `read` may return null; an all-null bucket stays a gap.
 */
export function thin(samples, read, buckets = 600) {
  if (samples.length <= buckets * 2) return samples.map(sample => ({t: sample.t, y: read(sample)}));
  const first = samples[0].t;
  const width = (samples.at(-1).t - first) / buckets || 1;
  const sums = new Map();
  for (const sample of samples) {
    const index = Math.min(buckets - 1, Math.floor((sample.t - first) / width));
    const value = read(sample);
    const bucket = sums.get(index) || {t: sample.t, total: 0, count: 0};
    bucket.t = sample.t;
    if (value != null) { bucket.total += value; bucket.count += 1; }
    sums.set(index, bucket);
  }
  return [...sums.entries()].sort((a, b) => a[0] - b[0]).map(([, b]) => ({t: b.t, y: b.count ? b.total / b.count : null}));
}

/** Break a series where samples are missing for long (service restart, link loss) instead of drawing a false straight line. */
export function withGaps(points, maxGap) {
  const out = [];
  points.forEach((point, index) => {
    if (index && point.t - points[index - 1].t > maxGap) out.push({t: (point.t + points[index - 1].t) / 2, y: null});
    out.push(point);
  });
  return out;
}
