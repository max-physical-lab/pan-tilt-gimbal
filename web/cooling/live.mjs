import {h} from '../ui/dom.mjs';
import {button, mountTimeWindowControl, segmented, thin, timeAxis, timeWindow, withGaps} from '../ui/controls.mjs';
import {drawChart, GROUP_COLORS} from '../ui/chart.mjs';

const SIGNAL_COLOR = GROUP_COLORS[0];
const PWM_COLOR = GROUP_COLORS[5];
const MIN_TEMP_SPAN = 4; // °C: never magnify sensor quantisation noise into a mountain range
const CURVE_REACH = 8; // °C: pull a curve threshold into the range only once the data is this close to it
const MIN_POWER_SPAN = 5; // W: an idle motor must not turn measurement noise into a mountain range
const POWER_REACH = 10; // W: pull a power threshold into the range only once the data is this close to it

const GAP_SECONDS = 20; // longer than any normal sample spacing, shorter than a restart
const pick = (samples, now, read) => withGaps(thin(samples, read), Math.max(GAP_SECONDS, timeWindow.get() / 40)).map(point => ({x: point.t - now, y: point.y}));
const xAxis = (windowS, hidden) => ({...timeAxis(windowS), hidden});

/** PWM lane shared by every time view: what was asked (dashed) against what the output applied. */
function pwmPanel(samples, now, windowS) {
  return {
    height: 120,
    spec: {
      series: [
        {axis: 'left', color: PWM_COLOR, dash: [5, 4], width: 1.2, points: pick(samples, now, s => s.requested)},
        {axis: 'left', color: PWM_COLOR, width: 2, points: pick(samples, now, s => s.duty)},
      ],
      axes: {x: xAxis(windowS, false), left: {label: 'PWM %', range: [0, 100]}},
    },
  };
}

/** Temperature range that fits the data, keeps a minimum span, and reaches the curve's start line when near. */
export function temperatureRange(points, settings) {
  const values = points.filter(value => value != null);
  if (!values.length) return [20, 60];
  const dataLo = Math.min(...values) - 0.5;
  const dataHi = Math.max(...values) + 0.5;
  let lo = dataLo;
  let hi = dataHi;
  for (const key of ['start_temperature_c', 'target_temperature_c']) {
    const line = settings?.[key];
    if (Number.isFinite(line) && line - dataHi <= CURVE_REACH && dataLo - line <= CURVE_REACH) { lo = Math.min(lo, line - 1); hi = Math.max(hi, line + 1); }
  }
  if (hi - lo < MIN_TEMP_SPAN) { const mid = (hi + lo) / 2; lo = mid - MIN_TEMP_SPAN / 2; hi = mid + MIN_TEMP_SPAN / 2; }
  return [lo, hi];
}

/** Power range from zero: fits the data, keeps a minimum span, and reaches a curve line only when the data is near it. */
export function powerRange(points, settings) {
  const values = points.filter(value => value != null);
  let hi = Math.max(MIN_POWER_SPAN, ...values) * 1.1;
  for (const key of ['start_watts', 'full_scale_watts']) {
    const line = settings?.[key];
    if (Number.isFinite(line) && line - hi <= POWER_REACH) hi = Math.max(hi, line * 1.1);
  }
  return [0, hi];
}

const SIGNALS = {
  power: {label: '功率', axis: 'W', key: 'power', range: powerRange, lines: [['start_watts', '起轉'], ['full_scale_watts', '滿檔']]},
  temperature: {label: '溫度', axis: '°C', key: 'temp', range: temperatureRange, lines: [['start_temperature_c', '起轉'], ['target_temperature_c', '全速']]},
};
export const signalOf = view => SIGNALS[view?.signal] || SIGNALS.temperature;

const VIEWS = {
  signal: {label: '溫度', needs: () => true, build(samples, now, view, ctx) {
    const signal = signalOf(view);
    const settings = view.settings || {};
    const series = [{axis: 'left', color: SIGNAL_COLOR, width: 2, points: pick(samples, now, s => s[signal.key])}];
    const range = signal.range(series[0].points.map(point => point.y), settings);
    const hlines = signal.lines
      .filter(([key]) => Number.isFinite(settings[key]) && settings[key] >= range[0] && settings[key] <= range[1])
      .map(([key, label]) => ({axis: 'left', y: settings[key], color: PWM_COLOR, dash: [2, 4], label: `${label} ${settings[key]} ${signal.axis}`}));
    return [
      {height: 230, spec: {series, hlines, axes: {x: xAxis(ctx.windowS, true), left: {label: signal.axis, range}}}},
      pwmPanel(samples, now, ctx.windowS),
    ];
  }},
  fg: {label: '轉速', needs: view => view.fans.length > 0, build(samples, now, view, ctx) {
    return [
      {height: 200, spec: {
        series: view.fans.map((fan, index) => ({axis: 'left', color: GROUP_COLORS[index], points: pick(samples, now, s => s.fg[fan.id])})),
        axes: {x: xAxis(ctx.windowS, true), left: {label: 'FG Hz', zero: true}},
      }},
      pwmPanel(samples, now, ctx.windowS),
    ];
  }},
  xy: {label: 'PWM → FG', needs: view => view.fans.length > 0, build(samples, now, view) {
    const groups = [...new Set(samples.map(s => s.group))];
    return [{height: 300, spec: {
      series: groups.flatMap(group => view.fans.map((fan, index) => ({
        axis: 'left', color: GROUP_COLORS[group % GROUP_COLORS.length], marker: index === 0 ? 'circle' : 'square',
        points: samples.filter(s => s.group === group).map(s => ({x: s.duty, y: s.fg[fan.id]})),
      }))),
      axes: {x: {label: 'PWM %', range: [0, 100]}, left: {label: 'FG Hz', zero: true}},
    }}];
  }},
};

export function mountLive(root, model) {
  let active = 'signal';
  const views = segmented(Object.entries(VIEWS).map(([value, {label}]) => ({value, label})), value => { active = value; views.set(value); paint(); });
  views.set(active);
  const stack = h('div', {class: 'stack'});
  const windowControl = h('div');
  const toolbar = h('div', {class: 'row'}, views.el, button('換色', () => model.newGroup()), button('清空', () => model.clear()));
  root.append(toolbar, windowControl, stack);
  mountTimeWindowControl(windowControl);
  const canvases = [];

  function paint() {
    const view = model.view.get();
    if (!view) return;
    if (!VIEWS[active].needs(view)) active = 'signal';
    views.set(active);
    windowControl.hidden = active === 'xy'; // the scatter has no time axis
    const windowS = timeWindow.get();
    const samples = model.samples.items();
    const now = performance.now() / 1000;
    const recent = active === 'xy' ? samples : samples.filter(s => now - s.t <= windowS);
    views.setLabel('signal', signalOf(view).label);
    const panels = VIEWS[active].build(recent, now, view, {windowS});
    while (canvases.length < panels.length) { const canvas = h('canvas', {class: 'chart'}); canvases.push(canvas); stack.append(canvas); }
    canvases.forEach((canvas, index) => {
      canvas.hidden = index >= panels.length;
      if (index >= panels.length) return;
      canvas.style.height = `${panels[index].height}px`;
      drawChart(canvas, panels[index].spec);
    });
  }
  // Redraw when data, the shared window, the layout, or the colour scheme changes — not on every animation frame.
  model.view.subscribe(paint);
  timeWindow.subscribe(paint);
  new ResizeObserver(paint).observe(stack);
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', paint);
}
