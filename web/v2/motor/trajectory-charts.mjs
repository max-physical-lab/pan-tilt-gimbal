import {drawChart} from '../ui/chart.mjs';
import {h} from '../ui/dom.mjs';
import {fixed} from '../ui/format.mjs';
import {legend} from '../ui/legend.mjs';
import {AXIS_IDS, AXIS_NAMES} from './snapshot.mjs';

/** Cap lines sit at this fraction of the half-height, leaving headroom to see a plan overshoot them. */
export const CAP_FRACTION = 0.8;
const COLORS = {1: '#0173B2', 2: '#DE8F05'};
const WINDOW_ITEMS = [1, 2].flatMap(id => [
  {id: `plan${id}`, label: `規劃 ${AXIS_NAMES[id].split(' ')[0]}`, color: COLORS[id], dash: true},
  {id: `meas${id}`, label: `實測 ${AXIS_NAMES[id].split(' ')[0]}`, color: COLORS[id]},
]);

export const CHARTS = [
  {key: 'jerk', title: 'Jerk', unit: '°/s³', cap: 'max_jerk_dps3', measured: 'j', peak: 'jerk_degrees_per_second_cubed'},
  {key: 'acceleration', title: '加速度', unit: '°/s²', cap: 'max_acceleration_dps2', measured: 'a', peak: 'acceleration_degrees_per_second_squared'},
  {key: 'velocity', title: '速度', unit: '°/s', cap: 'max_velocity_dps', measured: 'v', peak: 'velocity_degrees_per_second'},
];

const toPoints = (times, values) => times.map((x, index) => ({x, y: values[index] ?? null}));

/** Pure: the chart spec (series, cap lines, symmetric range) for one quantity from plan + measurement. */
export function buildChartSpec(def, {plan, measured, cursor}, visible) {
  const caps = Object.fromEntries(AXIS_IDS.map(id => [id, plan.axes[String(id)].limits[def.cap]]));
  const half = Math.max(...Object.values(caps)) / CAP_FRACTION;
  const hasMeasured = AXIS_IDS.some(id => measured[id]);
  const series = [];
  const hlines = [];
  for (const id of AXIS_IDS) {
    const over = {limit: caps[id]};
    if (visible.has(`plan${id}`)) {
      series.push({axis: 'left', color: COLORS[id], width: hasMeasured ? 1.2 : 1.8, dash: [5, 3], over,
        points: toPoints(plan.time, plan.axes[String(id)][def.key])});
    }
    if (measured[id] && visible.has(`meas${id}`)) {
      series.push({axis: 'left', color: COLORS[id], width: 1.8, over, points: toPoints(measured[id].t, measured[id][def.measured])});
    }
    if (visible.has(`plan${id}`) || visible.has(`meas${id}`)) {
      hlines.push({y: caps[id], color: COLORS[id], dashOffset: id * 5, dx: (id - 1) * 120, label: `${AXIS_NAMES[id].split(' ')[0]} 上限 ${fixed(caps[id], caps[id] < 100 ? 1 : 0)}`}, {y: -caps[id], color: COLORS[id], dashOffset: id * 5});
      const f5 = def.key === 'velocity' ? plan.axes[String(id)].f5_effective_velocity_dps : null;
      if (f5) hlines.push({y: f5, color: COLORS[id], dash: [1, 4], dx: 240 + (id - 1) * 90, label: `${AXIS_NAMES[id].split(' ')[0]} F5 ${fixed(f5, 1)}`}, {y: -f5, color: COLORS[id], dash: [1, 4]});
    }
  }
  return {
    series,
    hlines,
    vlines: cursor == null ? [] : [{x: cursor, color: '#888'}],
    axes: {x: {label: '時間 (s)', range: [0, Math.max(plan.duration_seconds, ...AXIS_IDS.map(id => measured[id]?.t.at(-1) ?? 0))]}, left: {label: `${def.title} (${def.unit})`, range: [-half, half]}},
  };
}

function summary(plan) {
  const lines = [`規劃時長 ${fixed(plan.duration_seconds, 2)} 秒（T_ref → ${fixed(plan.requested_duration_seconds, 2)} 秒；依目前上限最短 ${fixed(plan.minimum_duration_seconds, 2)} 秒）`];
  for (const id of AXIS_IDS) {
    const axis = plan.axes[String(id)];
    const peak = axis.peaks;
    const share = fixed((peak.velocity_degrees_per_second / axis.limits.max_velocity_dps) * 100, 0);
    lines.push(`${AXIS_NAMES[id]}：${fixed(axis.start, 1)}° → ${fixed(axis.target, 1)}°　峰值 v ${fixed(peak.velocity_degrees_per_second, 1)}（上限 ${fixed(axis.limits.max_velocity_dps, 1)}，${share}%）· a ${fixed(peak.acceleration_degrees_per_second_squared, 1)} · j ${fixed(peak.jerk_degrees_per_second_cubed, 0)}`);
  }
  return lines;
}

/** Three charts (jerk, acceleration, velocity), each with its own show/hide checkboxes. */
export function mountTrajectoryCharts(root, {trajectory}) {
  const notice = h('div', {class: 'notice', hidden: true});
  const info = h('div', {class: 'l stack'});
  const blocks = CHARTS.map(def => {
    const canvas = h('canvas', {class: 'chart traj'});
    const control = legend(WINDOW_ITEMS, () => render());
    return {def, canvas, control, el: h('div', {class: 'traj-block'}, h('div', {class: 'l'}, `${def.title}（${def.unit}）— 上限線在圖高 ${CAP_FRACTION * 100}% 處`), canvas, control.el)};
  });
  root.append(h('details', {class: 'limits'}, h('summary', {}, '軌跡圖（jerk／加速度／速度）'), notice, ...blocks.map(block => block.el), info));

  function render() {
    const current = trajectory.state.get();
    const plan = current.plan || current.preview;
    notice.hidden = Boolean(plan);
    notice.textContent = current.error || '尚無規劃資料：設定目標姿態與 T_ref 後會顯示規劃曲線。';
    info.replaceChildren(...(plan ? [...summary(plan), ...(current.note ? [current.note] : [])] : []).map(text => h('div', {}, text)));
    if (!plan) {
      for (const block of blocks) drawChart(block.canvas, {series: [], hlines: [], vlines: [], axes: {x: {label: '時間 (s)', range: [0, 1]}, left: {label: `${block.def.title} (${block.def.unit})`, range: [-1, 1]}}});
      return;
    }
    const hasMeasured = AXIS_IDS.some(id => current.measured[id]);
    for (const block of blocks) {
      for (const label of block.control.el.querySelectorAll('.legend-item')) {
        const measuredItem = label.textContent.startsWith('實測');
        label.hidden = measuredItem && !hasMeasured;
      }
      drawChart(block.canvas, buildChartSpec(block.def, {plan, measured: current.measured, cursor: current.phase === 'running' ? current.cursor : null}, block.control.get()));
    }
    if (plan.below_minimum) {
      notice.hidden = false;
      notice.textContent = `T_ref 對應 ${fixed(plan.requested_duration_seconds, 2)} 秒，低於依目前上限算出的最短 ${fixed(plan.minimum_duration_seconds, 2)} 秒：規劃峰值會超過上限（紅色段），驅動器可能跟不上而 CAN 逾時鎖成故障。`;
    }
  }
  trajectory.state.subscribe(render);
  addEventListener('resize', render);
}
