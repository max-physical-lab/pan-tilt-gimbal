import {h} from '../ui/dom.mjs';
import {button, segmented} from '../ui/controls.mjs';
import {drawChart, GROUP_COLORS} from '../ui/chart.mjs';

const WINDOW_S = 60;
const SERIES_COLORS = {duty: GROUP_COLORS[0], right: GROUP_COLORS[1], second: GROUP_COLORS[2]};

const pick = (samples, now, read) => samples.map(s => ({x: s.t - now, y: read(s)}));

/** Each view maps samples to series; the page offers only the views the backend's data supports. */
const VIEWS = {
  temp: {label: 'PWM / 溫度', needs: () => true, build(samples, now, view) {
    // One line per probe ever seen in the window; a probe that drops out leaves a gap until it answers again.
    const probeIds = [...new Set(samples.flatMap(s => Object.keys(s.probes)))].sort();
    const temperature = probeIds.length
      ? probeIds.map((id, index) => ({
        axis: 'right', color: GROUP_COLORS[(index + 1) % GROUP_COLORS.length], points: pick(samples, now, s => s.probes[id]),
      }))
      : [{axis: 'right', color: SERIES_COLORS.right, points: pick(samples, now, s => s.temp)}];
    return {
      series: [{axis: 'left', color: SERIES_COLORS.duty, points: pick(samples, now, s => s.duty)}, ...temperature],
      axes: {x: {label: '秒（相對現在）', range: [-WINDOW_S, 0]}, left: {label: 'PWM %', range: [0, 100]}, right: {label: '°C'}},
    };
  }},
  fg: {label: 'PWM / FG', needs: view => view.fans.length > 0, build(samples, now, view) {
    return {
      series: view.fans.map((fan, index) => ({
        axis: 'right', color: GROUP_COLORS[index === 0 ? 1 : 2], points: pick(samples, now, s => s.fg[fan.id]),
      })).concat({axis: 'left', color: SERIES_COLORS.duty, points: pick(samples, now, s => s.duty)}),
      axes: {x: {label: '秒（相對現在）', range: [-WINDOW_S, 0]}, left: {label: 'PWM %', range: [0, 100]}, right: {label: 'FG Hz', zero: true}},
    };
  }},
  xy: {label: 'PWM → FG', needs: view => view.fans.length > 0, build(samples, now, view) {
    const groups = [...new Set(samples.map(s => s.group))];
    return {
      series: groups.flatMap(group => view.fans.map((fan, index) => ({
        axis: 'left', color: GROUP_COLORS[group % GROUP_COLORS.length], marker: index === 0 ? 'circle' : 'square',
        points: samples.filter(s => s.group === group).map(s => ({x: s.duty, y: s.fg[fan.id]})),
      }))),
      axes: {x: {label: 'PWM %', range: [0, 100]}, left: {label: 'FG Hz', zero: true}},
    };
  }},
};

export function mountLive(root, model) {
  const canvas = h('canvas', {class: 'chart'});
  let active = 'temp';
  const views = segmented(Object.entries(VIEWS).map(([value, {label}]) => ({value, label})), value => { active = value; views.set(value); paint(); });
  views.set(active);
  root.append(
    h('div', {class: 'row'}, views.el, button('換色', () => model.newGroup()), button('清空', () => model.clear())),
    canvas,
  );

  function paint() {
    const view = model.view.get();
    if (!view) return;
    if (!VIEWS[active].needs(view)) active = 'temp';
    views.set(active);
    const samples = model.samples.items();
    const now = performance.now() / 1000;
    const recent = active === 'xy' ? samples : samples.filter(s => now - s.t <= WINDOW_S);
    drawChart(canvas, VIEWS[active].build(recent, now, view));
  }
  const frame = () => { paint(); requestAnimationFrame(frame); };
  requestAnimationFrame(frame);
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', paint);
}
