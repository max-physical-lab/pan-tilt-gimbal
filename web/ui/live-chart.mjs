import {h} from './dom.mjs';
import {button, timeAxis, timeWindow} from './controls.mjs';
import {drawChart} from './chart.mjs';
import {legend} from './legend.mjs';
import {envelopePoints} from './decimate.mjs';

const REDRAW_MS = 50; // the x axis is "seconds before now", so the picture moves even between data
const MIN_GAP_S = 1.5;

/**
 * A rolling chart of envelope rows (see decimate.mjs): translucent min–max band plus mean line per
 * series, a legend that hides series, a pause button, and a latest-value readout. The caller feeds
 * `store`; `clock.offset()` maps the rows' source times onto this browser's clock.
 * series: [{id, label, color}]
 */
export function createLiveChart({title, unit, series, store, clock, format = value => value.toFixed(2), height = 220, zero = false}) {
  let axisLabel = unit;
  let formatValue = format;
  const canvas = h('canvas', {class: 'chart'});
  canvas.style.height = `${height}px`;
  const readout = h('span', {class: 'v small'}, '等待資料…');
  const pause = button('暫停', () => {
    frozenAt = frozenAt == null ? performance.now() / 1000 : null;
    pause.textContent = frozenAt == null ? '暫停' : '繼續';
    redraw();
  });
  const picker = legend(series.map(({id, label, color}) => ({id, label, color})), () => redraw());
  const heading = h('div', {class: 'row'}, h('h2', {}, title), readout, pause);
  const el = h('section', {class: 'card'}, heading, picker.el, canvas);
  let frozenAt = null;
  let frame = 0;

  function draw() {
    const windowS = timeWindow.get();
    const now = frozenAt ?? performance.now() / 1000;
    const shift = clock.offset() - now;
    const visible = picker.get();
    const rows = store.rows();
    const buckets = Math.max(60, Math.floor((canvas.clientWidth || 600) / 2));
    const lines = [];
    series.forEach(({id, color}, index) => {
      if (!visible.has(id)) return;
      const points = envelopePoints(rows, index, {from: -windowS, to: 0, buckets, shift, maxGap: Math.max(MIN_GAP_S, windowS / 60)});
      lines.push({axis: 'left', color, band: true, points: points.map(({x, lo, hi}) => ({x, lo, hi}))});
      lines.push({axis: 'left', color, width: 1.6, points: points.map(({x, y}) => ({x, y}))});
    });
    drawChart(canvas, {series: lines, axes: {x: timeAxis(windowS), left: {label: axisLabel, zero}}});
    const latest = rows.at(-1);
    readout.textContent = latest ? series.map(({label}, index) => `${label} ${latest.m[index] == null ? '—' : formatValue(latest.m[index])}`).join('　') : '等待資料…';
  }

  function redraw() {
    if (frame) return;
    frame = requestAnimationFrame(() => { frame = 0; draw(); });
  }

  timeWindow.subscribe(redraw);
  new ResizeObserver(redraw).observe(canvas);
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', redraw);
  setInterval(() => { if (!document.hidden && frozenAt == null) redraw(); }, REDRAW_MS);
  return {
    el,
    redraw,
    hasData: () => store.rows().length > 0,
    /** The same chart showing another quantity (the caller reloads the store). */
    setUnit(label, nextFormat) { axisLabel = label; formatValue = nextFormat ?? formatValue; redraw(); },
  };
}
