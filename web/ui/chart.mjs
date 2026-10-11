/**
 * Canvas chart: any number of series on a left (and optional right) axis.
 * series: {axis: 'left'|'right', color, points: [{x, y}], marker?: 'circle'|'square'|null}
 * axes:   {x: {label, range?}, left: {label, range?, zero?}, right?: {label, range?, zero?}}
 * A series draws a line when marker is null, otherwise markers only. Colours come from CSS tokens.
 * Optional: series {band: true, alpha} draws a filled min–max envelope from points {x, lo, hi}; series {dash, width, over: {limit, color}} (segments beyond ±limit are redrawn in the
 * alert colour); axes.x.ticks/format override the x tick positions and labels; axes.x.hidden drops the x ticks/label (stacked panels); spec {hlines: [{axis, y, color, dash, label}], vlines: [{x, color, label}]}.
 */
export const ALERT_COLOR = '#d62728';
export const GROUP_COLORS = ['#0173B2', '#DE8F05', '#029E73', '#CC78BC', '#CA9161', '#949494'];

function niceTicks(min, max, count = 5) {
  if (!(max > min)) return [min];
  const raw = (max - min) / count;
  const magnitude = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 5, 10].map(m => m * magnitude).find(s => s >= raw);
  const ticks = [];
  for (let v = Math.ceil(min / step) * step; v <= max + step * 1e-9; v += step) ticks.push(Number(v.toPrecision(12)));
  return ticks;
}

function extent(series, axis, key, zero = false) {
  let lo = Infinity;
  let hi = -Infinity;
  for (const s of series) {
    if (s.axis !== axis) continue;
    for (const p of s.points) for (const v of s.band && key === 'y' ? [p.lo, p.hi] : [p[key]]) if (v != null) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  }
  if (lo === Infinity) return [0, 1];
  if (zero) lo = Math.min(0, lo);
  const pad = (hi - lo || 1) * 0.08;
  return [lo - pad, hi + pad];
}

function marker(ctx, shape, x, y, color) {
  ctx.fillStyle = color;
  ctx.strokeStyle = color;
  ctx.beginPath();
  if (shape === 'square') {
    ctx.rect(x - 3, y - 3, 6, 6);
    ctx.stroke();
  } else {
    ctx.arc(x, y, 2.6, 0, Math.PI * 2);
    ctx.fill();
  }
}

export function drawChart(canvas, spec) {
  const {series, axes} = spec;
  const style = getComputedStyle(canvas);
  const ink = style.getPropertyValue('--mut').trim() || '#666';
  const grid = style.getPropertyValue('--grid').trim() || '#ddd';
  const ratio = window.devicePixelRatio || 1;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const box = {l: 52, r: axes.right ? 52 : 14, t: 12, b: axes.x.hidden ? 8 : 34};
  const w = width - box.l - box.r;
  const h = height - box.t - box.b;
  const xr = axes.x.range || extent(series, 'left', 'x');
  const yr = {left: axes.left.range || extent(series, 'left', 'y', axes.left.zero), right: axes.right ? axes.right.range || extent(series, 'right', 'y', axes.right.zero) : null};
  const px = x => box.l + ((x - xr[0]) / (xr[1] - xr[0])) * w;
  const py = (axis, y) => box.t + h - ((y - yr[axis][0]) / (yr[axis][1] - yr[axis][0])) * h;

  ctx.font = '11px ui-monospace, monospace';
  ctx.lineWidth = 1;
  ctx.fillStyle = ink;
  ctx.strokeStyle = grid;
  ctx.textAlign = 'right';
  for (const t of niceTicks(...yr.left)) {
    ctx.beginPath(); ctx.moveTo(box.l, py('left', t)); ctx.lineTo(box.l + w, py('left', t)); ctx.stroke();
    ctx.fillText(String(t), box.l - 6, py('left', t) + 4);
  }
  if (yr.right) {
    ctx.textAlign = 'left';
    for (const t of niceTicks(...yr.right)) ctx.fillText(String(t), box.l + w + 6, py('right', t) + 4);
  }
  ctx.textAlign = 'center';
  if (!axes.x.hidden) {
    for (const t of axes.x.ticks || niceTicks(...xr)) ctx.fillText(axes.x.format ? axes.x.format(t) : String(t), px(t), box.t + h + 16);
    ctx.fillText(axes.x.label, box.l + w / 2, height - 4);
  }
  ctx.save(); ctx.translate(12, box.t + h / 2); ctx.rotate(-Math.PI / 2); ctx.fillText(axes.left.label, 0, 0); ctx.restore();
  if (axes.right) { ctx.save(); ctx.translate(width - 8, box.t + h / 2); ctx.rotate(Math.PI / 2); ctx.fillText(axes.right.label, 0, 0); ctx.restore(); }

  ctx.save();
  ctx.beginPath(); ctx.rect(box.l, box.t, w, h); ctx.clip();
  for (const line of spec.hlines || []) {
    const y = py(line.axis || 'left', line.y);
    ctx.strokeStyle = line.color; ctx.setLineDash(line.dash || [6, 4]); ctx.lineDashOffset = line.dashOffset || 0; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(box.l, y); ctx.lineTo(box.l + w, y); ctx.stroke();
    if (line.label) { ctx.fillStyle = line.color; ctx.textAlign = 'left'; ctx.fillText(line.label, box.l + 4 + (line.dx || 0), y - 3); }
  }
  for (const line of spec.vlines || []) {
    ctx.strokeStyle = line.color; ctx.setLineDash([2, 3]); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(px(line.x), box.t); ctx.lineTo(px(line.x), box.t + h); ctx.stroke();
  }
  ctx.setLineDash([]);
  ctx.lineDashOffset = 0;
  for (const s of series) drawSeries(ctx, s, px, py);
  ctx.restore();
}

/** Min–max envelope: s.band with points {x, lo, hi}, filled translucent; a null lo/hi breaks the band. */
function drawBand(ctx, s, px, py) {
  ctx.fillStyle = s.color;
  ctx.globalAlpha = s.alpha ?? 0.22;
  let run = [];
  const flush = () => {
    if (run.length > 1) {
      ctx.beginPath();
      run.forEach((p, index) => (index ? ctx.lineTo(px(p.x), py(s.axis, p.hi)) : ctx.moveTo(px(p.x), py(s.axis, p.hi))));
      for (let index = run.length - 1; index >= 0; index -= 1) ctx.lineTo(px(run[index].x), py(s.axis, run[index].lo));
      ctx.closePath();
      ctx.fill();
    }
    run = [];
  };
  for (const p of s.points) { if (p.lo == null || p.hi == null) flush(); else run.push(p); }
  flush();
  ctx.globalAlpha = 1;
}

function drawSeries(ctx, s, px, py) {
  if (s.band) { drawBand(ctx, s, px, py); return; }
  ctx.lineWidth = s.width || 1.6;
  ctx.strokeStyle = s.color;
  ctx.setLineDash(s.dash || []);
  let pen = false;
  ctx.beginPath();
  for (const p of s.points) {
    if (p.y == null) { pen = false; continue; }
    const x = px(p.x);
    const y = py(s.axis, p.y);
    if (s.marker) marker(ctx, s.marker, x, y, s.color);
    else if (pen) ctx.lineTo(x, y);
    else { ctx.moveTo(x, y); pen = true; }
  }
  if (!s.marker) ctx.stroke();
  if (!s.over || s.marker) return;
  ctx.strokeStyle = s.over.color || ALERT_COLOR;
  ctx.setLineDash([]);
  ctx.beginPath();
  s.points.forEach((p, index) => {
    const q = s.points[index - 1];
    if (index === 0 || p.y == null || q?.y == null || (Math.abs(p.y) <= s.over.limit && Math.abs(q.y) <= s.over.limit)) return;
    ctx.moveTo(px(q.x), py(s.axis, q.y));
    ctx.lineTo(px(p.x), py(s.axis, p.y));
  });
  ctx.stroke();
}
