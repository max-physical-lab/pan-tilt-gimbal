/**
 * Pure helpers for envelope time series (no DOM, testable under node).
 * A row is {t, m: [...], lo: [...], hi: [...]}: one mean/min/max per series at time t, null where the
 * series was not measured. Reducing rows keeps each bucket's extremes, so a spike survives zooming out.
 */

/** Merge consecutive rows into one: mean of means, lowest lo, highest hi, mean time. */
export function mergeRows(rows) {
  const width = rows[0].m.length;
  const out = {t: rows.reduce((sum, row) => sum + row.t, 0) / rows.length, m: [], lo: [], hi: []};
  for (let index = 0; index < width; index += 1) {
    let total = 0;
    let count = 0;
    let lo = null;
    let hi = null;
    for (const row of rows) {
      if (row.m[index] == null) continue;
      total += row.m[index];
      count += 1;
      lo = lo == null ? row.lo[index] : Math.min(lo, row.lo[index]);
      hi = hi == null ? row.hi[index] : Math.max(hi, row.hi[index]);
    }
    out.m.push(count ? total / count : null);
    out.lo.push(lo);
    out.hi.push(hi);
  }
  return out;
}

/** Rows older than `cutoff` collapsed to one row per `bucketSeconds`; newer rows are untouched. */
export function compactRows(rows, cutoff, bucketSeconds) {
  const out = [];
  let group = [];
  let bucket = null;
  const flush = () => { if (group.length) out.push(group.length === 1 ? group[0] : mergeRows(group)); group = []; };
  let index = 0;
  for (; index < rows.length && rows[index].t < cutoff; index += 1) {
    const key = Math.floor(rows[index].t / bucketSeconds);
    if (key !== bucket) { flush(); bucket = key; }
    group.push(rows[index]);
  }
  flush();
  for (; index < rows.length; index += 1) out.push(rows[index]);
  return out;
}

/**
 * At most `buckets` points {x, y, lo, hi} for series `index` over [from, to] (row times, already
 * shifted to the caller's axis by `shift`). A gap longer than `maxGap` seconds becomes a null point
 * so the line breaks instead of crossing a restart or a lost link.
 */
export function envelopePoints(rows, index, {from, to, buckets, shift = 0, maxGap = Infinity}) {
  const span = to - from;
  const picked = rows.filter(row => row.t + shift >= from && row.t + shift <= to);
  if (!picked.length || !(span > 0)) return [];
  const groups = new Map();
  for (const row of picked) {
    const key = Math.min(buckets - 1, Math.floor(((row.t + shift - from) / span) * buckets));
    if (!groups.has(key)) groups.set(key, []);
    groups.get(key).push(row);
  }
  const points = [];
  let previous = null;
  for (const [, members] of [...groups.entries()].sort((a, b) => a[0] - b[0])) {
    const merged = members.length === 1 ? members[0] : mergeRows(members);
    const x = merged.t + shift;
    if (previous != null && x - previous > maxGap) points.push({x: (x + previous) / 2, y: null, lo: null, hi: null});
    points.push({x, y: merged.m[index], lo: merged.lo[index], hi: merged.hi[index]});
    previous = x;
  }
  return points;
}

/** The history reply as rows for the series `ids` (a missing series stays null). */
export function rowsFromHistory(reply, ids) {
  return reply.t.map((t, at) => ({
    t,
    m: ids.map(id => reply.series[id]?.mean[at] ?? null),
    lo: ids.map(id => reply.series[id]?.min[at] ?? null),
    hi: ids.map(id => reply.series[id]?.max[at] ?? null),
  }));
}
