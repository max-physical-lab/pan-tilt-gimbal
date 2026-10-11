import {compactRows} from './decimate.mjs';

/**
 * Chronological envelope rows with bounded memory: the newest `fineSeconds` stay as received, older
 * rows are folded to one per `coarseSeconds`, and anything beyond `retainSeconds` is dropped.
 */
export function createHistoryStore({fineSeconds = 60, coarseSeconds = 1, retainSeconds = 3600} = {}) {
  let rows = [];
  let compactedAt = -Infinity;

  function compact() {
    const newest = rows.at(-1)?.t;
    if (newest == null || newest - compactedAt < 5) return;
    rows = compactRows(rows, newest - fineSeconds, coarseSeconds);
    const floor = newest - retainSeconds;
    if (rows[0].t < floor) rows = rows.filter(row => row.t >= floor);
    compactedAt = newest;
  }

  return {
    rows: () => rows,
    newest: () => rows.at(-1)?.t ?? null,
    clear() { rows = []; compactedAt = -Infinity; },
    /** Replace everything with a (longer, coarser) backfill. */
    replace(next) { rows = next.slice(); compactedAt = -Infinity; compact(); },
    /** Add only rows newer than what is held; returns how many were taken. */
    append(next) {
      const newest = rows.at(-1)?.t ?? -Infinity;
      const fresh = next.filter(row => row.t > newest);
      if (fresh.length) { rows.push(...fresh); compact(); }
      return fresh.length;
    },
  };
}
