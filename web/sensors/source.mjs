import {createPoller} from '../core/poll.mjs';
import {rowsFromHistory} from '../ui/decimate.mjs';
import {timeWindow} from '../ui/controls.mjs';

const LIVE_POINTS = 60; // per 250 ms poll: 240 points/s, enough for 800 Hz data with its envelope
const BACKFILL_POINTS = 600;
const LIVE_WINDOW_S = 3600; // the cursor, not the window, decides what a live poll returns

/**
 * Keeps a history store filled from a `…/history` endpoint (IMU observer and power monitor share
 * its shape): one backfill sized to the chart's time window, then cursor-based polls that return only
 * newer rows. A different `source_id` (service restarted) or a Pi clock that went backwards (reboot)
 * discards everything and backfills again, and a longer time window triggers a fresh backfill.
 */
export function createHistorySource({api, path, params = () => ({}), ids = null, store, clock, intervalMs = 250}) {
  let sourceId = null;
  let lastServer = -Infinity;
  let cursor = null;
  let covered = 0;
  const listeners = new Set();

  const url = extra => `${path}?${new URLSearchParams({...params(), ...extra})}`;
  const seriesOf = reply => ids ?? reply.axes ?? reply.channels; // `ids` fixes the series order the chart uses

  function observe(reply) {
    clock.observe(reply.server_monotonic, performance.now() / 1000);
    lastServer = reply.server_monotonic;
    cursor = reply.cursor ?? cursor;
  }

  function restart() {
    store.clear();
    clock.reset();
    sourceId = null;
    cursor = null;
    covered = 0;
  }

  async function backfill(windowS) {
    const reply = await api.get(url({window: windowS, max_points: BACKFILL_POINTS}));
    store.replace(rowsFromHistory(reply, seriesOf(reply)));
    clock.reset();
    sourceId = reply.source_id;
    covered = windowS;
    observe(reply);
    listeners.forEach(listener => listener(reply));
  }

  async function task() {
    if (sourceId === null || timeWindow.get() > covered) {
      await backfill(Math.max(timeWindow.get(), 60));
      return null;
    }
    const reply = await api.get(url({window: LIVE_WINDOW_S, max_points: LIVE_POINTS, ...(cursor == null ? {} : {since: cursor})}));
    if (reply.source_id !== sourceId || reply.server_monotonic < lastServer - 1) {
      restart();
      await backfill(Math.max(timeWindow.get(), 60));
      return null;
    }
    store.append(rowsFromHistory(reply, seriesOf(reply)));
    observe(reply);
    listeners.forEach(listener => listener(reply));
    return reply;
  }

  const poller = createPoller(task, intervalMs);
  return {
    poller,
    start: () => poller.start(),
    stop: () => poller.stop(),
    /** Reload from scratch (after a signal or setting changed under the chart). */
    reload() { restart(); },
    onReply(listener) { listeners.add(listener); return () => listeners.delete(listener); },
  };
}
