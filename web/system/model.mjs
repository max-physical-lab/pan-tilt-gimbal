import {createApi} from '../core/api.mjs';
import {createPoller} from '../core/poll.mjs';
import {createStore} from '../core/store.mjs';
import {assessSystem} from './verdict.mjs';

const RTT_SAMPLES = 40;
const MEDIAN_OF = 5;
const settled = result => (result.status === 'fulfilled' ? result.value : null);

/** The page's data: independent pollers (all read-only) folded into one verdict store. */
export function createSystemModel() {
  const api = createApi('', {timeoutMs: 4000});
  const rtts = [];
  const display = createStore('waiting');
  const status = createPoller(() => api.get('/api/status'), 1000);
  const link = createPoller(async () => {
    const started = performance.now();
    const result = await api.get('/api/link');
    rtts.push(performance.now() - started);
    if (rtts.length > RTT_SAMPLES) rtts.shift();
    const recent = rtts.slice(-MEDIAN_OF).sort((a, b) => a - b);
    return {path: result.path, medianMs: recent[Math.floor(recent.length / 2)], history: [...rtts]};
  }, 3000);
  const releases = createPoller(async () => {
    const [panel, fan] = await Promise.allSettled([api.get('/api/diagnostics/local-release'), api.get('/api/fan/release')]);
    return {panel: settled(panel)?.release ?? null, fan: settled(fan)?.release ?? null};
  }, 15000);
  const cooling = createPoller(async () => {
    const [motor, host] = await Promise.allSettled(['motor', 'host'].map(kind => api.get(`/api/cooling/${kind}/status`)));
    return {motor: settled(motor)?.cooling ?? null, host: settled(host)?.cooling ?? null};
  }, 2000);
  const power = createPoller(() => api.get('/api/power-monitor/status'), 1000);
  const verdict = createStore(null);

  function recompute() {
    const s = status.store.get();
    const l = link.store.get();
    verdict.set(assessSystem({
      status: s.error ? null : s.value,
      link: {ok: !l.error && l.value != null, error: l.error, path: l.value?.path, medianMs: l.value?.medianMs},
      cooling: cooling.store.get().value,
      display: display.get(),
    }));
  }
  for (const source of [status.store, link.store, cooling.store, display]) source.subscribe(recompute);

  return {
    status: status.store, link: link.store, releases: releases.store, cooling: cooling.store, power: power.store, display, verdict,
    start() { for (const poller of [status, link, releases, cooling, power]) poller.start(); },
    stop() { for (const poller of [status, link, releases, cooling, power]) poller.stop(); },
  };
}
