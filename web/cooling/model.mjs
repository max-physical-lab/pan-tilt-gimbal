import {createApi, latestWins} from '../core/api.mjs';
import {openStream} from '../core/stream.mjs';
import {createRing, createStore} from '../core/store.mjs';

export const SAMPLE_CAPACITY = 36000; // one hour of the 10 Hz stream (the longest shared chart window)

/** Everything a cooling page knows: latest view, link state, sample history, and its commands. */
export function createCoolingModel(kind, {base = '', api = createApi(base)} = {}) {
  const path = action => `/api/cooling/${kind}/${action}`;
  const view = createStore(null);
  const link = createStore('connecting');
  const error = createStore(null);
  const samples = createRing(SAMPLE_CAPACITY);
  let group = 0;
  let stream;

  /** Server-kept history: older points arrive with their age, so they land on this page's own clock. */
  async function loadHistory() {
    try {
      const history = await api.get(`${path('history')}?window=${SAMPLE_CAPACITY / 10}&max_points=900`);
      const now = performance.now() / 1000;
      for (const point of history.samples) {
        samples.push({t: now - point.age, group: 0, duty: point.duty, requested: point.requested, temp: point.temp, power: point.power, fg: point.fg});
      }
    } catch {
      // No history (older backend, or unreachable): the page simply starts filling from now.
    }
  }

  function ingest(frame) {
    if (frame.status !== 'ok') return error.set(frame.message || '後端回報錯誤');
    const cooling = frame.cooling;
    error.set(null);
    view.set(cooling);
    samples.push({
      t: performance.now() / 1000,
      group,
      duty: cooling.duty_percent,
      requested: cooling.requested_duty_percent,
      temp: cooling.temperature_c,
      power: cooling.power_w,
      fg: Object.fromEntries(cooling.fans.map(fan => [fan.id, fan.fg_hz])),
    });
    return undefined;
  }

  const send = async (action, body) => {
    try {
      view.set((await api.post(path(action), body)).cooling);
      error.set(null);
    } catch (failure) {
      error.set(failure.message);
    }
  };
  const sendDuty = latestWins(
    value => api.post(path('duty'), {duty_percent: value}).then(result => view.set(result.cooling)),
    failure => error.set(failure.message),
  );

  return {
    kind, view, link, error, samples,
    async start() {
      await loadHistory();
      stream = openStream(base + path('stream'), {onMessage: ingest, onState: link.set});
    },
    stop() { stream?.close(); },
    setMode: mode => send('mode', {mode}),
    setDuty: sendDuty,
    saveSettings: settings => send('settings', settings),
    newGroup() { group += 1; },
    clear() { samples.clear(); group = 0; },
  };
}
