import {createStore} from './store.mjs';

/**
 * Sequential poller: the next request starts `intervalMs` after the previous one *finished*, so a
 * slow backend is never hammered. The store holds {value, error, at} — the last good value is kept
 * while `error` says why the newest attempt failed.
 */
export function createPoller(task, intervalMs) {
  const store = createStore({value: null, error: null, at: null});
  let timer;
  let stopped = false;
  async function tick() {
    try {
      store.set({value: await task(), error: null, at: performance.now()});
    } catch (error) {
      store.set({...store.get(), error: error.message || '讀取失敗'});
    }
    if (!stopped) timer = setTimeout(tick, intervalMs);
  }
  return {
    store,
    start() { stopped = false; tick(); },
    stop() { stopped = true; clearTimeout(timer); },
  };
}
