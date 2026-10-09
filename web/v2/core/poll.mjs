import {createStore} from './store.mjs';

/** Hidden tabs stop polling (the backend serves one shared status; nobody is looking at it). */
export const pageVisible = () => typeof document === 'undefined' || !document.hidden;

/** Run `callback` as soon as the tab becomes visible again; returns the unsubscribe function. */
export function onBecameVisible(callback) {
  if (typeof document === 'undefined') return () => {};
  const handler = () => { if (!document.hidden) callback(); };
  document.addEventListener('visibilitychange', handler);
  return () => document.removeEventListener('visibilitychange', handler);
}

/**
 * Sequential poller: the next request starts `intervalMs` after the previous one *finished*, so a
 * slow backend is never hammered. The store holds {value, error, at} — the last good value is kept
 * while `error` says why the newest attempt failed.
 */
export function createPoller(task, intervalMs) {
  const store = createStore({value: null, error: null, at: null});
  let timer;
  let stopped = false;
  let unsubscribe = () => {};
  async function tick() {
    clearTimeout(timer);
    if (pageVisible()) {
      try {
        store.set({value: await task(), error: null, at: performance.now()});
      } catch (error) {
        store.set({...store.get(), error: error.message || '讀取失敗'});
      }
    }
    if (!stopped) timer = setTimeout(tick, intervalMs);
  }
  return {
    store,
    start() {
      stopped = false;
      unsubscribe = onBecameVisible(() => { if (!stopped) tick(); });
      tick();
    },
    stop() { stopped = true; clearTimeout(timer); unsubscribe(); },
  };
}
