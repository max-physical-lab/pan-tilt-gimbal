import {createGimbalControlApiClient} from '../core/control-client.mjs';
import {createStore} from '../core/store.mjs';
import {createControlStatusRefreshCoordinator} from './pose-controls.mjs';
import {buildSnapshot, withAge} from './snapshot.mjs';
import {onBecameVisible, pageVisible} from '../core/poll.mjs';

const POLL_MS = 700;
const AGE_TICK_MS = 250;
const STATUS_TIMEOUT_MS = 2500;

/**
 * The page's single source of truth: a polled snapshot, a serialised action runner and a notice.
 * `run` guarantees: one mutation at a time, a fresh status read after every one, and
 * no confirmation shown until that read has landed.
 */
export function createMotorModel() {
  const api = createGimbalControlApiClient();
  const snapshot = createStore(buildSnapshot({}));
  const busy = createStore(false);
  const notice = createStore(null);
  let base = snapshot.get();
  let revision = 0;
  let cyclePending = false;
  let cycleSettled = Promise.resolve();
  let timer;
  let ageTimer;
  let unsubscribeVisible = () => {};

  const show = (text, tone = 'info') => notice.set({text, tone, at: Date.now()});

  const coordinator = createControlStatusRefreshCoordinator({
    load: () => Promise.allSettled([
      api.call('/api/status', {}, STATUS_TIMEOUT_MS),
      api.call('/api/motion/position/path/status', {}, STATUS_TIMEOUT_MS),
    ]),
    apply([status, path]) {
      if (status.status !== 'fulfilled') {
        base = buildSnapshot({});
        snapshot.set(base);
        return;
      }
      api.observeStatus(status.value);
      revision += 1;
      base = buildSnapshot({status: status.value, path: path.status === 'fulfilled' ? path.value : null, receivedAtMs: performance.now()});
      snapshot.set(withAge(base));
    },
  });

  async function run(task, success = '完成') {
    if (cyclePending) {
      show('目前操作仍在確認狀態，請稍候再試。', 'warning');
      return false;
    }
    let release;
    cycleSettled = new Promise(resolve => { release = resolve; });
    cyclePending = true;
    coordinator.invalidate();
    busy.set(true);
    let ok = false;
    let message = success;
    let tone = 'info';
    try {
      const result = await task();
      message = typeof result === 'string' ? result : success;
      ok = true;
    } catch (error) {
      message = error.message || '操作失敗';
      tone = 'error';
    } finally {
      busy.set(false);
      coordinator.invalidate();
      try {
        await coordinator.refresh();
        show(message, tone);
      } finally {
        cyclePending = false;
        release();
      }
    }
    return ok;
  }

  return {
    call: api.call,
    api,
    snapshot,
    busy,
    notice,
    show,
    run,
    refresh: () => coordinator.refresh(),
    isActionPending: () => cyclePending,
    waitForAction: async () => { while (cyclePending) await cycleSettled; },
    revision: () => revision,
    start() {
      const poll = async () => {
        clearTimeout(timer);
        if (pageVisible()) await coordinator.refresh().catch(() => {});
        timer = setTimeout(poll, POLL_MS);
      };
      unsubscribeVisible = onBecameVisible(poll);
      poll();
      ageTimer = setInterval(() => snapshot.set(withAge(base)), AGE_TICK_MS);
    },
    stop() { clearTimeout(timer); clearInterval(ageTimer); unsubscribeVisible(); },
  };
}
