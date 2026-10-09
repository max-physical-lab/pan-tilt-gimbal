import {axisReadbackPresentation, bestEffortStopOutcome, confirmFreshReadback} from '/gimbal_control_interlocks.mjs';
import {createAxisStopRequestQueue} from '/gimbal_stop_requests.mjs';
import {createStore} from '../core/store.mjs';
import {AXIS_IDS} from './snapshot.mjs';

const QUEUED = '停止已排入佇列；本軸角速度輸入已鎖定，等待停止結果。';
const RUNNING = '停止進行中；本軸角速度輸入已鎖定，等待停止後狀態。';
const UNCONFIRMED = '停止後的本軸狀態仍未確認；角速度控制保持鎖定，請按「停止」重試。';

/**
 * Stop is best-effort and always available: it queues behind any mutation in flight, locks the
 * axis's speed input until the stop *and* a fresh online readback are both confirmed, and keeps
 * it locked (with the reason) when either is missing.
 */
export function createStopController({model, speed}) {
  const interlock = createStore({});
  const setMessage = (id, text) => {
    const next = {...interlock.get()};
    if (text) next[id] = text;
    else delete next[id];
    interlock.set(next);
  };

  async function bestEffort(id) {
    await speed.inFlight(id)?.catch(() => {});
    const result = await model.call('/api/motor/stop', {method: 'POST', body: JSON.stringify({node_id: id})});
    const outcome = bestEffortStopOutcome(result);
    if (!outcome.accepted) throw new Error(outcome.message);
    return outcome.message;
  }

  async function submit(id) {
    const before = model.revision();
    let failure = null;
    const ok = await model.run(() => bestEffort(id).catch(error => { failure = error; throw error; }));
    if (!ok) throw failure || new Error('停止請求失敗，速度控制保持鎖定。');
    const confirmed = await confirmFreshReadback({
      check() {
        const snapshot = model.snapshot.get();
        const axis = snapshot.axes[id];
        const readback = axis ? axisReadbackPresentation({online: axis.online, error: axis.error, statusAgeSeconds: snapshot.ageSeconds}) : {kind: 'unavailable'};
        return model.revision() > before && readback.kind === 'current';
      },
      refresh: () => model.refresh().catch(() => {}),
    });
    if (!confirmed) throw new Error(UNCONFIRMED);
    return true;
  }

  const queue = createAxisStopRequestQueue({
    isActionPending: model.isActionPending,
    waitForAction: model.waitForAction,
    onAccepted(id, {queued}) {
      speed.revoke(id);
      setMessage(id, queued ? QUEUED : RUNNING);
      if (queued) model.show('停止已排入佇列，將在目前操作完成後送出。', 'warning');
    },
    submit,
  });

  function request(id) {
    const {promise} = queue.request(id);
    promise.then(() => {
      setMessage(id, '');
      model.show('停止請求已回應，本軸狀態已更新且在線；此狀態不代表機構已完全停穩。');
    }, error => {
      setMessage(id, `停止未確認：${error.message || '結果不明'}角速度控制已鎖定；再次按「停止」可重試。`);
      model.show(error.message || '停止請求失敗，結果未確認。', 'error');
    });
  }

  /**
   * Page hidden or closing: revoke every intent and, only if this page had commanded motion,
   * send keep-alive zero-speed requests. Sending them blindly would add failed writes (each one
   * counts toward the controller's escalation threshold) while a degraded link cannot honour them.
   */
  function emergencyStopAll() {
    const commanded = AXIS_IDS.some(id => speed.hasIntent(id));
    for (const id of AXIS_IDS) speed.revoke(id);
    if (commanded) model.api.emergencyStopAll();
  }

  return {request, emergencyStopAll, isBlocked: queue.isBlocked, interlock};
}
