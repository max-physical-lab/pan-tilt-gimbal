import {buildLatestPoseRetargetRequest, buildPosePathRequest} from './pose-controls.mjs';
import {createStore} from '../core/store.mjs';
import {AXIS_IDS, AXIS_NAMES} from './snapshot.mjs';
import {poseGates} from './pose-gates.mjs';

// Both axes share one model: no angle bound around the captured pose (Pan has a slip ring).
const REFERENCE_BOUNDS = {1: {minimum_angle_deg: null, maximum_angle_deg: null}, 2: {minimum_angle_deg: null, maximum_angle_deg: null}};
const PATH_WAIT_MS = 8000; // the panel's proxy gives an answer up after 8 s, so waiting longer here would only hide that
const post = (model, path, body, timeoutMs) => model.call(path, {method: 'POST', body: JSON.stringify(body)}, timeoutMs);

/**
 * Mode B: capture a reference pose, then fly to a target at a chosen speed scale (1/T_ref) and
 * update rate. Every action re-checks the gates against the newest snapshot before sending.
 * `transition` names the multi-step change in progress so the mode label can say so.
 */
export function createPoseController({model, speed}) {
  const transition = createStore(null);

  function requireReady(what) {
    const snapshot = model.snapshot.get();
    if (!snapshot.fresh) throw new Error(`位置狀態已過期，${what}。`);
    if (!snapshot.powerOn || AXIS_IDS.some(id => snapshot.axes[id]?.online !== true || snapshot.axes[id]?.can_enabled !== true)) {
      throw new Error(`兩軸電源、連線和 CAN 保持狀態須正常，${what}。`);
    }
    return snapshot;
  }

  function checkTargets({pan, tilt}) {
    if (![pan, tilt].every(Number.isFinite)) throw new Error('Pan 與 Tilt 目標必須是有效數值。');
    for (const [id, value] of [[1, pan], [2, tilt]]) {
      const range = model.snapshot.get().motion[id]?.position_range_degrees || {};
      if ((Number.isFinite(range.minimum) && value < range.minimum) || (Number.isFinite(range.maximum) && value > range.maximum)) {
        throw new Error(`${AXIS_NAMES[id]} 目標超出目前軟體行程範圍。`);
      }
    }
  }

  async function stopBothAxes() {
    for (const id of AXIS_IDS) speed.revoke(id);
    const results = await Promise.allSettled(AXIS_IDS.map(async id => {
      await speed.inFlight(id)?.catch(() => {});
      return post(model, '/api/motor/stop', {node_id: id});
    }));
    if (results.some(item => item.status === 'rejected' || item.value?.status !== 'ok')) {
      throw new Error('未能確認兩軸速度命令已停止；姿態參考尚未擷取。請查看最新狀態後重試。');
    }
  }

  /** Switch to pose mode: revoke speed intent synchronously, then confirm both axes stopped. */
  async function enter() {
    transition.set('entering_position');
    const ok = await model.run(stopBothAxes, '兩軸速度意圖已清除並送出停止命令；可擷取姿態參考');
    transition.set(ok ? 'position_stopped' : 'position_stop_unconfirmed');
    return ok;
  }

  async function capture() {
    transition.set('capturing_position');
    const ok = await model.run(async () => {
      const snapshot = requireReady('未擷取參考位置');
      const gate = poseGates(snapshot, false);
      if (gate.active || gate.faulted) throw new Error('姿態路徑正在執行或控制器回報故障；未擷取參考位置。');
      const done = [];
      try {
        await stopBothAxes();
        for (const id of AXIS_IDS) {
          await post(model, '/api/motion/position/reference', {node_id: id, ...REFERENCE_BOUNDS[id]});
          done.push(id);
        }
      } catch (error) {
        for (const id of done.reverse()) await post(model, '/api/motion/position/release', {node_id: id}).catch(() => {});
        throw error;
      }
    }, '已擷取兩軸參考位置；目標角度以這個位置為 0°');
    transition.set(ok ? null : 'position_capture_unconfirmed');
    return ok;
  }

  async function release() {
    transition.set('releasing_position');
    const ok = await model.run(async () => {
      const snapshot = model.snapshot.get();
      const gate = poseGates(snapshot, false);
      if (!snapshot.fresh) throw new Error('位置狀態已過期，未解除位置參考。');
      if (gate.active) throw new Error('路徑尚未停穩，不能解除位置參考。');
      if (!gate.canRelease || gate.faulted) throw new Error('兩軸尚未回報 ready／settled 或仍有故障，未解除位置參考。');
      for (const id of AXIS_IDS) {
        if (snapshot.motion[id]?.reference_captured === true) await post(model, '/api/motion/position/release', {node_id: id});
      }
    }, '位置參考已解除，回到分軸速度控制');
    transition.set(ok ? null : 'position_release_unconfirmed');
    return ok;
  }

  /** Send a path request after re-checking readiness against the newest snapshot (busy ignored: we are the busy one). */
  const sendPath = ({what, label, request, success, check}) => model.run(async () => {
    const snapshot = requireReady(what);
    check(snapshot, poseGates(snapshot, false));
    const result = await post(model, '/api/motion/position/path', {...request, wait_seconds: PATH_WAIT_MS / 1000}, PATH_WAIT_MS);
    if (result.status === 'blocked') throw new Error(`控制服務未接受${label}：${result.reason || '請查看診斷狀態。'}`);
  }, success);

  return {
    transition,
    enter,
    capture,
    release,
    move({pan, tilt, tRef, rate}) {
      return sendPath({what: '未送出移動命令', label: '姿態路徑', request: buildPosePathRequest({panDegrees: pan, tiltDegrees: tilt, tRefSeconds: tRef, updateRateHz: rate}), success: '雙軸姿態目標已交由 Pi 規劃器處理', check: (snapshot, gate) => {
        if (snapshot.capabilities.t_ref_path_scaling !== true) throw new Error('控制服務尚未確認支援 T_ref 姿態路徑，未送出移動命令。');
        if (!gate.captured) throw new Error('請先擷取兩軸位置參考點。');
        if (!gate.canMove) throw new Error('姿態路徑或軸狀態尚未就緒／已故障；未送出移動命令。');
        if (![tRef, rate].every(Number.isFinite) || tRef <= 0) throw new Error('T_ref 必須是大於 0 的有效數值。');
        checkTargets({pan, tilt});
      }});
    },
    retarget({pan, tilt}) {
      return sendPath({what: '未送出替換目標', label: '替換目標', request: buildLatestPoseRetargetRequest({panDegrees: pan, tiltDegrees: tilt}), success: '已替換為最新雙軸目標；新軌跡未套用 T_ref', check: (snapshot, gate) => {
        if (!gate.canRetarget) throw new Error('只有雙軸姿態路徑執行中才能替換目標；若路徑已停穩，請重新開始。');
        checkTargets({pan, tilt});
      }});
    },
    cancel: () => model.run(() => post(model, '/api/motion/position/path', {action: 'cancel'}), '已要求雙軸平滑停止'),
  };
}
