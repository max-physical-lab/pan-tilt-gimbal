import {AXIS_IDS} from './snapshot.mjs';

const SAFE = new Set(['ready', 'settled']);
const FAULT = new Set(['fault', 'failed', 'error']);
const ACTIVE_PATH = new Set(['running', 'stopping', 'awaiting_encoder_settle']);

const every = (snapshot, test) => AXIS_IDS.every(id => test(snapshot.motion[id] || {}, snapshot.axes[id] || {}));

/** What the pose panel may do right now, and why not — one pure function of the snapshot. */
export function poseGates(snapshot, busy) {
  const motion = snapshot.motion;
  const referenced = AXIS_IDS.filter(id => motion[id]?.reference_captured === true);
  const captured = referenced.length === AXIS_IDS.length;
  const pathState = snapshot.path?.state;
  const active = ACTIVE_PATH.has(pathState);
  const retargetable = pathState === 'running' && Boolean(snapshot.path.path_id);
  // A motor power cycle clears a fault together with the references; the path keeps saying how it ended.
  const faulted = (referenced.length > 0 && FAULT.has(String(pathState || '').toLowerCase()))
    || AXIS_IDS.some(id => FAULT.has(String(motion[id]?.state || '').toLowerCase()));
  const axesReady = every(snapshot, (m, axis) => axis.online === true && axis.can_enabled === true);
  const motionReady = every(snapshot, m => m.reference_captured === true && SAFE.has(m.state));
  const settled = referenced.length > 0 && referenced.every(id => SAFE.has(motion[id]?.state));
  const live = snapshot.fresh && snapshot.powerOn && !busy;
  const caps = snapshot.capabilities;
  return {
    captured, active, retargetable, faulted, anyReference: referenced.length > 0, referencedCount: referenced.length,
    canCapture: live && axesReady && !active && !faulted && referenced.length === 0,
    canEditPlan: live && captured && !active,
    canEditTargets: live && captured && (!active || retargetable),
    canMove: live && axesReady && captured && caps.t_ref_path_scaling === true && motionReady && !active && !faulted,
    canRetarget: live && axesReady && captured && caps.latest_pose_retarget === true && retargetable && !faulted,
    canStop: active && !busy,
    canRelease: snapshot.fresh && !busy && referenced.length > 0 && !active && settled,
    text: poseText(snapshot, {captured, referenced, faulted, pathState, path: snapshot.path}),
  };
}

function poseText(snapshot, {captured, referenced, faulted, pathState, path}) {
  const seconds = value => (Number.isFinite(value) ? `${value.toFixed(1)} 秒` : null);
  if (faulted) return snapshot.fresh ? '姿態控制回報故障，已鎖定新目標。故障只會在「關閉再開啟馬達電源」後清除（關電時力矩會放鬆，先確認機構不會因重力擺動）。' : '最後讀回回報姿態控制故障，且資料已過期。';
  if (snapshot.capabilities.t_ref_path_scaling !== true) return '控制服務尚未確認支援 T_ref 姿態路徑；移動按鈕已鎖定。';
  if (!snapshot.fresh) return '位置狀態過期或失聯；恢復新鮮回讀後才可操作。';
  if (referenced.length && !captured) return '參考點只建立了一軸；請解除後重新擷取兩軸。';
  if (!captured) return '先擷取兩軸目前位置作為參考點（目標角度以此為 0°）。';
  if (pathState === 'running') return `姿態路徑 ${seconds(path.elapsed_seconds) || '執行中'}${seconds(path.duration_seconds) ? `／預計 ${seconds(path.duration_seconds)}` : ''}。可修改角度並替換目標；新目標不沿用 T_ref。`;
  if (pathState === 'awaiting_encoder_settle') return '路徑已完成，等待 Encoder 確認停穩。';
  if (pathState === 'stopping') return '正在依規劃減速停止。';
  if (pathState === 'complete' || pathState === 'settled') return '姿態路徑完成。';
  return '參考位置已就緒，可以設定雙軸目標。';
}
