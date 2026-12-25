import {isControlStatusFresh} from './interlocks.mjs';

const AXES = [1, 2];
const SAFE_AXIS_STATES = new Set(['ready', 'settled']);
const FAULT_STATES = new Set(['fault', 'failed', 'error']);

export function buildAxisControlStatus(axis, statusAgeSeconds) {
  if (axis?.error === 'status refresh in progress') return {label: '更新中', tone: 'pending'};
  if (!isControlStatusFresh(statusAgeSeconds)) return {label: '資料過期', tone: 'off'};
  if (!axis) return {label: '未確認', tone: 'off'};
  if (String(axis.error || '').startsWith('status refresh failed:')) {
    return {label: '未確認', tone: 'off'};
  }
  if (axis.error === 'motor power GPIO17 is off') return {label: '未通電', tone: 'off'};

  // The last cached CAN-enable bit is not a current torque readback when the
  // axis itself failed its latest status check.
  if (axis.online === false) return {label: '離線 · 力矩未確認', tone: 'off'};
  const online = axis.online === true ? '在線' : axis.online === false ? '離線' : '連線未確認';
  const enabled = axis.can_enabled === true ? '保持' : axis.can_enabled === false ? '放鬆' : '力矩未確認';
  return {
    label: `${online} · ${enabled}`,
    tone: axis.online === true && typeof axis.can_enabled === 'boolean' ? 'on' : 'off',
  };
}

export function buildControlModeStatus({statusAgeSeconds, selectedMode, motionById = {}, transition = null}) {
  if (!isControlStatusFresh(statusAgeSeconds)) return {label: '未確認', tone: 'off'};
  if (transition) {
    const transitions = {
      entering_position: {label: '切換中：確認兩軸停止', tone: 'pending'},
      position_stopped: {label: '目標姿態（停止已確認，待擷取參考）', tone: 'pending'},
      position_stop_unconfirmed: {label: '停止未確認', tone: 'off'},
      capturing_position: {label: '擷取參考中…', tone: 'pending'},
      position_capture_unconfirmed: {label: '姿態參考未確認', tone: 'off'},
      releasing_position: {label: '解除姿態參考中…', tone: 'pending'},
      position_release_unconfirmed: {label: '解除參考未確認', tone: 'off'},
    };
    if (transitions[transition]) return transitions[transition];
  }

  const backendModes = AXES.map(id => motionById[id]?.mode);
  if (backendModes.some(mode => mode !== 'speed' && mode !== 'planned_position')) {
    return {label: '後端模式未確認', tone: 'off'};
  }
  if (backendModes.every(mode => mode === 'planned_position')) {
    return {label: '目標姿態（後端已確認）', tone: 'on'};
  }
  if (backendModes.every(mode => mode === 'speed')) {
    return selectedMode === 'position'
      ? {label: '目標姿態尚未啟用', tone: 'pending'}
      : {label: '分軸角速度（後端已確認）', tone: 'on'};
  }
  return {label: '兩軸模式不一致', tone: 'off'};
}

/** Serialize panel snapshots and discard reads invalidated by control mutations. */
export function createControlStatusRefreshCoordinator({load, apply}) {
  if (typeof load !== 'function' || typeof apply !== 'function') {
    throw new TypeError('status refresh coordinator requires load and apply functions');
  }

  let revision = 0;
  let refreshRequested = false;
  let inFlight = null;

  function invalidate() {
    revision += 1;
    if (inFlight) refreshRequested = true;
  }

  async function refresh() {
    if (inFlight) {
      const activeRefresh = inFlight;
      await activeRefresh;
      if (refreshRequested) await refresh();
      return;
    }

    refreshRequested = true;
    const activeRefresh = (async () => {
      while (refreshRequested) {
        refreshRequested = false;
        const requestedRevision = revision;
        const snapshot = await load();
        if (requestedRevision !== revision) {
          refreshRequested = true;
          continue;
        }
        apply(snapshot);
      }
    })();
    inFlight = activeRefresh;

    try {
      await activeRefresh;
    } finally {
      if (inFlight === activeRefresh) inFlight = null;
    }

    if (refreshRequested) await refresh();
  }

  return {invalidate, refresh};
}

export function buildPosePathRequest({ panDegrees, tiltDegrees, tRefSeconds, updateRateHz }) {
  return {
    action: 'start',
    waypoints: [{pan_degrees: panDegrees, tilt_degrees: tiltDegrees}],
    t_ref_seconds: tRefSeconds,
    update_rate_hz: updateRateHz,
  };
}

export function buildLatestPoseRetargetRequest({ panDegrees, tiltDegrees, replaces }) {
  return {
    action: 'retarget_latest',
    replaces,
    waypoints: [{pan_degrees: panDegrees, tilt_degrees: tiltDegrees}],
  };
}
