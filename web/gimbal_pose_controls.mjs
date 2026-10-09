import {isControlStatusFresh} from './gimbal_control_interlocks.mjs';

const AXES = [1, 2];
const SAFE_AXIS_STATES = new Set(['ready', 'settled']);
const FAULT_STATES = new Set(['fault', 'failed', 'error']);

export function supportsTRefPathScaling(status) {
  return status?.capabilities?.t_ref_path_scaling === true;
}

export function supportsLatestPoseRetarget(status) {
  return status?.capabilities?.latest_pose_retarget === true;
}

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

export function buildLatestPoseRetargetRequest({ panDegrees, tiltDegrees }) {
  return {
    action: 'retarget_latest',
    waypoints: [{pan_degrees: panDegrees, tilt_degrees: tiltDegrees}],
  };
}

export function createPoseControlPanel({
  call,
  action,
  modeSelect,
  getSnapshot,
  stopAxis,
  clearSpeedLease,
  onModeStatusChange = () => {},
}) {
  const controls = document.querySelector('#pose-controls');
  const status = document.querySelector('#pose-status');
  let tRefPathScalingSupported = false;
  let latestPoseRetargetSupported = false;
  let path = null;
  let modeTransition = null;

  function setModeTransition(transition) {
    modeTransition = transition;
    onModeStatusChange();
  }

  function controlModeStatus() {
    const snapshot = getSnapshot();
    return buildControlModeStatus({
      statusAgeSeconds: snapshot.statusAgeSeconds,
      selectedMode: modeSelect.value,
      motionById: snapshot.motionById,
      transition: modeTransition,
    });
  }

  function referencesCaptured(motionById) {
    return AXES.every(id => motionById[id]?.reference_captured === true);
  }

  function hasAnyReference(motionById) {
    return AXES.some(id => motionById[id]?.reference_captured === true);
  }

  function pathIsActive() {
    return ['running', 'stopping', 'awaiting_encoder_settle'].includes(path?.state);
  }

  function axisStatesAreReady(motionById) {
    return AXES.every(id => motionById[id]?.reference_captured === true
      && SAFE_AXIS_STATES.has(motionById[id]?.state));
  }

  function referencedAxesAreSettled(motionById) {
    const referencedAxes = AXES.filter(id => motionById[id]?.reference_captured === true);
    return referencedAxes.length > 0
      && referencedAxes.every(id => SAFE_AXIS_STATES.has(motionById[id]?.state));
  }

  function hasFault(motionById) {
    return FAULT_STATES.has(String(path?.state || '').toLowerCase())
      || AXES.some(id => FAULT_STATES.has(String(motionById[id]?.state || '').toLowerCase()));
  }

  function updatePathStatus(payload) {
    tRefPathScalingSupported = supportsTRefPathScaling(payload);
    latestPoseRetargetSupported = supportsLatestPoseRetarget(payload);
    path = payload?.path || payload?.motion?.coordinated_path || null;
    render();
  }

  function render() {
    const snapshot = getSnapshot();
    const motionById = snapshot.motionById;
    const poseMode = modeSelect.value === 'position';
    const captured = referencesCaptured(motionById);
    const anyReference = hasAnyReference(motionById);
    const activePath = pathIsActive();
    const retargetablePath = path?.state === 'running';
    const fresh = isControlStatusFresh(snapshot.statusAgeSeconds);
    const axesReady = AXES.every(id => snapshot.axesById[id]?.online === true
      && snapshot.axesById[id]?.can_enabled === true);
    const motionReady = axisStatesAreReady(motionById);
    const faulted = hasFault(motionById);

    controls.hidden = !poseMode;
    for (const card of document.querySelectorAll('.axis')) {
      const id = Number(card.dataset.axis);
      const axis = snapshot.axesById[id];
      const hasReference = motionById[id]?.reference_captured === true;
      card.querySelector('.speed-control').hidden = poseMode;
      card.querySelector('[data-speed]').disabled = poseMode || snapshot.actionBusy
        || !snapshot.motorPowerOn || !fresh || axis?.online !== true
        || axis?.can_enabled !== true || hasReference;
      for (const selector of ['[data-enable]', '[data-disable]']) {
        if (hasReference) card.querySelector(selector).disabled = true;
      }
    }

    const readyToCapture = poseMode && fresh && snapshot.motorPowerOn && axesReady
      && !activePath && !faulted && !snapshot.actionBusy;
    document.querySelector('#pose-capture').disabled = !readyToCapture || anyReference;
    for (const selector of ['#pose-t-ref', '#pose-update-rate']) {
      document.querySelector(selector).disabled = !poseMode || !captured || !fresh
        || activePath || !snapshot.motorPowerOn || snapshot.actionBusy;
    }
    for (const selector of ['#pose-pan-target', '#pose-tilt-target']) {
      document.querySelector(selector).disabled = !poseMode || !captured || !fresh
        || (activePath && !retargetablePath) || !snapshot.motorPowerOn || snapshot.actionBusy;
    }
    document.querySelector('#pose-move').disabled = !poseMode || !captured || !fresh
      || !snapshot.motorPowerOn || !axesReady || !tRefPathScalingSupported
      || !motionReady || activePath || faulted || snapshot.actionBusy;
    document.querySelector('#pose-retarget').disabled = !poseMode || !captured || !fresh
      || !snapshot.motorPowerOn || !axesReady || !latestPoseRetargetSupported
      || !retargetablePath || faulted || snapshot.actionBusy;
    document.querySelector('#pose-stop').disabled = !poseMode || !activePath || snapshot.actionBusy;
    const safelySettled = referencedAxesAreSettled(motionById);
    document.querySelector('#pose-release').disabled = !poseMode || !anyReference || !fresh
      || activePath || !safelySettled || snapshot.actionBusy;
    modeSelect.disabled = snapshot.actionBusy || activePath || !fresh;

    for (const [id, target] of [[1, '#pose-pan-target'], [2, '#pose-tilt-target']]) {
      const range = motionById[id]?.position_range_degrees || {};
      for (const [bound, suffix] of [['minimum', 'min'], ['maximum', 'max']]) {
        const value = range[bound];
        if (Number.isFinite(value)) document.querySelector(target)[suffix] = String(value);
        else document.querySelector(target).removeAttribute(suffix);
      }
    }

    if (faulted) {
      status.textContent = fresh
        ? '姿態控制回報故障，已鎖定新目標。請到診斷頁確認控制器狀態；只有在兩軸恢復 ready／settled 且 API 允許時，才能解除參考並重新擷取。'
        : '最後讀回回報姿態控制故障，且目前狀態已過期。請先恢復新鮮讀回，再到診斷頁確認控制器狀態。';
    } else if (!tRefPathScalingSupported) {
      status.textContent = '控制服務尚未確認支援 T_ref 姿態路徑；移動按鈕已鎖定。';
    } else if (!fresh) {
      status.textContent = '位置狀態過期或失聯；恢復新鮮回讀後才可操作。';
    } else if (anyReference && !captured) {
      status.textContent = '參考點只建立了一軸；請解除後重新擷取兩軸。';
    } else if (!captured) {
      status.textContent = '先擷取兩軸目前位置作為參考點。';
    } else if (path?.state === 'running') {
      const elapsed = Number.isFinite(path.elapsed_seconds) ? `${path.elapsed_seconds.toFixed(1)} 秒` : '執行中';
      const duration = Number.isFinite(path.duration_seconds) ? `／預計 ${path.duration_seconds.toFixed(1)} 秒` : '';
      status.textContent = `姿態路徑 ${elapsed}${duration}。可修改角度並替換目標；新目標不沿用 T_ref。`;
    } else if (path?.state === 'awaiting_encoder_settle') {
      status.textContent = '路徑已完成，等待 Encoder 確認停穩。';
    } else if (path?.state === 'stopping') {
      status.textContent = '正在依規劃減速停止。';
    } else if (path?.state === 'complete' || path?.state === 'settled') {
      status.textContent = '姿態路徑完成。';
    } else if (!poseMode) {
      status.textContent = '目前使用分軸角速度控制。';
    } else {
      status.textContent = '參考位置已就緒，可以設定雙軸目標。';
    }
  }

  async function releaseReferences() {
    if (getSnapshot().actionBusy) return false;
    setModeTransition('releasing_position');
    const released = await action(async () => {
      const snapshot = getSnapshot();
      if (!isControlStatusFresh(snapshot.statusAgeSeconds)) {
        throw new Error('位置狀態已過期，未解除位置參考。');
      }
      if (pathIsActive()) throw new Error('路徑尚未停穩，不能解除位置參考。');
      const motionById = snapshot.motionById;
      if (!referencedAxesAreSettled(motionById)) {
        throw new Error('兩軸尚未回報 ready／settled，未解除位置參考。');
      }
      if (AXES.some(id => FAULT_STATES.has(String(motionById[id]?.state || '').toLowerCase()))) {
        throw new Error('軸狀態仍有故障，請到診斷頁確認；未解除位置參考。');
      }
      for (const nodeId of AXES) {
        if (motionById[nodeId]?.reference_captured !== true) continue;
        await call('/api/motion/position/release', {
          method: 'POST', body: JSON.stringify({node_id: nodeId}),
        });
      }
      modeSelect.value = 'speed';
    }, '位置參考已解除，回到分軸速度控制');
    setModeTransition(released ? null : 'position_release_unconfirmed');
    return released;
  }

  modeSelect.addEventListener('change', async () => {
    const motionById = getSnapshot().motionById;
    if (getSnapshot().actionBusy) {
      modeSelect.value = hasAnyReference(motionById) ? 'position' : 'speed';
      render();
      return;
    }
    if (modeSelect.value === 'position') {
      // Revoke browser-side intent synchronously before the first await. Then
      // serialize the CAN stop after any request already in flight so an old
      // non-zero command cannot land after the mode change.
      setModeTransition('entering_position');
      for (const nodeId of AXES) clearSpeedLease(nodeId);
      render();
      modeSelect.disabled = true;
      status.textContent = '正在撤銷兩軸速度命令並確認停止…';
      const stopped = await action(async () => {
        const results = await Promise.allSettled(AXES.map(nodeId => stopAxis(nodeId)));
        const failures = results.filter(result => result.status === 'rejected');
        if (failures.length) {
          throw new Error('未能確認兩軸速度命令已停止；姿態參考尚未擷取。請查看最新狀態後重試。');
        }
        const rejected = results.find(result => result.value?.status !== 'ok');
        if (rejected) {
          throw new Error('控制器未確認兩軸速度命令已停止；姿態參考尚未擷取。請查看最新狀態後重試。');
        }
      }, '兩軸速度意圖已清除並送出停止命令；可擷取姿態參考');
      setModeTransition(stopped ? 'position_stopped' : 'position_stop_unconfirmed');
      if (stopped === false) {
        status.textContent = '速度意圖已清除，但兩軸停止未確認；請確認最新狀態後再擷取姿態參考。';
      }
      return stopped;
    }
    if (!hasAnyReference(motionById)) {
      setModeTransition(null);
      render();
      return;
    }
    const snapshot = getSnapshot();
    if (!isControlStatusFresh(snapshot.statusAgeSeconds)) {
      modeSelect.value = 'position';
      status.textContent = '位置狀態已過期；恢復新鮮讀回後才能解除位置參考。';
      render();
      return;
    }
    const safelySettled = AXES.filter(id => snapshot.motionById[id]?.reference_captured === true)
      .every(id => ['ready', 'settled'].includes(snapshot.motionById[id]?.state));
    if (pathIsActive() || !safelySettled) {
      modeSelect.value = 'position';
      status.textContent = '兩軸需先停止並確認到位，才能解除位置參考。';
      render();
      return;
    }
    void releaseReferences();
  });

  document.querySelector('#pose-capture').addEventListener('click', async () => {
    if (getSnapshot().actionBusy) return false;
    setModeTransition('capturing_position');
    const captured = await action(async () => {
      const snapshot = getSnapshot();
      if (!isControlStatusFresh(snapshot.statusAgeSeconds)) throw new Error('位置狀態已過期，未擷取參考位置。');
      if (!snapshot.motorPowerOn || AXES.some(id => snapshot.axesById[id]?.online !== true
        || snapshot.axesById[id]?.can_enabled !== true)) {
        throw new Error('兩軸電源、連線和 CAN 保持狀態須正常，未擷取參考位置。');
      }
      if (pathIsActive() || hasFault(snapshot.motionById)) {
        throw new Error('姿態路徑正在執行或控制器回報故障；請先查看診斷狀態，未擷取參考位置。');
      }
      const captured = [];
      try {
        for (const nodeId of AXES) clearSpeedLease(nodeId);
        const stopResults = await Promise.allSettled(AXES.map(nodeId => stopAxis(nodeId)));
        if (stopResults.some(result => result.status === 'rejected'
          || result.value?.status !== 'ok')) {
          throw new Error('未能確認兩軸速度命令已停止，未擷取姿態參考。');
        }
        for (const [nodeId, bounds] of [
          [1, {minimum_angle_deg: null, maximum_angle_deg: null}],
          [2, {minimum_angle_deg: null, maximum_angle_deg: null}],
        ]) {
          await call('/api/motion/position/reference', {
            method: 'POST', body: JSON.stringify({node_id: nodeId, ...bounds}),
          });
          captured.push(nodeId);
          clearSpeedLease(nodeId);
        }
      } catch (error) {
        for (const nodeId of captured.reverse()) {
          try {
            await call('/api/motion/position/release', {
              method: 'POST', body: JSON.stringify({node_id: nodeId}),
            });
          } catch (releaseError) {
            console.error('Failed to roll back partial pose reference capture', releaseError);
          }
        }
        throw error;
      }
    }, '已擷取兩軸參考位置；目標角度以這個位置為 0°');
    setModeTransition(captured ? null : 'position_capture_unconfirmed');
    return captured;
  });

  document.querySelector('#pose-move').addEventListener('click', () => action(async () => {
    if (!tRefPathScalingSupported) throw new Error('控制服務尚未確認支援 T_ref 姿態路徑，未送出移動命令。');
    const snapshot = getSnapshot();
    if (!isControlStatusFresh(snapshot.statusAgeSeconds)) throw new Error('位置狀態已過期，未送出移動命令。');
    if (!snapshot.motorPowerOn || AXES.some(id => snapshot.axesById[id]?.online !== true
      || snapshot.axesById[id]?.can_enabled !== true)) {
      throw new Error('兩軸電源、連線和 CAN 保持狀態須正常，未送出移動命令。');
    }
    if (!referencesCaptured(snapshot.motionById)) throw new Error('請先擷取兩軸位置參考點。');
    if (!axisStatesAreReady(snapshot.motionById) || pathIsActive() || hasFault(snapshot.motionById)) {
      throw new Error('姿態路徑或軸狀態尚未就緒／已故障；請先查看診斷狀態，未送出移動命令。');
    }
    const panDegrees = Number(document.querySelector('#pose-pan-target').value);
    const tiltDegrees = Number(document.querySelector('#pose-tilt-target').value);
    const tRefSeconds = Number(document.querySelector('#pose-t-ref').value);
    const updateRateHz = Number(document.querySelector('#pose-update-rate').value);
    if (![panDegrees, tiltDegrees, tRefSeconds, updateRateHz].every(Number.isFinite) || tRefSeconds <= 0) {
      throw new Error('Pan、Tilt 和 T_ref 必須是有效數值，且 T_ref 必須大於 0。');
    }
    for (const [id, value] of [[1, panDegrees], [2, tiltDegrees]]) {
      const range = getSnapshot().motionById[id]?.position_range_degrees || {};
      if ((Number.isFinite(range.minimum) && value < range.minimum)
        || (Number.isFinite(range.maximum) && value > range.maximum)) {
        throw new Error(`${id === 1 ? 'Pan' : 'Tilt'} 目標超出目前軟體行程範圍。`);
      }
    }
    const request = buildPosePathRequest({panDegrees, tiltDegrees, tRefSeconds, updateRateHz});
    const result = await call('/api/motion/position/path', {
      method: 'POST', body: JSON.stringify(request),
    });
    if (result.status === 'blocked') throw new Error('控制服務未接受姿態路徑；請確認診斷狀態。');
    path = result.path || result.motion?.coordinated_path || {state: 'running'};
    render();
  }, '雙軸姿態目標已交由 Pi 規劃器處理'));

  document.querySelector('#pose-retarget').addEventListener('click', () => action(async () => {
    if (!latestPoseRetargetSupported) throw new Error('控制服務尚未確認支援移動中替換目標，未送出命令。');
    const snapshot = getSnapshot();
    if (!isControlStatusFresh(snapshot.statusAgeSeconds)) throw new Error('位置狀態已過期，未送出替換目標。');
    if (!snapshot.motorPowerOn || AXES.some(id => snapshot.axesById[id]?.online !== true
      || snapshot.axesById[id]?.can_enabled !== true)) {
      throw new Error('兩軸電源、連線和 CAN 保持狀態須正常，未送出替換目標。');
    }
    if (!referencesCaptured(snapshot.motionById)) throw new Error('請先擷取兩軸位置參考點。');
    if (path?.state !== 'running' || hasFault(snapshot.motionById)) {
      throw new Error('只有雙軸姿態路徑執行中才能替換目標；若路徑已停穩，請重新開始。');
    }
    const panDegrees = Number(document.querySelector('#pose-pan-target').value);
    const tiltDegrees = Number(document.querySelector('#pose-tilt-target').value);
    if (![panDegrees, tiltDegrees].every(Number.isFinite)) {
      throw new Error('Pan 與 Tilt 目標必須是有效數值。');
    }
    for (const [id, value] of [[1, panDegrees], [2, tiltDegrees]]) {
      const range = snapshot.motionById[id]?.position_range_degrees || {};
      if ((Number.isFinite(range.minimum) && value < range.minimum)
        || (Number.isFinite(range.maximum) && value > range.maximum)) {
        throw new Error(`${id === 1 ? 'Pan' : 'Tilt'} 目標超出目前軟體行程範圍。`);
      }
    }
    const request = buildLatestPoseRetargetRequest({panDegrees, tiltDegrees});
    const result = await call('/api/motion/position/path', {
      method: 'POST', body: JSON.stringify(request),
    });
    if (result.status === 'blocked') throw new Error(`控制服務未接受替換目標：${result.reason || '請查看診斷狀態。'}`);
    path = result.path || result.motion?.coordinated_path || {state: 'running'};
    render();
  }, '已替換為最新雙軸目標；新軌跡未套用 T_ref'));

  document.querySelector('#pose-stop').addEventListener('click', () => action(async () => {
    await call('/api/motion/position/path', {
      method: 'POST', body: JSON.stringify({action: 'cancel'}),
    });
    path = {state: 'stopping'};
    render();
  }, '已要求雙軸平滑停止'));

  document.querySelector('#pose-release').addEventListener('click', () => releaseReferences());

  return {render, updatePathStatus, controlModeStatus};
}
