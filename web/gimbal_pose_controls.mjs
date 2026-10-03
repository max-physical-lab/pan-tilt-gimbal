const AXES = [1, 2];

export function supportsTRefPathScaling(status) {
  return status?.capabilities?.t_ref_path_scaling === true;
}

export function buildPosePathRequest({ panDegrees, tiltDegrees, tRefSeconds, updateRateHz }) {
  return {
    action: 'start',
    waypoints: [{pan_degrees: panDegrees, tilt_degrees: tiltDegrees}],
    t_ref_seconds: tRefSeconds,
    update_rate_hz: updateRateHz,
  };
}

export function createPoseControlPanel({
  call,
  action,
  modeSelect,
  getSnapshot,
  stopAxis,
  clearSpeedLease,
}) {
  const controls = document.querySelector('#pose-controls');
  const status = document.querySelector('#pose-status');
  let tRefPathScalingSupported = false;
  let path = null;

  function referencesCaptured(motionById) {
    return AXES.every(id => motionById[id]?.reference_captured === true);
  }

  function hasAnyReference(motionById) {
    return AXES.some(id => motionById[id]?.reference_captured === true);
  }

  function pathIsActive() {
    return ['running', 'stopping', 'awaiting_encoder_settle'].includes(path?.state);
  }

  function updatePathStatus(payload) {
    tRefPathScalingSupported = supportsTRefPathScaling(payload);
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
    const fresh = snapshot.statusAgeSeconds != null && snapshot.statusAgeSeconds <= 2.5;
    const axesReady = AXES.every(id => snapshot.axesById[id]?.online === true
      && snapshot.axesById[id]?.can_enabled === true);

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
      && !activePath && !snapshot.actionBusy;
    document.querySelector('#pose-capture').disabled = !readyToCapture || anyReference;
    for (const selector of ['#pose-pan-target', '#pose-tilt-target', '#pose-t-ref', '#pose-update-rate']) {
      document.querySelector(selector).disabled = !poseMode || !captured || !fresh
        || activePath || !snapshot.motorPowerOn || snapshot.actionBusy;
    }
    document.querySelector('#pose-move').disabled = !poseMode || !captured || !fresh
      || !snapshot.motorPowerOn || !axesReady || !tRefPathScalingSupported
      || activePath || snapshot.actionBusy;
    document.querySelector('#pose-stop').disabled = !poseMode || !activePath || snapshot.actionBusy;
    const safelySettled = AXES.filter(id => motionById[id]?.reference_captured === true)
      .every(id => ['ready', 'settled'].includes(motionById[id]?.state));
    document.querySelector('#pose-release').disabled = !poseMode || !anyReference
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

    if (!tRefPathScalingSupported) {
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
      status.textContent = `姿態路徑 ${elapsed}${duration}`;
    } else if (path?.state === 'awaiting_encoder_settle') {
      status.textContent = '路徑已完成，等待 Encoder 確認停穩。';
    } else if (path?.state === 'stopping') {
      status.textContent = '正在依規劃減速停止。';
    } else if (path?.state === 'fault') {
      status.textContent = '姿態控制回報故障；請在診斷頁檢查原因。';
    } else if (path?.state === 'complete' || path?.state === 'settled') {
      status.textContent = '姿態路徑完成。';
    }
  }

  function releaseReferences() {
    return action(async () => {
      if (pathIsActive()) throw new Error('路徑尚未停穩，不能解除位置參考。');
      const motionById = getSnapshot().motionById;
      for (const nodeId of AXES) {
        if (motionById[nodeId]?.reference_captured !== true) continue;
        await call('/api/motion/position/release', {
          method: 'POST', body: JSON.stringify({node_id: nodeId}),
        });
      }
      modeSelect.value = 'speed';
    }, '位置參考已解除，回到分軸速度控制');
  }

  modeSelect.addEventListener('change', () => {
    const motionById = getSnapshot().motionById;
    if (modeSelect.value !== 'speed' || !hasAnyReference(motionById)) {
      render();
      return;
    }
    const snapshot = getSnapshot();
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

  document.querySelector('#pose-capture').addEventListener('click', () => action(async () => {
    const captured = [];
    try {
      for (const nodeId of AXES) {
        await stopAxis(nodeId);
        clearSpeedLease(nodeId);
      }
      for (const [nodeId, bounds] of [
        [1, {minimum_angle_deg: -60, maximum_angle_deg: 60}],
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
  }, '已擷取兩軸參考位置；目標角度以這個位置為 0°'));

  document.querySelector('#pose-move').addEventListener('click', () => action(async () => {
    if (!tRefPathScalingSupported) throw new Error('控制服務尚未確認支援 T_ref 姿態路徑，未送出移動命令。');
    if (!referencesCaptured(getSnapshot().motionById)) throw new Error('請先擷取兩軸位置參考點。');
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

  document.querySelector('#pose-stop').addEventListener('click', () => action(async () => {
    await call('/api/motion/position/path', {
      method: 'POST', body: JSON.stringify({action: 'cancel'}),
    });
    path = {state: 'stopping'};
    render();
  }, '已要求雙軸平滑停止'));

  document.querySelector('#pose-release').addEventListener('click', () => releaseReferences());

  return {render, updatePathStatus};
}
