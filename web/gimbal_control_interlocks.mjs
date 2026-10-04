export const CONTROL_STATUS_FRESHNESS_LIMIT_SECONDS = 2.5;

export function isControlStatusFresh(ageSeconds) {
  return Number.isFinite(ageSeconds)
    && ageSeconds >= 0
    && ageSeconds <= CONTROL_STATUS_FRESHNESS_LIMIT_SECONDS;
}

export function controlStatusAgeSecondsAt(reportedAgeSeconds, receivedAtMonotonicMs, nowMonotonicMs) {
  if (!Number.isFinite(reportedAgeSeconds) || reportedAgeSeconds < 0
    || !Number.isFinite(receivedAtMonotonicMs) || !Number.isFinite(nowMonotonicMs)
    || nowMonotonicMs < receivedAtMonotonicMs) return null;
  return reportedAgeSeconds + (nowMonotonicMs - receivedAtMonotonicMs) / 1000;
}

export function controlStatusAgeSecondsAtResponse(
  reportedAgeSeconds,
  requestRoundTripMs,
  responseReceivedAtMonotonicMs,
  nowMonotonicMs,
) {
  if (!Number.isFinite(requestRoundTripMs) || requestRoundTripMs < 0
    || !Number.isFinite(responseReceivedAtMonotonicMs)) return null;
  const requestStartedAtMonotonicMs = responseReceivedAtMonotonicMs - requestRoundTripMs;
  return controlStatusAgeSecondsAt(
    reportedAgeSeconds,
    requestStartedAtMonotonicMs,
    nowMonotonicMs,
  );
}

export function axisReadbackPresentation({online, error, statusAgeSeconds}) {
  if (!isControlStatusFresh(statusAgeSeconds)) return {kind: 'stale'};
  if (error === 'status refresh in progress') return {kind: 'refreshing'};
  if (String(error || '').startsWith('status refresh failed:')) return {kind: 'unavailable'};
  if (error === 'motor power GPIO17 is off') return {kind: 'power_off'};
  if (online === false) return {kind: 'offline'};
  if (online !== true) return {kind: 'unavailable'};
  return {kind: 'current'};
}

export function axisStopControlState() {
  // Stop is best-effort even when status or power readback is unavailable.
  // The API owner chooses the correct stop command and the panel serializes it
  // behind any mutation already in progress.
  return {disabled: false};
}

export function bestEffortStopOutcome(result) {
  const status = result?.status;
  if (status === 'ok') {
    return {accepted: true, message: '停止命令已回應；正在確認最新狀態。'};
  }
  if (status === 'stopping') {
    return {accepted: true, message: '已要求平滑停止；正在確認最新狀態。'};
  }
  if (status === 'cancelling_experiment') {
    return {accepted: true, message: '已要求停止目前動作；正在確認最新狀態。'};
  }
  if (status === 'speed_transport_stopped' || status === 'speed_verification_stopped') {
    return {accepted: true, message: '控制器已確認停止；原速度命令或回讀曾發生異常，請查看診斷。'};
  }

  const reason = result?.reason;
  if (status === 'blocked' && reason === 'motor_power_gpio17_is_off') {
    return {accepted: false, message: '停止未確認：馬達電源關閉，控制器無法透過 CAN 送出停止命令。'};
  }
  if (status === 'can_status_unknown' || reason === 'can_status_not_confirmed') {
    return {accepted: false, message: '停止未確認：驅動器狀態無法確認，請查看診斷。'};
  }
  if (['degraded', 'speed_transport_degraded', 'speed_transport_stop_unconfirmed',
    'speed_verification_stop_unconfirmed'].includes(status)) {
    return {accepted: false, message: '停止未確認：控制通道或轉速回讀異常，請查看診斷。'};
  }
  if (status === 'superseded') {
    return {accepted: false, message: '停止未確認：命令已被更新的操作取代，請讀取最新狀態。'};
  }
  return {accepted: false, message: '停止結果未確認，請讀取最新狀態並查看診斷。'};
}

export function axisTorqueControlState({
  statusAgeSeconds,
  motorPowerOn,
  canEnabled,
  hasPositionReference,
  actionBusy,
}) {
  const fresh = isControlStatusFresh(statusAgeSeconds);
  return {
    holdDisabled: actionBusy || !fresh || !motorPowerOn || canEnabled !== false || hasPositionReference,
    releaseDisabled: actionBusy || !fresh || !motorPowerOn || canEnabled !== true || hasPositionReference,
  };
}

export function motorPowerControlState({
  statusAvailable,
  statusAgeSeconds,
  motorPowerOn,
  actionBusy,
}) {
  const fresh = statusAvailable && isControlStatusFresh(statusAgeSeconds);
  return {
    powerOnHidden: motorPowerOn !== false,
    powerOnDisabled: actionBusy || !fresh || motorPowerOn !== false,
    // Cutting power is a fail-safe manual action. Keep it available when the
    // latest power readback is stale or unavailable; turning power on always
    // requires a fresh, known-off readback.
    manualCutHidden: fresh && motorPowerOn === false,
    manualCutDisabled: actionBusy,
  };
}
