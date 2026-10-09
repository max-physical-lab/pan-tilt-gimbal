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

/**
 * A control mutation resets the server's status to a "refreshing" placeholder until the next CAN
 * sweep lands (hundreds of ms). One immediate read often catches that placeholder, so confirmation
 * re-reads for a bounded time before declaring the post-stop state unconfirmed.
 *
 * `check()` returns true once a post-mutation, current readback has been rendered.
 */
export async function confirmFreshReadback({
  check,
  refresh,
  attempts = 12,
  delayMs = 250,
  sleep = ms => new Promise(resolve => setTimeout(resolve, ms)),
}) {
  for (let attempt = 0; attempt < attempts; attempt += 1) {
    if (check()) return true;
    await sleep(delayMs);
    await refresh();
  }
  return check();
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

export const LIVE_SLIDER_HOLD_MS = 2500;

/**
 * Shared behaviour of every continuous control slider: each movement is sent
 * immediately (one request in flight, only the newest value queued behind it),
 * the slider stays wherever the user leaves it, and polled status may not move
 * it while it is held or for a short window after the last edit.
 */
export function createLiveSlider(input, {
  send,
  onInput = () => {},
  onError = () => {},
  holdMs = LIVE_SLIDER_HOLD_MS,
  now = () => Date.now(),
}) {
  let active = false;
  let holdUntil = 0;
  let pending = null;
  let sending = false;
  const view = input.ownerDocument?.defaultView ?? globalThis.window;

  async function flush() {
    if (sending) return;
    sending = true;
    try {
      while (pending !== null) {
        const value = pending;
        pending = null;
        try {
          await send(value);
        } catch (error) {
          onError(error);
        }
      }
    } finally {
      sending = false;
      holdUntil = now() + holdMs;
    }
  }

  function edit() {
    holdUntil = now() + holdMs;
    onInput(Number(input.value));
    pending = Number(input.value);
    return flush();
  }

  input.addEventListener('pointerdown', () => { active = true; });
  input.addEventListener('keydown', () => { active = true; });
  input.addEventListener('keyup', () => { active = false; });
  for (const name of ['pointerup', 'pointercancel']) {
    view?.addEventListener?.(name, () => {
      if (active) holdUntil = now() + holdMs;
      active = false;
    }, true);
  }
  input.addEventListener('input', () => { active = true; edit(); });
  input.addEventListener('change', () => { active = false; edit(); });

  return {
    isActive: () => active,
    shouldSync: () => !active && now() >= holdUntil,
    syncValue(value) {
      if (!this.shouldSync()) return false;
      input.value = String(value);
      return true;
    },
    /** Discard local intent and force the slider to a value (stop, power loss). */
    reset(value) {
      active = false;
      pending = null;
      holdUntil = 0;
      input.value = String(value);
    },
  };
}
