export const CONTROL_STATUS_FRESHNESS_LIMIT_SECONDS = 2.5;

export function isControlStatusFresh(ageSeconds) {
  return Number.isFinite(ageSeconds)
    && ageSeconds >= 0
    && ageSeconds <= CONTROL_STATUS_FRESHNESS_LIMIT_SECONDS;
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
