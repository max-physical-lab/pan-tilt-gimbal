import {controlStatusAgeSecondsAtResponse, isControlStatusFresh} from './interlocks.mjs';

export const AXIS_IDS = [1, 2];
export const AXIS_NAMES = {1: 'Pan 水平', 2: 'Tilt 俯仰'};

const finite = value => (value == null || value === '' || !Number.isFinite(Number(value)) ? null : Number(value));
export {finite};

const UNAVAILABLE = Object.freeze({
  available: false, fresh: false, refreshing: false, ageSeconds: null, receivedAtMs: null, powerOn: false, powerKnown: false,
  readiness: {}, transport: {}, axes: {}, motion: {1: {}, 2: {}}, leases: {}, health: {}, encoder: null, camera: {},
  updateRates: [100], capabilities: {}, path: null,
});

/**
 * One immutable reading of the whole gimbal: the control status, the path status and when they
 * arrived. Everything on the page derives from this, so the pieces can never disagree.
 */
export function buildSnapshot({status, path, receivedAtMs}) {
  const gimbal = status?.gimbal;
  if (!gimbal) return UNAVAILABLE;
  const reportedAge = finite(gimbal.status_age_seconds);
  const servedAge = reportedAge == null ? null : reportedAge + (status._response_age_ms || 0) / 1000;
  const ageSeconds = controlStatusAgeSecondsAtResponse(servedAge, finite(status._client_rtt_ms), receivedAtMs, receivedAtMs);
  const byId = list => Object.fromEntries((list || []).map(item => [Number(item.node_id), item]));
  const motionAxes = gimbal.motion_control?.axes || {};
  return {
    available: true,
    receivedAtMs,
    ageSeconds,
    fresh: isControlStatusFresh(ageSeconds),
    refreshing: gimbal.status_refreshing === true,
    powerOn: gimbal.motor_power?.enabled === true,
    powerKnown: typeof gimbal.motor_power?.enabled === 'boolean',
    readiness: gimbal.readiness || {},
    transport: gimbal.can_transport || {},
    axes: byId(gimbal.axes),
    motion: Object.fromEntries(AXIS_IDS.map(id => [id, motionAxes[String(id)] || {}])),
    leases: gimbal.safety?.axes || {},
    health: gimbal.safety?.motion_health || {},
    encoder: gimbal.encoder_feedback || null,
    camera: gimbal.camera || {},
    updateRates: gimbal.motion_control?.supported_update_rates_hz || path?.motion?.supported_update_rates_hz || [100],
    capabilities: path?.capabilities || {},
    path: path?.path || path?.motion?.coordinated_path || null,
  };
}

/** The same reading with its age advanced to `now`, so a stalled poll turns the page stale. */
export function withAge(snapshot, now = performance.now()) {
  if (!snapshot.available || snapshot.ageSeconds == null) return snapshot;
  const ageSeconds = snapshot.ageSeconds + (now - snapshot.receivedAtMs) / 1000;
  return {...snapshot, ageSeconds, fresh: isControlStatusFresh(ageSeconds)};
}
