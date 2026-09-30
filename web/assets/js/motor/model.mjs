export const ENCODER_MOTION_WINDOW_MS = 4000;
export const ENCODER_MOTION_STALE_SECONDS = 2.5;
export const ENCODER_SETTLED_WINDOW_MS = 2400;
export const ENCODER_MOVING_RATE_DEG_S = 0.6;
export const ENCODER_MOVING_RANGE_DEG = 0.35;
export const MAX_SPEED_RPM = 1500;
export const SPEED_SLIDER_MAX = 1000;
export const SPEED_CURVE = 4;

export function finiteNumber(value) {
  if (value == null || value === "") return null;
  const number = Number(value);
  return Number.isFinite(number) ? number : null;
}

export function axisGearReductionRatio(axis) {
  if (axis?.platform_scale_configured !== true) return null;
  const ratio = finiteNumber(axis.gear_reduction_ratio_motor_rev_per_platform_rev);
  return ratio != null && ratio > 0 ? ratio : null;
}

export function motorDegreesToPlatformDegrees(axis, motorDegrees) {
  const ratio = axisGearReductionRatio(axis);
  const value = finiteNumber(motorDegrees);
  return ratio == null || value == null ? null : value / ratio;
}

export function motorRpmToPlatformDegreesPerSecond(axis, rpm) {
  const ratio = axisGearReductionRatio(axis);
  const value = finiteNumber(rpm);
  return ratio == null || value == null ? null : value * 6 / ratio;
}

export function encoderPositionDegrees(axis) {
  const ratio = axisGearReductionRatio(axis);
  if (ratio == null) return null;
  const platformDegrees = finiteNumber(axis.platform_angle_degrees);
  if (platformDegrees != null) return platformDegrees;
  const rawDegrees = finiteNumber(axis.raw_encoder_degrees);
  if (rawDegrees != null) return rawDegrees / ratio;
  const cumulativeDegrees = finiteNumber(axis.encoder_cumulative_degrees);
  if (cumulativeDegrees != null) return cumulativeDegrees / ratio;
  const rawCounts = finiteNumber(axis.raw_encoder_counts);
  const countsPerTurn = finiteNumber(axis.encoder_absolute_max);
  if (rawCounts == null || countsPerTurn == null || countsPerTurn < 1) return null;
  return rawCounts * 360 / (countsPerTurn + 1) / ratio;
}

export function observeEncoderMotion(axis, motorPowerOn, statusAgeSeconds, commandActive, samplesByAxis, now = Date.now()) {
  const id = Number(axis.node_id);
  const position = encoderPositionDegrees(axis);
  const age = finiteNumber(statusAgeSeconds);
  if (!motorPowerOn || !axis.online || age == null || age > ENCODER_MOTION_STALE_SECONDS
    || axisGearReductionRatio(axis) == null || position == null) {
    samplesByAxis.delete(id);
    const reason = !motorPowerOn ? "馬達電源關閉"
      : !axis.online ? "軸離線"
      : age == null || age > ENCODER_MOTION_STALE_SECONDS ? "位置資料過期"
      : axisGearReductionRatio(axis) == null ? "平台傳動比未校正"
      : "Encoder 位置不可用";
    return {state: "unavailable", reason, rate: null, spanMs: 0, range: 0};
  }

  // Timestamp the cached Pi sample at its observed age; repeated HTTP reads of
  // one cache value must not masquerade as fresh encoder measurements.
  const observedAt = now - Math.max(0, age) * 1000;
  let points = samplesByAxis.get(id) || [];
  const previous = points.at(-1);
  if (previous && (observedAt - previous.timestamp > 2500 || observedAt - previous.timestamp < -150)) points = [];
  if (!points.length || observedAt - points.at(-1).timestamp > 150) points.push({timestamp: observedAt, position});
  points = points.filter(point => observedAt - point.timestamp <= ENCODER_MOTION_WINDOW_MS).slice(-8);
  samplesByAxis.set(id, points);

  const first = points[0];
  const last = points.at(-1);
  const spanMs = points.length > 1 ? last.timestamp - first.timestamp : 0;
  const positions = points.map(point => point.position);
  const range = positions.length ? Math.max(...positions) - Math.min(...positions) : 0;
  let rate = null;
  if (points.length > 1 && spanMs > 0) {
    const meanTime = points.reduce((sum, point) => sum + point.timestamp, 0) / points.length;
    const meanPosition = points.reduce((sum, point) => sum + point.position, 0) / points.length;
    const covariance = points.reduce((sum, point) => sum + (point.timestamp - meanTime) * (point.position - meanPosition), 0);
    const variance = points.reduce((sum, point) => sum + (point.timestamp - meanTime) ** 2, 0);
    if (variance > 0) rate = covariance / variance * 1000;
  }
  if (rate != null && (Math.abs(rate) >= ENCODER_MOVING_RATE_DEG_S || range >= ENCODER_MOVING_RANGE_DEG)) {
    return {state: "moving", reason: null, rate, spanMs, range};
  }
  if (spanMs < ENCODER_SETTLED_WINDOW_MS) return {state: "warming", reason: null, rate, spanMs, range};
  if (rate != null && Math.abs(rate) < ENCODER_MOVING_RATE_DEG_S && range < ENCODER_MOVING_RANGE_DEG) {
    return {state: commandActive ? "command_without_motion" : "settled", reason: null, rate, spanMs, range};
  }
  return {state: "settling", reason: null, rate, spanMs, range};
}

export function encoderMotionLabel(observation) {
  const seconds = (observation.spanMs / 1000).toFixed(1);
  if (observation.state === "unavailable") return observation.reason;
  if (observation.state === "warming") return `觀測中 ${seconds}s`;
  if (observation.state === "moving") return `位移中 ${Math.abs(observation.rate).toFixed(1)}°/s`;
  if (observation.state === "settled") return `位置穩定 ≥${seconds}s`;
  if (observation.state === "command_without_motion") return `命令中，尚未見位移 ${seconds}s`;
  return `低速變化 ${Math.abs(observation.rate ?? 0).toFixed(1)}°/s`;
}

export function commandTransmissionLabel(motionHealth, commandActive, localState, localCommandRecent) {
  if (localCommandRecent) {
    if (localState.lastCommandStatus === "sending") return "傳送中";
    if (localState.lastCommandStatus === "sent") return "已送出";
    if (localState.lastCommandStatus === "accepted") return "API 已受理";
    if (localState.lastCommandStatus === "rejected") return "未送出";
    if (localState.lastCommandStatus === "unknown") return "結果不明";
  }
  if (!commandActive) return "待命";
  if (motionHealth.verification_state === "sending") return "傳送中";
  if (Number(motionHealth.write_failure_streak || 0) > 0) return "傳送失敗";
  if (motionHealth.verification_state === "pending") return "已送出／等轉速回報";
  if (motionHealth.verification_state === "verified") return "已送出";
  if (motionHealth.verification_state === "unverified") return "已送出／轉速回報未取得";
  return "狀態未知";
}

export function sliderToRpm(rawValue) {
  const normalized = Math.max(-1, Math.min(1, Number(rawValue) / SPEED_SLIDER_MAX));
  const magnitude = Math.abs(normalized);
  if (magnitude < 0.0005) return 0;
  const curved = Math.expm1(SPEED_CURVE * magnitude) / Math.expm1(SPEED_CURVE);
  return Math.sign(normalized) * Math.max(1, Math.round(curved * MAX_SPEED_RPM));
}

export function rpmToSlider(rpm) {
  const value = Math.max(-MAX_SPEED_RPM, Math.min(MAX_SPEED_RPM, Number(rpm) || 0));
  const magnitude = Math.abs(value) / MAX_SPEED_RPM;
  if (magnitude < 0.0005) return 0;
  const normalized = Math.log1p(magnitude * Math.expm1(SPEED_CURVE)) / SPEED_CURVE;
  return Math.round(Math.sign(value) * normalized * SPEED_SLIDER_MAX);
}

export function commandSpeedLabel(command, axisOrId, axisById, format = value => value.toFixed(0)) {
  const axis = typeof axisOrId === "number" ? axisById?.get(axisOrId) : axisOrId;
  const rpm = finiteNumber(command) ?? 0;
  const degrees = motorRpmToPlatformDegreesPerSecond(axis, rpm);
  if (degrees == null) return `${rpm > 0 ? "+" : ""}${format(rpm)} RPM`;
  return `${degrees > 0 ? "+" : ""}${format(degrees)}°/s`;
}

const VERIFICATION_LABELS = Object.freeze({
  idle: "尚無回報", sending: "處理中", pending: "等待轉速回報", verified: "已收到轉速回報",
  unverified: "轉速回報未取得", stopped_verified: "已收到 0 RPM 回報",
});

export function verificationLabel(value) {
  return VERIFICATION_LABELS[value] || "未確認";
}
