import {robustScale} from "./scale.mjs";

const PLOT = Object.freeze({width: 1000, left: 154, right: 902, top: 12, laneHeight: 47});
export const TIMELINE_SERIES = Object.freeze([
  {key: "temperature_c", label: "Pi 溫度", unit: "°C", color: "#ffd38a", minSpan: 0.5},
  {key: "load_1m", label: "CPU 負載", unit: "", color: "#79a7ff", minSpan: 0.1},
  {key: "gyro_x_dps", label: "陀螺儀 X", unit: "°/s", color: "#62d8ba", symmetric: true, minSpan: 0.2},
  {key: "gyro_y_dps", label: "陀螺儀 Y", unit: "°/s", color: "#79a7ff", symmetric: true, minSpan: 0.2},
  {key: "gyro_z_dps", label: "陀螺儀 Z", unit: "°/s", color: "#ffd38a", symmetric: true, minSpan: 0.2},
  {key: "accel_x_g", label: "加速度 X", unit: "g", color: "#62d8ba", minSpan: 0.01},
  {key: "accel_y_g", label: "加速度 Y", unit: "g", color: "#79a7ff", minSpan: 0.01},
  {key: "accel_z_g", label: "加速度 Z", unit: "g", color: "#ffd38a", minSpan: 0.01},
]);

const finite = value => typeof value === "number" && Number.isFinite(value);
const numeric = value => {
  if (value == null || value === "" || typeof value === "boolean") return null;
  const parsed = Number(value);
  return Number.isFinite(parsed) ? parsed : null;
};
const boolOrFinite = value => typeof value === "boolean" || finite(value);

function escapeXml(value) {
  return String(value).replace(/[&<>"']/g, character => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", "\"": "&quot;", "'": "&#39;",
  })[character]);
}

function formatNumber(value, digits = 2) {
  return finite(value) ? value.toFixed(digits) : "—";
}

function timeX(timestamp, start, end) {
  return PLOT.left + Math.max(0, Math.min(1, (timestamp - start) / Math.max(1, end - start)))
    * (PLOT.right - PLOT.left);
}

function scaleOptions(series) {
  return {
    minimumSpan: series.minSpan,
    symmetric: series.symmetric === true,
    paddingFraction: 0.08,
  };
}

function pathFor(points, scale, laneY, start, end) {
  const top = laneY + 7;
  const bottom = laneY + PLOT.laneHeight - 8;
  const mapY = value => bottom - (Math.max(scale.min, Math.min(scale.max, value)) - scale.min)
    * (bottom - top) / (scale.max - scale.min);
  const segments = [];
  let segment = [];
  let previousTimestamp = null;
  for (const point of points) {
    if (!finite(point.value) || !finite(point.timestamp_ms)) continue;
    const sampleGap = previousTimestamp != null
      && point.timestamp_ms - previousTimestamp > Math.max(1000, (end - start) / 90);
    if (point.gap_before || sampleGap) {
      if (segment.length) segments.push(segment);
      segment = [];
    }
    segment.push(`${segment.length ? "L" : "M"}${timeX(point.timestamp_ms, start, end).toFixed(1)},${mapY(point.value).toFixed(1)}`);
    previousTimestamp = point.timestamp_ms;
  }
  if (segment.length) segments.push(segment);
  return segments.map(items => items.join(" ")).join(" ");
}

function drawSeriesLane(series, points, index, start, end) {
  const y = PLOT.top + index * PLOT.laneHeight;
  const values = points.map(point => point.value).filter(finite);
  const scale = robustScale(values, scaleOptions(series));
  const latest = [...points].reverse().find(point => finite(point.value));
  const path = pathFor(points, scale, y, start, end);
  const grid = [0.25, 0.5, 0.75].map(fraction => {
    const gy = y + 7 + fraction * (PLOT.laneHeight - 15);
    return `<line class="timeline-grid" x1="${PLOT.left}" y1="${gy.toFixed(1)}" x2="${PLOT.right}" y2="${gy.toFixed(1)}"/>`;
  }).join("");
  const high = scale.clippedHigh ? `<path class="timeline-outlier" d="M${PLOT.right - 4} ${y + 5}l4 -4 4 4z" fill="${series.color}"/>` : "";
  const low = scale.clippedLow ? `<path class="timeline-outlier" d="M${PLOT.right - 4} ${y + PLOT.laneHeight - 5}l4 4 4 -4z" fill="${series.color}"/>` : "";
  const title = values.length
    ? `實際範圍 ${formatNumber(scale.actualMin, 3)} 至 ${formatNumber(scale.actualMax, 3)}${series.unit}；圖面範圍 ${formatNumber(scale.min, 3)} 至 ${formatNumber(scale.max, 3)}${series.unit}`
    : "目前時間窗沒有資料";
  const latestText = latest ? `${formatNumber(latest.value, 2)}${series.unit}` : "—";
  return `<g class="timeline-lane"><title>${escapeXml(title)}</title>${grid}`
    + `<text class="timeline-label" x="8" y="${y + 20}">${escapeXml(series.label)}</text>`
    + `<text class="timeline-range" x="8" y="${y + 36}">${formatNumber(scale.min, 2)}…${formatNumber(scale.max, 2)}${escapeXml(series.unit)}</text>`
    + `<path class="timeline-series" d="${path}" fill="none" stroke="${series.color}"/>${high}${low}`
    + `<text class="timeline-latest" x="${PLOT.width - 8}" y="${y + 20}" text-anchor="end">${escapeXml(latestText)}</text></g>`;
}

function drawStateLane(history, index, start, end) {
  const y = PLOT.top + index * PLOT.laneHeight;
  const points = (history.series?.undervoltage_now || []).map(point => ({...point, value: point.value === true ? 1 : point.value === false ? 0 : null}));
  const throttled = (history.series?.throttled_now || []).map(point => ({...point, value: point.value === true ? 1 : point.value === false ? 0 : null}));
  const mark = (data, level, color, label) => {
    const selected = data.filter(point => finite(point.timestamp_ms) && point.timestamp_ms >= start && point.timestamp_ms <= end);
    const d = selected.map(point => `${timeX(point.timestamp_ms, start, end).toFixed(1)},${(y + (point.value === 1 ? level : level + 6)).toFixed(1)}`).join(" ");
    return `<polyline points="${d}" fill="none" stroke="${color}" stroke-width="2"/><text class="timeline-state-label" x="${PLOT.left + 4}" y="${y + level - 2}" fill="${color}">${label}</text>`;
  };
  return `<g class="timeline-lane"><line class="timeline-grid" x1="${PLOT.left}" y1="${y + 8}" x2="${PLOT.right}" y2="${y + 8}"/>`
    + `<text class="timeline-label" x="8" y="${y + 20}">電源狀態</text>`
    + mark(points, 15, "#ff6b6b", "欠壓") + mark(throttled, 31, "#ffd38a", "降頻") + `</g>`;
}

function drawEventLane(events, index, start, end) {
  const y = PLOT.top + index * PLOT.laneHeight;
  const marks = events.map((event, eventIndex) => {
    if (!finite(event.timestamp_ms) || event.timestamp_ms < start || event.timestamp_ms > end) return "";
    const x = timeX(event.timestamp_ms, start, end);
    const label = `${event.timestamp_utc || new Date(event.timestamp_ms).toISOString()} · ${event.event || "事件"}${event.reason ? ` · ${event.reason}` : ""}`;
    const markerClass = event.is_gap ? "timeline-event timeline-gap" : "timeline-event";
    const markerShape = event.is_gap
      ? `<path d="M${(x - 4).toFixed(1)} ${y + 7}l4 7 4 -7z"/>`
      : `<circle cx="${x.toFixed(1)}" cy="${y + 11}" r="4"/>`;
    return `<g class="${markerClass}" data-event-index="${eventIndex}" role="button" tabindex="0" aria-label="${escapeXml(label)}"><title>${escapeXml(label)}</title><line x1="${x.toFixed(1)}" y1="${y + 5}" x2="${x.toFixed(1)}" y2="${y + 39}"/>${markerShape}</g>`;
  }).join("");
  return `<g class="timeline-lane"><line class="timeline-grid" x1="${PLOT.left}" y1="${y + 20}" x2="${PLOT.right}" y2="${y + 20}"/><text class="timeline-label" x="8" y="${y + 23}">事件／缺口</text>${marks}</g>`;
}

function gapEvent(gap) {
  const sequenceRange = finite(gap.from_sequence) && finite(gap.to_sequence)
    ? `缺少事件序號 ${gap.from_sequence}–${gap.to_sequence}` : "";
  return {
    timestamp_ms: gap.timestamp_ms,
    timestamp_utc: gap.timestamp_utc,
    event: gap.reason === "event_sequence_gap" ? "事件缺口" : "資料缺口",
    source: gap.source === "events" ? "事件紀錄" : "資料串流",
    reason: sequenceRange || gap.reason || "資料缺口",
    details: {...gap},
    is_gap: true,
  };
}

function motorTimestamp(sample, trace) {
  const serverMonotonic = numeric(trace.server_monotonic);
  const serverTimestamp = Date.parse(trace.server_timestamp);
  const sampleMonotonic = numeric(sample.monotonic);
  if (serverMonotonic == null || !Number.isFinite(serverTimestamp) || sampleMonotonic == null) return null;
  return serverTimestamp + (sampleMonotonic - serverMonotonic) * 1000;
}

function drawMotorTraceLane(trace, axisId, index, start, end) {
  const y = PLOT.top + index * PLOT.laneHeight;
  const samples = Array.isArray(trace?.samples) ? trace.samples : [];
  const gear = numeric(trace?.gear_reduction_ratio_motor_rev_per_platform_rev);
  const platformUnits = trace?.platform_scale_configured === true && gear != null && gear > 0;
  const unit = platformUnits ? "°/s" : "RPM";
  const rate = (sample, platformKey, rpmKey) => {
    const explicit = platformUnits ? numeric(sample[platformKey]) : null;
    if (explicit != null) return explicit;
    const rpm = numeric(sample[rpmKey]);
    if (rpm == null) return null;
    return platformUnits ? rpm * 6 / gear : rpm;
  };
  const rows = samples.map(sample => ({sample, timestamp: motorTimestamp(sample, trace)}))
    .filter(item => finite(item.timestamp) && item.timestamp >= start && item.timestamp <= end)
    .sort((left, right) => left.timestamp - right.timestamp);
  const encoderRows = rows.filter(item => item.sample.kind === "encoder");
  const targetRows = rows.filter(item => item.sample.kind === "encoder"
    || (item.sample.kind === "command" && item.sample.command_transmitted === true));
  const target = item => rate(item.sample, "target_platform_degrees_per_second", "target_rpm");
  const encoder = item => item.sample.status === "ok"
    ? rate(item.sample, "platform_degrees_per_second", "encoder_rpm") : null;
  const driver = item => rate(item.sample, "driver_platform_degrees_per_second", "driver_rpm");
  const values = [...targetRows.map(target), ...encoderRows.map(encoder), ...rows.map(driver)].filter(finite);
  const hasSignal = values.length > 0;
  const scale = robustScale(values, {minimumSpan: platformUnits ? 1 : 2, symmetric: true, paddingFraction: 0.06});
  const top = y + 7;
  const bottom = y + PLOT.laneHeight - 8;
  const xFor = timestamp => timeX(timestamp, start, end);
  const yFor = value => bottom - (Math.max(scale.min, Math.min(scale.max, value)) - scale.min)
    * (bottom - top) / (scale.max - scale.min);
  let targetPath = "";
  let previousTarget = null;
  for (const item of targetRows) {
    const value = target(item);
    if (!finite(value)) continue;
    const x = xFor(item.timestamp).toFixed(1);
    const py = yFor(value).toFixed(1);
    targetPath += previousTarget ? `H${x}V${py}` : `M${x},${py}`;
    previousTarget = {x, y: py};
  }
  const segments = [];
  let segment = [];
  let priorTimestamp = null;
  for (const item of encoderRows) {
    const value = encoder(item);
    const gap = numeric(item.sample.sample_gap_ms);
    if (!finite(value) || (gap != null && gap > 800)
      || (priorTimestamp != null && item.timestamp - priorTimestamp > 800)) {
      if (segment.length) segments.push(segment);
      segment = [];
      if (!finite(value)) continue;
    }
    segment.push(`${segment.length ? "L" : "M"}${xFor(item.timestamp).toFixed(1)},${yFor(value).toFixed(1)}`);
    priorTimestamp = item.timestamp;
  }
  if (segment.length) segments.push(segment);
  const encoderPath = segments.map(points => points.join(" ")).join(" ");
  const driverDots = rows.filter(item => item.sample.kind === "command" && item.sample.command_transmitted === true)
    .map(item => {
      const value = driver(item);
      return finite(value) ? `<circle cx="${xFor(item.timestamp).toFixed(1)}" cy="${yFor(value).toFixed(1)}" r="3" fill="#ffd38a"/>` : "";
    }).join("");
  const coverageSeconds = rows.length > 1
    ? Math.max(0, (rows.at(-1).timestamp - rows[0].timestamp) / 1000) : 0;
  const axisLabel = Number(axisId) === 1 ? "水平" : "垂直";
  const label = hasSignal
    ? `${axisLabel}馬達追蹤 · RAM ${coverageSeconds.toFixed(0)}s · ${unit}`
    : `${axisLabel}馬達追蹤 · 此短期 RAM 區間無資料`;
  const grid = [0.25, 0.5, 0.75].map(fraction => {
    const gy = top + fraction * (bottom - top);
    return `<line class="timeline-grid" x1="${PLOT.left}" y1="${gy.toFixed(1)}" x2="${PLOT.right}" y2="${gy.toFixed(1)}"/>`;
  }).join("");
  return `<g class="timeline-lane"><title>馬達運動追蹤只保留控制服務目前的短期記憶體資料，不是長期歷史</title>${grid}`
    + `<text class="timeline-label" x="8" y="${y + 20}">${escapeXml(label)}</text>`
    + `<text class="timeline-range" x="8" y="${y + 36}">${formatNumber(scale.min, 1)}…${formatNumber(scale.max, 1)}${unit}</text>`
    + `<path d="${targetPath}" fill="none" stroke="#62d8ba" stroke-dasharray="6 4" stroke-width="1.5"/>`
    + `<path d="${encoderPath}" fill="none" stroke="#79a7ff" stroke-width="2"/>${driverDots}</g>`;
}

export function renderTimelineSvg(history, {windowSeconds = 60, endMs = Date.now(), motorTrace = null, motorAxisId = 1} = {}) {
  const startMs = endMs - windowSeconds * 1000;
  const laneCount = TIMELINE_SERIES.length + 2 + (motorTrace ? 1 : 0);
  const height = PLOT.top + laneCount * PLOT.laneHeight + 23;
  const lanes = TIMELINE_SERIES.map((series, index) => drawSeriesLane(
    series, history.series?.[series.key] || [], index, startMs, endMs,
  ));
  const events = [...(history.events || []), ...(history.gaps || []).map(gapEvent)].filter(event => finite(event.timestamp_ms)
    && event.timestamp_ms >= startMs && event.timestamp_ms <= endMs)
    .sort((left, right) => left.timestamp_ms - right.timestamp_ms);
  const motorIndex = TIMELINE_SERIES.length;
  const stateIndex = motorIndex + (motorTrace ? 1 : 0);
  const eventIndex = stateIndex + 1;
  const ticks = [0, 0.25, 0.5, 0.75, 1].map(fraction => {
    const x = PLOT.left + fraction * (PLOT.right - PLOT.left);
    const date = new Date(startMs + fraction * (endMs - startMs));
    const label = date.toLocaleTimeString("zh-TW", {hour: "2-digit", minute: "2-digit", second: windowSeconds <= 300 ? "2-digit" : undefined});
    return `<line class="timeline-grid timeline-time-grid" x1="${x.toFixed(1)}" y1="${PLOT.top}" x2="${x.toFixed(1)}" y2="${(height - 19).toFixed(1)}"/><text class="timeline-time" x="${x.toFixed(1)}" y="${height - 3}" text-anchor="middle">${escapeXml(label)}</text>`;
  }).join("");
  const motorLane = motorTrace ? drawMotorTraceLane(motorTrace, motorAxisId, motorIndex, startMs, endMs) : "";
  return {svg: `<svg class="timeline-chart-svg" data-timeline-chart viewBox="0 0 ${PLOT.width} ${height}" role="img" aria-label="IMU、系統狀態、選用馬達追蹤與事件共用時間軸">${ticks}${lanes.join("")}${motorLane}${drawStateLane(history, stateIndex, startMs, endMs)}${drawEventLane(events, eventIndex, startMs, endMs)}</svg>`, events};
}
