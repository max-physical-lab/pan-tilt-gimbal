import {renderTimelineSvg, TIMELINE_SERIES} from "./timeline-renderer.mjs";

export const TIMELINE_WINDOWS = Object.freeze([10, 60, 300, 900, 3600, 21600]);
const finite = value => typeof value === "number" && Number.isFinite(value);
const boolOrFinite = value => typeof value === "boolean" || finite(value);

function upsertPoint(points, point) {
  if (!finite(point.timestamp_ms)) return points;
  const last = points.at(-1);
  if (!last || point.timestamp_ms > last.timestamp_ms) points.push(point);
  else if (point.timestamp_ms === last.timestamp_ms) points[points.length - 1] = point;
  else {
    let low = 0;
    let high = points.length;
    while (low < high) {
      const middle = (low + high) >>> 1;
      if (points[middle].timestamp_ms < point.timestamp_ms) low = middle + 1;
      else high = middle;
    }
    if (points[low]?.timestamp_ms === point.timestamp_ms) points[low] = point;
    else points.splice(low, 0, point);
  }
  if (points.length > 1800) points.splice(0, points.length - 1800);
  return points;
}

function sampleFields(sample) {
  return {
    gyro_x_dps: sample.gyro_x_dps, gyro_y_dps: sample.gyro_y_dps, gyro_z_dps: sample.gyro_z_dps,
    accel_x_g: sample.accel_x_g, accel_y_g: sample.accel_y_g, accel_z_g: sample.accel_z_g,
  };
}

export function mountTelemetryTimeline({
  documentRef = document,
  fetchImpl = globalThis.fetch?.bind(globalThis),
  EventSourceImpl = globalThis.EventSource,
  onImuSample = () => {},
  onStreamStatus = () => {},
  callApi = null,
  now = () => Date.now(),
} = {}) {
  const root = documentRef.querySelector("[data-telemetry-timeline]");
  if (!root) return {start() {}, close() {}, refresh() {}};
  const chartHost = root.querySelector("[data-timeline-host]");
  const meta = root.querySelector("[data-timeline-meta]");
  const detail = root.querySelector("[data-timeline-event-detail]");
  const windowButtons = [...root.querySelectorAll("[data-timeline-window]")];
  const followButton = root.querySelector("[data-timeline-follow]");
  const motorOverlay = root.querySelector("[data-timeline-motor-overlay]");
  const motorAxis = root.querySelector("[data-timeline-motor-axis]");
  let windowSeconds = 60;
  let follow = true;
  let frozenEnd = now();
  let history = {series: {}, events: [], gaps: [], sources: {}, cursor: 0};
  let eventLookup = [];
  let source = null;
  let refreshTimer = null;
  let motorTraceTimer = null;
  let staleTimer = null;
  let renderTimer = null;
  let refreshActive = false;
  let lastImuAt = null;
  let streamStatus = "等待共享即時資料";
  let motorTrace = null;
  let motorTraceActive = false;
  let stopped = false;

  function endTime() { return follow ? now() : frozenEnd; }
  function setStatus(text, connected = false) {
    streamStatus = text;
    onStreamStatus(connected);
    updateMeta();
  }
  function synchronizeControls() {
    for (const button of windowButtons) {
      button.setAttribute("aria-pressed", String(Number(button.dataset.timelineWindow) === windowSeconds));
    }
    followButton?.setAttribute("aria-pressed", String(follow));
    if (followButton) followButton.textContent = follow ? "暫停追隨" : "恢復追隨";
  }
  function updateMeta() {
    const source = history.sources?.imu || {};
    const count = TIMELINE_SERIES.reduce((sum, series) => sum + (history.series?.[series.key]?.length || 0), 0);
    const range = history.retained?.start_ms ? `${new Date(history.retained.start_ms).toLocaleTimeString("zh-TW")} 起` : "資料累積中";
    const statusLabel = streamStatus || (!source.connected ? "IMU 等待／離線" : `IMU ${source.rate_hz ? `${source.rate_hz.toFixed(1)} Hz` : "串流中"}`);
    if (meta) meta.textContent = `${follow ? "追隨即時" : "已暫停"} · ${windowSeconds < 60 ? `${windowSeconds} 秒` : windowSeconds < 3600 ? `${windowSeconds / 60} 分鐘` : `${windowSeconds / 3600} 小時`} · ${statusLabel} · ${count} 點 · ${range}`;
  }
  function render() {
    if (chartHost) {
      const model = renderTimelineSvg(history, {windowSeconds, endMs: endTime(),
        motorTrace: motorOverlay?.checked ? motorTrace : null, motorAxisId: motorAxis?.value || 1});
      chartHost.innerHTML = model.svg;
      eventLookup = model.events;
    }
    updateMeta();
  }
  function scheduleRender() {
    if (renderTimer != null || stopped) return;
    renderTimer = setTimeout(() => {
      renderTimer = null;
      render();
    }, 100);
  }
  async function refresh() {
    if (refreshActive || stopped || typeof fetchImpl !== "function") return;
    refreshActive = true;
    try {
      const limit = windowSeconds <= 60 ? 900 : 600;
      const response = await fetchImpl(`/api/telemetry/history?window=${windowSeconds}&limit=${limit}`, {cache: "no-store"});
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      const payload = await response.json();
      if (payload.status !== "ok" || !payload.series || !Number.isInteger(payload.cursor)) throw new Error("invalid history response");
      history = payload;
      render();
      if (!source) openStream(payload.cursor, payload.session_id);
    } catch (error) {
      setStatus(`歷史資料暫時無法讀取：${error.message || "連線錯誤"}`, false);
    } finally {
      refreshActive = false;
    }
  }
  async function refreshMotorTrace() {
    if (!motorOverlay?.checked || motorTraceActive || stopped) return;
    motorTraceActive = true;
    try {
      const axis = motorAxis?.value || "1";
      if (typeof callApi === "function") motorTrace = await callApi(`/api/motion-trace?axis=${axis}&limit=4096`);
      else {
        const response = await fetchImpl(`/api/motion-trace?axis=${axis}&limit=4096`, {cache: "no-store"});
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        motorTrace = await response.json();
      }
    } catch (error) {
      motorTrace = null;
      if (meta) meta.textContent = `馬達追蹤暫時無法讀取：${error.message || "連線錯誤"}`;
    } finally {
      motorTraceActive = false;
      render();
    }
  }
  function mergeImu(sample) {
    const values = sampleFields(sample);
    for (const [key, value] of Object.entries(values)) {
      if (finite(value)) history.series[key] = upsertPoint(history.series[key] || [], {
        timestamp_ms: sample.timestamp_ms, value, gap_before: sample.gap_before === true,
      });
    }
    if (finite(sample.timestamp_ms)) {
      history.retained ||= {};
      history.retained.end_ms = sample.timestamp_ms;
      const rawCutoff = sample.timestamp_ms - 60_000;
      if (windowSeconds <= 60) {
        for (const key of Object.keys(values)) {
          history.series[key] = (history.series[key] || []).filter(point => point.timestamp_ms >= rawCutoff);
        }
      }
    }
    if (sample.gap_before && finite(sample.timestamp_ms)) {
      history.gaps ||= [];
      history.gaps.push({timestamp_ms: sample.timestamp_ms, reason: "imu_stream_gap"});
      if (history.gaps.length > 512) history.gaps.splice(0, history.gaps.length - 512);
    }
    lastImuAt = now();
    if (streamStatus !== "共享即時串流已連線") setStatus("共享即時串流已連線", true);
    onImuSample(sample, {connected: true});
  }
  function mergeStreamEvent(event) {
    if (event.kind === "imu" && event.sample) mergeImu(event.sample);
    else if (event.kind === "system" && event.sample) {
      const system = event.sample.system || {};
      for (const key of ["temperature_c", "load_1m", "undervoltage_now", "throttled_now"]) {
        const value = system[key];
        if (boolOrFinite(value)) history.series[key] = upsertPoint(history.series[key] || [], {
          timestamp_ms: event.sample.timestamp_ms, value, gap_before: false,
        });
      }
    } else if (event.kind === "event" && event.event) {
      history.events = [...(history.events || []).filter(item => item.sequence !== event.event.sequence), event.event]
        .sort((left, right) => left.timestamp_ms - right.timestamp_ms).slice(-512);
    } else if (event.kind === "gap" && event.gap) {
      history.gaps = [...(history.gaps || []), event.gap].slice(-512);
    }
    if (Number.isInteger(event.cursor)) history.cursor = event.cursor;
    scheduleRender();
  }
  function openStream(cursor = history.cursor || 0, sessionId = history.session_id || "") {
    if (stopped || typeof EventSourceImpl !== "function") {
      setStatus("此瀏覽器不支援即時資料", false);
      return;
    }
    source?.close();
    source = new EventSourceImpl(`/api/telemetry/stream?after=${encodeURIComponent(cursor)}&session=${encodeURIComponent(sessionId)}`);
    source.onopen = () => setStatus("共享即時串流已連線", true);
    source.onmessage = message => {
      try {
        const event = JSON.parse(message.data);
        if (event.session_id && history.session_id && event.session_id !== history.session_id) {
          void refresh().then(() => openStream(history.cursor, history.session_id));
          return;
        }
        if (Number.isInteger(event.cursor) && Number.isInteger(history.cursor)
          && history.cursor > 0 && event.cursor > history.cursor + 1) {
          void refresh().then(() => openStream(history.cursor));
          return;
        }
        mergeStreamEvent(event);
      } catch (error) {
        console.error("Invalid shared telemetry event", error);
      }
    };
    source.addEventListener?.("reset", () => {
      void refresh().then(() => openStream(history.cursor));
    });
    source.onerror = () => setStatus("即時資料重新連線中", false);
  }
  function selectEvent(eventIndex) {
    const event = eventLookup[Number(eventIndex)];
    if (!event || !detail) return;
    detail.replaceChildren();
    const heading = documentRef.createElement("strong");
    heading.textContent = `${event.event || "事件"} · ${event.timestamp_utc || new Date(event.timestamp_ms).toISOString()}`;
    const reason = documentRef.createElement("p");
    reason.textContent = [event.source, event.reason].filter(Boolean).join(" · ") || "沒有補充說明";
    const raw = documentRef.createElement("pre");
    raw.textContent = JSON.stringify(event.details || {}, null, 2);
    detail.append(heading, reason, raw);
  }
  function onChartClick(event) {
    const marker = event.target.closest?.("[data-event-index]");
    if (marker) selectEvent(marker.dataset.eventIndex);
  }
  function chooseWindow(seconds) {
    if (!TIMELINE_WINDOWS.includes(seconds)) return;
    windowSeconds = seconds;
    synchronizeControls();
    void refresh();
  }
  function toggleFollow() {
    if (follow) frozenEnd = endTime();
    follow = !follow;
    synchronizeControls();
    render();
  }
  function start() {
    if (stopped) return;
    windowButtons.forEach(button => button.addEventListener("click", () => chooseWindow(Number(button.dataset.timelineWindow))));
    followButton?.addEventListener("click", toggleFollow);
    motorOverlay?.addEventListener("change", () => {
      if (motorAxis) motorAxis.disabled = !motorOverlay.checked;
      motorTrace = null;
      render();
      if (motorOverlay.checked) void refreshMotorTrace();
    });
    motorAxis?.addEventListener("change", () => { motorTrace = null; void refreshMotorTrace(); });
    chartHost?.addEventListener("click", onChartClick);
    chartHost?.addEventListener("keydown", event => {
      if ((event.key === "Enter" || event.key === " ") && event.target.matches?.("[data-event-index]")) {
        event.preventDefault();
        selectEvent(event.target.dataset.eventIndex);
      }
    });
    synchronizeControls();
    onStreamStatus(false);
    void refresh();
    refreshTimer = setInterval(() => { if (windowSeconds > 60) void refresh(); }, 10_000);
    if (motorAxis) motorAxis.disabled = !motorOverlay?.checked;
    motorTraceTimer = setInterval(() => {
      if (motorOverlay?.checked) void refreshMotorTrace();
    }, 1_000);
    staleTimer = setInterval(() => {
      if ((lastImuAt == null || now() - lastImuAt > 1500) && streamStatus !== "IMU 資料延遲") {
        setStatus("IMU 資料延遲", false);
      }
    }, 500);
  }
  function close() {
    stopped = true;
    source?.close();
    clearInterval(refreshTimer);
    clearInterval(motorTraceTimer);
    clearInterval(staleTimer);
    clearTimeout(renderTimer);
  }
  return {start, close, refresh, getState: () => ({windowSeconds, follow, history})};
}
