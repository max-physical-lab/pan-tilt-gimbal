const STALE_AFTER_SECONDS = 15;
const TAILSCALE_LABELS = Object.freeze({
  running: "正常", stopped: "未連線", needslogin: "需登入", starting: "啟動中",
  nostate: "未啟動", unavailable: "無法讀取",
});
const CAN_LABELS = Object.freeze({
  ready: "正常", degraded: "連線異常", recovering: "重新連線中", not_required: "待機",
});
const CONTROL_LABELS = Object.freeze({off: "關閉", starting: "啟動中", partial: "部分在線", ready: "可控制"});

const finite = value => value != null && value !== "" && Number.isFinite(Number(value));

function formatUptime(seconds) {
  if (!finite(seconds)) return "—";
  const total = Math.max(0, Math.round(Number(seconds)));
  return `${Math.floor(total / 3600)} 小時 ${Math.floor((total % 3600) / 60)} 分`;
}

function formatFreshness(seconds) {
  if (!finite(seconds)) return "—";
  const age = Number(seconds);
  return age < 2 ? "剛剛" : `${Math.round(age)} 秒前`;
}

/** Owns the Pi health and shared operation-state readouts. */
export function mountSystemPanel(documentRef = document) {
  const setText = (selector, value) => {
    const element = documentRef.querySelector(selector);
    if (element) element.textContent = value;
  };

  function render(gimbal = {}) {
    const health = gimbal.system_health || {};
    const age = finite(health.age_seconds) ? Number(health.age_seconds) : null;
    const fresh = age != null && age <= STALE_AFTER_SECONDS;
    const available = health.temperature_c != null || health.load_1m != null
      || health.tailscale_backend != null || health.uptime_seconds != null;
    const state = documentRef.querySelector('[data-telemetry-panel="system"] [data-telemetry-state]');
    if (state) {
      state.textContent = !available ? "無資料" : fresh ? `即時 · ${age.toFixed(1)} 秒`
        : `延遲 · ${age == null ? "—" : `${age.toFixed(1)} 秒`}`;
      state.className = `status-pill ${available && fresh ? "on" : "off"}`;
    }

    setText("#health-temperature", !fresh || health.temperature_c == null ? "—" : `${health.temperature_c}°C`);
    const currentWarnings = fresh
      ? [health.undervoltage_now && "欠壓", health.throttled_now && "降頻"].filter(Boolean) : [];
    const pastWarnings = fresh
      ? [health.undervoltage_ever && "欠壓", health.throttled_ever && "降頻"].filter(Boolean) : [];
    setText("#health-throttled", !fresh ? "—" : currentWarnings.length
      ? `目前：${currentWarnings.join("、")}`
      : pastWarnings.length ? `曾發生：${pastWarnings.join("、")}` : "正常");
    const tailscale = String(health.tailscale_backend || "").toLowerCase();
    setText("#health-tailscale", fresh
      ? TAILSCALE_LABELS[tailscale] || (tailscale ? "異常" : "—") : "—");
    setText("#health-uptime", fresh ? formatUptime(health.uptime_seconds) : "—");
    setText("#health-warning", !fresh
      ? `資料延遲／${formatFreshness(health.age_seconds)}`
      : health.warnings?.length
        ? `注意：${health.warnings.join("；")}／${formatFreshness(health.age_seconds)}`
        : `系統正常／${formatFreshness(health.age_seconds)}`);

    const motorPowerOn = gimbal.motor_power?.enabled === true;
    const power = documentRef.querySelector("#motor-power-state");
    if (power) {
      power.textContent = motorPowerOn ? "開啟" : "關閉";
      power.className = `status-pill ${motorPowerOn ? "on" : "off"}`;
    }
    setText("#can-transport-state", CAN_LABELS[gimbal.can_transport?.state] || "—");
    setText("#motor-control-state", CONTROL_LABELS[gimbal.readiness?.state] || "—");
    setText("#status-freshness", gimbal.status_refreshing
      ? "更新中" : formatFreshness(gimbal.status_age_seconds));
  }

  function renderUnavailable() {
    const state = documentRef.querySelector('[data-telemetry-panel="system"] [data-telemetry-state]');
    if (state) {
      state.textContent = "無資料";
      state.className = "status-pill off";
    }
    for (const selector of ["#health-temperature", "#health-throttled", "#health-tailscale", "#health-uptime"]) {
      setText(selector, "—");
    }
    setText("#health-warning", "系統狀態無法讀取");
    const power = documentRef.querySelector("#motor-power-state");
    if (power) {
      power.textContent = "無法連線";
      power.className = "status-pill off";
    }
    setText("#can-transport-state", "無法連線");
    setText("#motor-control-state", "—");
    setText("#status-freshness", "失聯");
  }

  return {render, renderUnavailable};
}
