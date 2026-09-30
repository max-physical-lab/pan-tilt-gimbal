import {createApiClient} from "./api-client.mjs";
import {mountCameraPanel} from "./camera-panel.mjs";
import {mountDisplayMirror} from "./display-mirror.mjs";
import {mountFanPanel} from "./fan-panel.mjs";
import {mountMotorPanel} from "./motor/panel.mjs";
import {renderReadiness} from "./readiness.mjs";
import {mountSystemPanel} from "./system-panel.mjs";
import {mountImuPanel} from "./telemetry/imu-panel.mjs";
import {mountTelemetryTimeline} from "./telemetry/timeline.mjs";

const documentRef = document;
const log = documentRef.querySelector("#log");
const show = value => { log.textContent = typeof value === "string" ? value : JSON.stringify(value, null, 2); };
const apiClient = createApiClient();
const {call, setControlOwnerFromStatus} = apiClient;
let actionBusy = false;
let refreshInFlight = false;

async function action(operation, successMessage = "完成") {
  if (actionBusy) return;
  actionBusy = true;
  try {
    await operation();
    show(successMessage);
  } catch (error) {
    console.error(error);
    show(error.message || "操作失敗");
  } finally {
    actionBusy = false;
    await refresh();
  }
}

const systemPanel = mountSystemPanel(documentRef);
const fanPanel = mountFanPanel({
  documentRef, call, runAction: action, isBusy: () => actionBusy, show,
});
const motorPanel = mountMotorPanel({
  documentRef, windowRef: window, call, apiClient,
  runAction: action, isBusy: () => actionBusy, show,
});
const cameraPanel = mountCameraPanel({documentRef, call, refresh: () => refresh(), show});
const displayMirror = mountDisplayMirror(documentRef);
const imuPanel = mountImuPanel(documentRef);
const telemetryTimeline = mountTelemetryTimeline({
  documentRef,
  onImuSample: sample => imuPanel.accept(sample),
  onStreamStatus: connected => imuPanel.setConnection(connected),
});

function render(payload) {
  const gimbal = payload.gimbal;
  renderReadiness(documentRef, payload);
  systemPanel.render(gimbal);
  cameraPanel.render(gimbal.camera || {});
  imuPanel.renderStatus(gimbal.imu || null);
  fanPanel.render(gimbal.fan || null, gimbal.system_health?.temperature_c);
  motorPanel.render(gimbal);
}

function renderUnavailable() {
  systemPanel.renderUnavailable();
  motorPanel.renderUnavailable();
  fanPanel.render(null);
  cameraPanel.renderUnavailable();
  renderReadiness(documentRef, null);
  imuPanel.renderUnavailable();
}

async function refresh() {
  if (refreshInFlight) return;
  refreshInFlight = true;
  try {
    const [gimbalResult, fanResult] = await Promise.allSettled([
      call("/api/status"),
      call("/api/fan/status"),
    ]);
    const fan = fanResult.status === "fulfilled" ? fanResult.value.fan : null;
    if (gimbalResult.status === "fulfilled") {
      const payload = gimbalResult.value;
      setControlOwnerFromStatus(payload);
      payload.gimbal.fan = fan;
      render(payload);
    } else {
      console.error(gimbalResult.reason);
      renderUnavailable();
      fanPanel.render(fan);
      show("雲台狀態暫時無法更新");
    }
  } finally {
    refreshInFlight = false;
  }
}

telemetryTimeline.start();
void refresh();
void displayMirror.refresh();
const refreshTimer = setInterval(() => { void refresh(); }, 1500);
window.addEventListener("pagehide", () => {
  clearInterval(refreshTimer);
  telemetryTimeline.close();
  cameraPanel.destroy();
  displayMirror.dispose();
}, {once: true});
