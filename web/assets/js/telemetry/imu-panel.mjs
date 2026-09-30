import {mountImuReadout} from "./imu-readout.mjs";

const finiteNumber = value => {
  if (value == null || value === "") return null;
  const number = Number(value);
  return Number.isFinite(number) ? number : null;
};

const STATE_LABELS = Object.freeze({
  starting: "啟動中",
  warming_up: "暖機中",
  stopped: "已停止",
  unavailable: "無資料",
});

const CLASSIFICATION_LABELS = Object.freeze({
  no_motion_signal_in_window: "本秒未見明顯變化",
  encoder_and_imu_activity: "Encoder 與 IMU 均有變化",
  encoder_activity_only: "Encoder 有變化，IMU 未確認",
  imu_activity_without_encoder_change: "IMU 有變化，Encoder 未變",
  imu_activity_baseline_unavailable: "IMU 有變化，基準未建立",
  imu_baseline_unavailable: "等待靜止基準",
  imu_data_stale: "IMU 資料過舊",
  encoder_activity_imu_data_stale: "Encoder 有變化，IMU 過舊",
  encoder_unavailable: "Encoder 未回報",
  imu_and_encoder_unavailable: "感測資料未回報",
});

/** Keeps IMU status rendering and its shared 52 Hz readout in one component. */
export function mountImuPanel(documentRef = document, now = () => Date.now()) {
  const readout = mountImuReadout(documentRef, now);
  let lastSharedSampleAt = 0;

  function accept(sample) {
    lastSharedSampleAt = now();
    readout.accept(sample);
  }

  function renderStatus(imu) {
    const state = documentRef.querySelector("#imu-state");
    if (!state) return;
    const gyroFresh = imu?.fresh === true && imu?.gyro_data_fresh === true;
    const accelFresh = imu?.fresh === true && imu?.accel_data_fresh === true;
    const sampleFresh = gyroFresh && accelFresh;
    const sampleAge = finiteNumber(imu?.sample_age_seconds);
    const imuState = String(imu?.state || "");
    const unavailable = !imu || imuState === "unavailable" || imuState === "stopped"
      || (!imu.latest && !["sampling_52hz", "starting", "warming_up"].includes(imuState));

    state.textContent = STATE_LABELS[imuState] || (unavailable ? "無資料"
      : `${sampleFresh ? "即時" : "延遲"} · ${sampleAge == null ? "—" : `${sampleAge.toFixed(1)} 秒`}`);
    state.className = `status-pill ${sampleFresh ? "on" : "off"}`;

    const metrics = imu?.latest?.metrics || {};
    const rate = finiteNumber(metrics.observed_sample_rate_hz);
    const statusAge = finiteNumber(imu?.status_age_seconds);
    if (!lastSharedSampleAt) {
      // The low-rate status summary must not masquerade as a live IMU sample.
      documentRef.querySelector("#imu-gyro").textContent = "—";
      documentRef.querySelector("#imu-accel").textContent = "—";
      documentRef.querySelector("#imu-rate").textContent = sampleFresh && rate != null
        ? `${rate.toFixed(1)} Hz／樣本 ${sampleAge == null ? "—" : `${sampleAge.toFixed(2)}s`}`
        : statusAge == null ? "—" : `狀態更新 ${statusAge.toFixed(1)}s 前`;
    }

    const yawConfidence = imu?.yaw_reference_confidence;
    documentRef.querySelector("#imu-baseline").textContent = !imu?.baseline_valid
      ? "建立中"
      : yawConfidence === "ambiguous_bias_or_steady_yaw"
        ? "已建立；Yaw 偏置未辨識" : "已建立";
    documentRef.querySelector("#imu-classification").textContent =
      CLASSIFICATION_LABELS[imu?.latest_classification]
      || (imu?.latest_classification ? "資料不足以判定" : "—");
  }

  return {
    accept,
    renderStatus,
    setConnection: readout.setConnection,
    renderUnavailable() { renderStatus(null); },
  };
}
