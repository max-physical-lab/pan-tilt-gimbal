import test from "node:test";
import assert from "node:assert/strict";
import {mountImuPanel} from "../../web/assets/js/telemetry/imu-panel.mjs";

function fakeDocument() {
  const elements = new Map();
  return {
    elements,
    querySelector(selector) {
      if (!elements.has(selector)) elements.set(selector, {textContent: "", className: "", dataset: {}});
      return elements.get(selector);
    },
  };
}

test("IMU summary never substitutes slow status fields for live samples", () => {
  const documentRef = fakeDocument();
  const panel = mountImuPanel(documentRef);
  panel.renderStatus({state: "starting", fresh: false, status_age_seconds: 5});
  assert.equal(documentRef.querySelector("#imu-state").textContent, "啟動中");
  assert.equal(documentRef.querySelector("#imu-gyro").textContent, "—");
  assert.equal(documentRef.querySelector("#imu-rate").textContent, "狀態更新 5.0s 前");
  panel.renderStatus({state: "warming_up", fresh: false});
  assert.equal(documentRef.querySelector("#imu-state").textContent, "暖機中");
  panel.renderStatus({state: "unavailable", fresh: false});
  assert.equal(documentRef.querySelector("#imu-state").textContent, "無資料");
});

test("IMU live readout consumes the 52 Hz stream and clears stale values", () => {
  let now = 10_000;
  const documentRef = fakeDocument();
  const panel = mountImuPanel(documentRef, () => now);
  const sample = {source_id: "src-a", sequence: 1, gyro_x_dps: 1.25, gyro_y_dps: -2, gyro_z_dps: 0.5,
    accel_x_g: 0.1, accel_y_g: 0.2, accel_z_g: 0.9};
  panel.accept(sample);
  assert.equal(documentRef.querySelector("#imu-gyro").textContent, "1.25 / -2.00 / 0.50");
  assert.equal(documentRef.querySelector("#imu-accel").textContent, "0.100 / 0.200 / 0.900");
  now += 1600;
  panel.setConnection(true);
  assert.equal(documentRef.querySelector("#imu-gyro").textContent, "—");
});
