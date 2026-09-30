import test from "node:test";
import assert from "node:assert/strict";
import {mountSystemPanel} from "../../web/assets/js/system-panel.mjs";

function documentStub() {
  const elements = new Map();
  return {elements, querySelector(selector) {
    if (!elements.has(selector)) elements.set(selector, {textContent: "", className: "", dataset: {}});
    return elements.get(selector);
  }};
}

test("system panel renders only fresh host measurements and current operation state", () => {
  const documentRef = documentStub();
  const panel = mountSystemPanel(documentRef);
  panel.render({status_age_seconds: 1, status_refreshing: false,
    motor_power: {enabled: true}, can_transport: {state: "ready"}, readiness: {state: "ready"},
    system_health: {age_seconds: 2, temperature_c: 48.5, load_1m: 0.4,
      tailscale_backend: "Running", uptime_seconds: 3660, undervoltage_now: false,
      throttled_now: false, undervoltage_ever: false, throttled_ever: false, warnings: []}});
  assert.equal(documentRef.querySelector("#health-temperature").textContent, "48.5°C");
  assert.equal(documentRef.querySelector("#health-tailscale").textContent, "正常");
  assert.equal(documentRef.querySelector("#motor-power-state").textContent, "開啟");
  assert.equal(documentRef.querySelector("#can-transport-state").textContent, "正常");
  panel.renderUnavailable();
  assert.equal(documentRef.querySelector("#health-temperature").textContent, "—");
  assert.equal(documentRef.querySelector("#status-freshness").textContent, "失聯");
});
