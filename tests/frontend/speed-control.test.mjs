import test from "node:test";
import assert from "node:assert/strict";
import {createSpeedController} from "../../web/assets/js/motor/speed-control.mjs";

const pause = milliseconds => new Promise(resolve => setTimeout(resolve, milliseconds));

function harness() {
  const listeners = new Map();
  const control = {
    value: "0", disabled: false,
    addEventListener(name, listener) { listeners.set(name, listener); },
    hasAttribute(name) { return name === "data-hold-to-run"; },
  };
  const card = {querySelector(selector) {
    if (selector === "[data-speed]") return control;
    if (selector === '[data-field="target"]') return {textContent: ""};
    return {textContent: ""};
  }};
  const documentRef = {visibilityState: "visible", addEventListener() {}};
  const windowListeners = new Map();
  const windowRef = {addEventListener(name, listener) { windowListeners.set(name, listener); }};
  const requests = [];
  const apiClient = {
    getControlOwnerState: () => ({instanceId: "", clockOffsetKnown: false, legacyApiConfirmed: false}),
    newIdempotencyKey: () => "idempotency",
    keyBelongsToOwner: () => false,
  };
  const controller = createSpeedController({
    documentRef, windowRef, apiClient,
    axisCard: id => Number(id) === 1 ? card : null,
    commandSpeedLabel: value => `${value} RPM`,
    updateMotionTiming() {}, show() {},
    call: async (path, options) => {
      requests.push({path, body: JSON.parse(options.body)});
      return {status: "ok", ...(JSON.parse(options.body).speed_rpm ? {lease_generation: "lease-1"} : {}),
        command_sequence: requests.length,
        _client_rtt_ms: 5, command_timing: {total_ms: 10}};
    },
  });
  return {controller, requests, control, listeners, windowListeners, card};
}

test("speed command is throttled, bounded, and an explicit stop clears the lease", async () => {
  const {controller, requests, control} = harness();
  control.value = "1000";
  controller.send(1, control.value);
  await pause(75);
  assert.equal(requests.length, 1);
  assert.equal(requests[0].path, "/api/motor/speed");
  assert.equal(requests[0].body.speed_rpm, 1500);
  assert.equal(controller.stateFor(1).leaseSpeed, 1500);

  controller.send(1, 0);
  await pause(15);
  assert.equal(requests.at(-1).body.speed_rpm, 0);
  assert.equal(controller.stateFor(1).leaseGeneration, null);
  controller.stopHeartbeat(1);
});

test("releasing a held pointer submits a stop command", async () => {
  const {controller, requests, control, listeners, windowListeners, card} = harness();
  controller.bindControl(card, 1);
  control.value = "400";
  listeners.get("pointerdown")({button: 0, pointerId: 7});
  listeners.get("input")({target: control});
  await pause(75);
  assert.ok(requests.some(item => item.body.speed_rpm > 0));
  windowListeners.get("pointerup")({pointerId: 7});
  await pause(20);
  assert.equal(requests.at(-1).body.speed_rpm, 0);
  controller.stopHeartbeat(1);
});
