import test from "node:test";
import assert from "node:assert/strict";
import {mountCameraPanel} from "../../web/assets/js/camera-panel.mjs";

function element() {
  const listeners = new Map();
  const classes = new Set();
  return {
    textContent: "", className: "", disabled: false, dataset: {}, src: "about:blank",
    classList: {add: value => classes.add(value), remove: value => classes.delete(value),
      toggle: (value, enabled) => enabled ? classes.add(value) : classes.delete(value),
      contains: value => classes.has(value)},
    addEventListener(name, listener) { listeners.set(name, listener); },
    async dispatch(name, event = {}) { return listeners.get(name)?.(event); },
  };
}

test("camera panel keeps stop available when readiness is unavailable", async () => {
  const nodes = new Map(["#camera-frame", "#camera-view", "#camera-state", "#camera-toggle"]
    .map(selector => [selector, element()]));
  const documentRef = {querySelector: selector => nodes.get(selector)};
  const requests = [];
  let refreshes = 0;
  const panel = mountCameraPanel({documentRef,
    call: async (path, options) => { requests.push({path, options}); return {}; },
    refresh: async () => { refreshes += 1; }, show: () => {},
  });
  panel.render({available: false, enabled: false, reason: "service_not_installed"});
  assert.equal(nodes.get("#camera-toggle").disabled, false);
  assert.equal(nodes.get("#camera-toggle").textContent, "嘗試關閉鏡頭");
  await nodes.get("#camera-toggle").dispatch("click");
  assert.deepEqual(requests.map(item => item.path), ["/api/camera/power"]);
  assert.deepEqual(JSON.parse(requests[0].options.body), {enabled: false});
  assert.equal(refreshes, 2);
  panel.destroy();
});

test("camera frame is attached only while camera service reports enabled", () => {
  const nodes = new Map(["#camera-frame", "#camera-view", "#camera-state", "#camera-toggle"]
    .map(selector => [selector, element()]));
  const panel = mountCameraPanel({documentRef: {querySelector: selector => nodes.get(selector)},
    call: async () => ({}), refresh: async () => {}, show: () => {},
  });
  panel.render({available: true, enabled: true, state: "active"});
  assert.equal(nodes.get("#camera-frame").dataset.live, "true");
  assert.match(nodes.get("#camera-frame").src, /^\/cam\//);
  panel.render({available: true, enabled: false, state: "inactive"});
  assert.equal(nodes.get("#camera-frame").src, "about:blank");
  assert.equal(nodes.get("#camera-frame").dataset.live, undefined);
  panel.destroy();
});
