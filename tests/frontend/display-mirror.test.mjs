import test from "node:test";
import assert from "node:assert/strict";
import {mountDisplayMirror} from "../../web/assets/js/display-mirror.mjs";

function element() {
  const listeners = new Map();
  return {
    dataset: {}, hidden: false, src: "about:blank", textContent: "",
    addEventListener(name, callback) { listeners.set(name, callback); },
    removeEventListener(name) { listeners.delete(name); },
    dispatch(name) { return listeners.get(name)?.(); },
  };
}

test("TFT mirror accepts only fresh renderer output and releases replaced preview resources", async () => {
  const nodes = new Map(["#tft-mirror-image", "#tft-mirror-state", "#tft-mirror-empty", "#tft-mirror-updated"]
    .map(selector => [selector, element()]));
  nodes.get("#tft-mirror-image").hidden = true;
  const listeners = new Map();
  const documentRef = {
    hidden: false,
    querySelector: selector => nodes.get(selector),
    addEventListener: (name, callback) => listeners.set(name, callback),
    removeEventListener: name => listeners.delete(name),
  };
  const scheduled = [];
  const cancelled = [];
  const revoked = [];
  const requests = [];
  const responseHeaders = new Map([
    ["X-Display-Source", "renderer-output"],
    ["X-Display-Rendered-At", "2026-09-30T00:00:00Z"],
    ["X-Display-Heartbeat-At", "2026-09-30T00:00:01Z"],
    ["ETag", '"frame-1"'],
  ]);
  const panel = mountDisplayMirror(documentRef, {
    fetchImpl: async (url, options) => {
      requests.push({url, options});
      return {status: 200, ok: true, headers: {get: key => responseHeaders.get(key) || null}, blob: async () => ({frame: 1})};
    },
    createObjectURL: () => "blob:frame-1",
    revokeObjectURL: value => revoked.push(value),
    createImage: () => ({src: "", decode: async () => {}}),
    schedule: (callback, delay) => { const handle = {callback, delay}; scheduled.push(handle); return handle; },
    cancel: handle => cancelled.push(handle),
    monotonicNow: () => 100,
    warn() {},
  });

  await panel.refresh();
  assert.equal(requests[0].url, "/api/display/frame");
  assert.equal(requests[0].options.cache, "no-store");
  assert.equal(requests[0].options.headers.Accept, "image/png");
  assert.equal(nodes.get("#tft-mirror-image").src, "blob:frame-1");
  assert.equal(nodes.get("#tft-mirror-image").hidden, false);
  assert.equal(nodes.get("#tft-mirror-empty").hidden, true);
  assert.equal(nodes.get("#tft-mirror-state").dataset.state, "live");
  assert.match(nodes.get("#tft-mirror-state").textContent, /即時預覽/);
  assert.ok(scheduled.some(timer => timer.delay === 100));

  panel.dispose();
  assert.deepEqual(revoked, ["blob:frame-1"]);
  assert.equal(listeners.has("visibilitychange"), false);
  assert.ok(cancelled.length > 0);
});

test("TFT mirror rejects frames that are not the renderer output", async () => {
  const nodes = new Map(["#tft-mirror-image", "#tft-mirror-state", "#tft-mirror-empty", "#tft-mirror-updated"]
    .map(selector => [selector, element()]));
  nodes.get("#tft-mirror-image").hidden = true;
  const documentRef = {hidden: false, querySelector: selector => nodes.get(selector), addEventListener() {}, removeEventListener() {}};
  const panel = mountDisplayMirror(documentRef, {
    fetchImpl: async () => ({status: 200, ok: true, headers: {get: key => key === "X-Display-Source" ? "framebuffer" : null}}),
    schedule: () => 1, cancel() {}, warn() {},
  });
  await panel.refresh();
  assert.equal(nodes.get("#tft-mirror-image").hidden, true);
  assert.equal(nodes.get("#tft-mirror-state").dataset.state, "error");
  assert.match(nodes.get("#tft-mirror-state").textContent, /暫不可用/);
  panel.dispose();
});
