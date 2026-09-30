import test from "node:test";
import assert from "node:assert/strict";
import {mountTelemetryTimeline} from "../../web/assets/js/telemetry/timeline.mjs";

class Element {
  constructor(dataset = {}) {
    this.dataset = dataset;
    this.listeners = new Map();
    this.attributes = new Map();
    this.checked = false;
    this.disabled = false;
    this.textContent = "";
    this.innerHTML = "";
  }
  addEventListener(name, callback) { this.listeners.set(name, callback); }
  setAttribute(name, value) { this.attributes.set(name, value); }
  async dispatch(name, event = {}) { return this.listeners.get(name)?.(event); }
}

test("shared timeline pauses its viewport without pausing collection or stream", async () => {
  const buttons = [10, 60, 300, 900, 3600, 21600].map(seconds => new Element({timelineWindow: String(seconds)}));
  const follow = new Element();
  const host = new Element();
  const detail = new Element();
  detail.replaceChildren = (...children) => { detail.children = children; };
  detail.append = (...children) => { detail.children = children; };
  const overlay = new Element();
  const axis = new Element();
  const meta = new Element();
  const elements = new Map([
    ["[data-timeline-host]", host], ["[data-timeline-meta]", meta],
    ["[data-timeline-event-detail]", detail], ["[data-timeline-follow]", follow],
    ["[data-timeline-motor-overlay]", overlay], ["[data-timeline-motor-axis]", axis],
  ]);
  const root = {
    querySelector: selector => elements.get(selector) || null,
    querySelectorAll: selector => selector === "[data-timeline-window]" ? buttons : [],
  };
  const documentRef = {
    querySelector: selector => selector === "[data-telemetry-timeline]" ? root : null,
    createElement: tag => ({tag, textContent: "", append() {}}),
  };
  const requests = [];
  const timestamp = 100_000;
  const fetchImpl = async url => {
    requests.push(url);
    return {ok: true, json: async () => ({status: "ok", session_id: "session-a", cursor: 0, series: {}, events: [], gaps: [], sources: {}, retained: {}})};
  };
  class EventSourceStub {
    constructor(url) { this.url = url; this.listeners = new Map(); }
    addEventListener(name, callback) { this.listeners.set(name, callback); }
    close() { this.closed = true; }
  }
  let source;
  const makeEventSource = class extends EventSourceStub {
    constructor(url) { super(url); source = this; }
  };
  const timeline = mountTelemetryTimeline({
    documentRef, fetchImpl, EventSourceImpl: makeEventSource, now: () => timestamp,
  });
  timeline.start();
  await new Promise(resolve => setImmediate(resolve));

  assert.deepEqual(requests, ["/api/telemetry/history?window=60&limit=900"]);
  assert.equal(source.url, "/api/telemetry/stream?after=0&session=session-a");
  await follow.dispatch("click");
  assert.equal(timeline.getState().follow, false);

  source.onmessage({data: JSON.stringify({cursor: 1, kind: "imu", sample: {
    timestamp_ms: timestamp + 1000, gyro_x_dps: 0.2, gyro_y_dps: null, gyro_z_dps: null,
    accel_x_g: null, accel_y_g: null, accel_z_g: null,
  }})});
  assert.equal(timeline.getState().history.series.gyro_x_dps.at(-1).value, 0.2);
  assert.equal(timeline.getState().follow, false);
  timeline.close();
  assert.equal(source.closed, true);
});

test("timeline event markers expose details through keyboard activation", async () => {
  const host = new Element();
  const detail = new Element();
  detail.replaceChildren = (...children) => { detail.children = children; };
  detail.append = (...children) => { detail.children = children; };
  const meta = new Element();
  const elements = new Map([
    ["[data-timeline-host]", host], ["[data-timeline-meta]", meta],
    ["[data-timeline-event-detail]", detail], ["[data-timeline-follow]", new Element()],
    ["[data-timeline-motor-overlay]", new Element()], ["[data-timeline-motor-axis]", new Element()],
  ]);
  const root = {
    querySelector: selector => elements.get(selector) || null,
    querySelectorAll: () => [],
  };
  const documentRef = {
    querySelector: selector => selector === "[data-telemetry-timeline]" ? root : null,
    createElement: tag => ({tag, textContent: "", append() {}}),
  };
  const event = {
    timestamp_ms: 100_000, timestamp_utc: "1970-01-01T00:01:40.000Z", sequence: 7,
    event: "motor_power_off", source: "operator", reason: "manual confirmation",
    details: {observed_gpio: "off"},
  };
  const timeline = mountTelemetryTimeline({
    documentRef,
    now: () => 100_000,
    fetchImpl: async () => ({ok: true, json: async () => ({status: "ok", cursor: 0, series: {}, events: [event], gaps: [], sources: {}, retained: {}})}),
    EventSourceImpl: class { close() {} },
  });
  timeline.start();
  await new Promise(resolve => setImmediate(resolve));

  assert.match(host.innerHTML, /data-event-index="0"[^>]+tabindex="0"/);
  let prevented = false;
  await host.dispatch("keydown", {
    key: "Enter", target: {dataset: {eventIndex: "0"}, matches: selector => selector === "[data-event-index]"},
    preventDefault: () => { prevented = true; },
  });
  assert.equal(prevented, true);
  assert.match(detail.children[0].textContent, /motor_power_off/);
  assert.match(detail.children[1].textContent, /manual confirmation/);
  assert.match(detail.children[2].textContent, /observed_gpio/);
  timeline.close();
});

test("a service restart replaces the browser history instead of mixing sessions", async () => {
  const host = new Element();
  const elements = new Map([
    ["[data-timeline-host]", host], ["[data-timeline-meta]", new Element()],
    ["[data-timeline-event-detail]", new Element()], ["[data-timeline-follow]", new Element()],
    ["[data-timeline-motor-overlay]", new Element()], ["[data-timeline-motor-axis]", new Element()],
  ]);
  const root = {querySelector: selector => elements.get(selector) || null, querySelectorAll: () => []};
  const documentRef = {querySelector: selector => selector === "[data-telemetry-timeline]" ? root : null};
  const oldPoint = {timestamp_ms: 100_000, value: 99, gap_before: false};
  const snapshots = [
    {status: "ok", session_id: "session-old", cursor: 8, series: {gyro_x_dps: [oldPoint]}, events: [], gaps: [], sources: {}, retained: {}},
    {status: "ok", session_id: "session-new", cursor: 0, series: {}, events: [], gaps: [], sources: {}, retained: {}},
  ];
  const fetchImpl = async () => ({ok: true, json: async () => snapshots.shift()});
  const sources = [];
  class EventSourceStub {
    constructor(url) { this.url = url; sources.push(this); }
    close() { this.closed = true; }
  }
  const timeline = mountTelemetryTimeline({documentRef, fetchImpl, EventSourceImpl: EventSourceStub, now: () => 100_000});
  timeline.start();
  await new Promise(resolve => setImmediate(resolve));
  sources[0].onmessage({data: JSON.stringify({session_id: "session-new", cursor: 1, kind: "imu", sample: {}})});
  await new Promise(resolve => setImmediate(resolve));

  assert.equal(timeline.getState().history.session_id, "session-new");
  assert.deepEqual(timeline.getState().history.series, {});
  assert.equal(sources[0].closed, true);
  assert.equal(sources[1].url, "/api/telemetry/stream?after=0&session=session-new");
  timeline.close();
});
