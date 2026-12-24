from __future__ import annotations

from pathlib import Path
import shutil
import subprocess

import pytest
from waiting import LONGER_THAN_A_STOP


MIRROR = Path(__file__).parents[2] / "web" / "system" / "display-mirror.mjs"
HELPERS = r"""
import assert from 'node:assert/strict';
import {pathToFileURL} from 'node:url';
const mod = await import(pathToFileURL(process.argv[1]).href);

const parentHidden = {value: false};
function element() {
  const listeners = new Map();
  return {
    dataset: {}, hidden: false, src: 'about:blank', textContent: '',
    parentElement: {closest: () => (parentHidden.value ? {} : null)},
    // real DOM semantics: closest() also matches the element itself
    closest(selector) { return selector === '[hidden]' && this.hidden ? this : this.parentElement.closest(selector); },
    addEventListener(name, callback) { listeners.set(name, callback); },
    removeEventListener(name) { listeners.delete(name); },
    dispatch(name) { return listeners.get(name)?.(); },
  };
}

function harness({responses, hidden = false}) {
  const nodes = new Map(['#tft-mirror-image', '#tft-mirror-state', '#tft-mirror-empty', '#tft-mirror-updated']
    .map(selector => [selector, element()]));
  nodes.get('#tft-mirror-image').hidden = true;
  const doc = {
    hidden,
    listeners: new Map(),
    querySelector: selector => nodes.get(selector),
    addEventListener(name, callback) { this.listeners.set(name, callback); },
    removeEventListener(name) { this.listeners.delete(name); },
  };
  const timers = [];
  const cancelled = [];
  const revoked = [];
  const requests = [];
  let now = 0;
  const options = {
    fetchImpl: async (url, init) => {
      requests.push({url, init});
      const next = responses.shift();
      if (next instanceof Error) throw next;
      return next;
    },
    createObjectURL: () => `blob:frame-${requests.length}`,
    revokeObjectURL: value => revoked.push(value),
    createImage: () => ({src: '', decode: async () => {}}),
    schedule: (callback, delay) => { const handle = {callback, delay}; timers.push(handle); return handle; },
    cancel: handle => cancelled.push(handle),
    monotonicNow: () => now,
    warn() {},
  };
  return {nodes, doc, timers, cancelled, revoked, requests, options, advance: ms => { now += ms; }};
}

const headers = values => ({get: key => values[key] ?? null});
const frame = (etag = '"frame-1"') => ({
  status: 200, ok: true,
  headers: headers({
    'X-Display-Source': 'renderer-output',
    'X-Display-Rendered-At': '2026-09-30T00:00:00Z',
    'X-Display-Heartbeat-At': '2026-09-30T00:00:01Z',
    ETag: etag,
  }),
  blob: async () => ({}),
});
const notModified = () => ({...frame(), status: 304, ok: false});
const unavailable = reason => ({
  status: 503, ok: false, headers: headers({}), json: async () => ({status: 'unavailable', reason}),
});
const loopDelays = timers => timers.filter(t => t.delay !== 4000).map(t => t.delay);
"""


def run_node(body: str) -> None:
    subprocess.run(
        ["node", "--input-type=module", "-e", HELPERS + body, str(MIRROR)],
        check=True,
        capture_output=True,
        text=True,
        timeout=LONGER_THAN_A_STOP,
    )


needs_node = pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is required for browser module tests")


@needs_node
def test_mirror_shows_renderer_output_polls_at_100ms_and_conditions_on_etag() -> None:
    run_node(r"""
      const h = harness({responses: [frame(), notModified()]});
      const mirror = mod.mountDisplayMirror(h.doc, h.options);
      await new Promise(resolve => setImmediate(resolve));
      assert.equal(h.requests[0].url, '/api/display/frame');
      assert.equal(h.requests[0].init.cache, 'no-store');
      assert.equal(h.requests[0].init.headers.Accept, 'image/png');
      assert.equal(h.requests[0].init.headers['If-None-Match'], undefined);
      const image = h.nodes.get('#tft-mirror-image');
      assert.equal(image.src, 'blob:frame-1');
      assert.equal(image.hidden, false);
      assert.equal(h.nodes.get('#tft-mirror-state').dataset.state, 'live');
      assert.deepEqual(loopDelays(h.timers).at(-1), 100);

      await mirror.refresh();
      assert.equal(h.requests[1].init.headers['If-None-Match'], '"frame-1"');
      assert.equal(h.nodes.get('#tft-mirror-state').dataset.state, 'live');
      assert.deepEqual(h.revoked, [], '304 must not replace or revoke the image');
      mirror.dispose();
      assert.deepEqual(h.revoked, ['blob:frame-1']);
      assert.equal(h.doc.listeners.has('visibilitychange'), false);
    """)


@needs_node
def test_mirror_never_overlaps_requests_and_aborts_after_four_seconds() -> None:
    run_node(r"""
      let release;
      const h = harness({responses: []});
      h.options.fetchImpl = (url, init) => new Promise((resolve, reject) => {
        h.requests.push({url, init});
        init.signal.addEventListener('abort', () => reject(new Error('aborted')));
        release = resolve;
      });
      const mirror = mod.mountDisplayMirror(h.doc, h.options);
      const pending = mirror.refresh();   // second call while the first is in flight
      await new Promise(resolve => setImmediate(resolve));
      assert.equal(h.requests.length, 1, 'a second request must not start while one is in flight');
      const timeout = h.timers.find(t => t.delay === 4000);
      assert.ok(timeout, 'a 4 s request timeout must be armed');
      timeout.callback();
      await new Promise(resolve => setImmediate(resolve));
      assert.equal(h.nodes.get('#tft-mirror-state').dataset.state, 'error');
      mirror.dispose();
    """)


@needs_node
def test_mirror_backs_off_on_failure_and_reports_stale_versus_error() -> None:
    run_node(r"""
      const h = harness({responses: [unavailable('stale'), unavailable('stale'), unavailable('stale'), unavailable('stale'), unavailable('stale'), unavailable('stale')]});
      const mirror = mod.mountDisplayMirror(h.doc, h.options);
      await new Promise(resolve => setImmediate(resolve));
      const state = h.nodes.get('#tft-mirror-state');
      assert.equal(state.dataset.state, 'stale');
      assert.match(state.textContent, /過期/);
      for (let i = 0; i < 5; i += 1) await mirror.refresh();
      const delays = loopDelays(h.timers);
      assert.ok(delays.every((d, i) => i === 0 || d >= delays[i - 1]), 'retry delay must not shrink while failing');
      assert.equal(Math.max(...delays), 1000, 'backoff is capped at one second');
      assert.ok(delays[0] > 100, 'the first failure already slows the loop');
      mirror.dispose();
    """)


@needs_node
def test_mirror_keeps_last_frame_as_interrupted_then_error_and_recovers_to_100ms() -> None:
    run_node(r"""
      const h = harness({responses: [frame(), new Error('network'), new Error('network'), frame('"frame-2"')]});
      const mirror = mod.mountDisplayMirror(h.doc, h.options);
      await new Promise(resolve => setImmediate(resolve));
      const state = h.nodes.get('#tft-mirror-state');
      h.advance(1000);
      await mirror.refresh();
      assert.equal(state.dataset.state, 'stale');          // within 5 s: keep frame, say interrupted
      assert.equal(h.nodes.get('#tft-mirror-image').hidden, false);
      h.advance(6000);
      await mirror.refresh();
      assert.equal(state.dataset.state, 'error');
      assert.match(state.textContent, /畫面未更新/);       // image kept, but no longer claimed live
      await mirror.refresh();
      assert.equal(state.dataset.state, 'live');
      assert.equal(loopDelays(h.timers).at(-1), 100);
      mirror.dispose();
    """)


@needs_node
def test_mirror_slows_when_page_or_tab_is_hidden_and_resumes_on_visibility() -> None:
    run_node(r"""
      const h = harness({responses: [frame()], hidden: true});
      const mirror = mod.mountDisplayMirror(h.doc, h.options);
      await new Promise(resolve => setImmediate(resolve));
      assert.equal(h.requests.length, 0, 'hidden pages make no display request');
      assert.equal(loopDelays(h.timers).at(-1), 1000);

      h.doc.hidden = false;
      parentHidden.value = true;   // control tab not shown
      await mirror.refresh();
      assert.equal(h.requests.length, 0, 'a hidden tab panel also pauses fast polling');
      assert.equal(loopDelays(h.timers).at(-1), 1000);

      parentHidden.value = false;
      h.doc.listeners.get('visibilitychange')();
      await new Promise(resolve => setImmediate(resolve));
      assert.equal(h.requests.length, 1);
      mirror.dispose();
    """)


@needs_node
def test_mirror_rejects_frames_that_are_not_renderer_output_or_fail_to_decode() -> None:
    run_node(r"""
      const wrong = {...frame(), headers: headers({'X-Display-Source': 'framebuffer'})};
      const h = harness({responses: [wrong]});
      const mirror = mod.mountDisplayMirror(h.doc, h.options);
      await new Promise(resolve => setImmediate(resolve));
      assert.equal(h.nodes.get('#tft-mirror-image').hidden, true);
      assert.equal(h.nodes.get('#tft-mirror-state').dataset.state, 'error');
      mirror.dispose();

      const broken = harness({responses: [frame()]});
      broken.options.createImage = () => ({src: '', decode: async () => { throw new Error('bad png'); }});
      const second = mod.mountDisplayMirror(broken.doc, broken.options);
      await new Promise(resolve => setImmediate(resolve));
      assert.equal(broken.nodes.get('#tft-mirror-image').hidden, true);
      assert.deepEqual(broken.revoked, ['blob:frame-1'], 'a frame that cannot decode releases its blob URL');
      second.dispose();
    """)
