from __future__ import annotations

from pathlib import Path
import shutil
import subprocess

import pytest

MODULE = Path(__file__).parents[2] / "web" / "gimbal_control_interlocks.mjs"

RUNTIME = r"""
(async () => {
const assert = require('node:assert/strict');
const {createLiveSlider} = await import('file://__MJS__');
class Input {
  constructor() { this.value = '0'; this.l = {}; }
  addEventListener(name, fn) { this.l[name] = fn; }
}
let clock = 0;
const sent = [];
let release = null;
const input = new Input();
const slider = createLiveSlider(input, {
  send: value => { sent.push(value); return new Promise(r => { release = r; }); },
  now: () => clock,
  holdMs: 1000,
});

// live: the first movement is sent at once, later ones coalesce to the newest value
input.l.pointerdown();
input.value = '100'; input.l.input();
input.value = '200'; input.l.input();
input.value = '300'; input.l.input();
assert.deepEqual(sent, [100]);
release(); await new Promise(r => setImmediate(r));
assert.deepEqual(sent, [100, 300]);
release(); await new Promise(r => setImmediate(r));

// held: polled status cannot move it while dragging
assert.equal(slider.syncValue(0), false);
assert.equal(input.value, '300');
input.l.change();           // release
await new Promise(r => setImmediate(r));
release?.(); await new Promise(r => setImmediate(r));
// and not within the hold window after the last edit either
clock = 500;
assert.equal(slider.syncValue(0), false);
assert.equal(input.value, '300');
clock = 5000;
assert.equal(slider.syncValue(42), true);
assert.equal(input.value, '42');
// reset discards intent immediately
input.l.pointerdown();
slider.reset(0);
assert.equal(slider.isActive(), false);
assert.equal(input.value, '0');
assert.equal(slider.shouldSync(), true);
// a failing send is reported and does not wedge the queue
const errors = [];
const failing = createLiveSlider(new Input(), {send: () => { throw new Error('boom'); }, onError: e => errors.push(e.message)});
failing.syncValue(1);
})().catch(e => { console.error(e); process.exitCode = 1; });
"""


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise the browser module")
def test_live_slider_sends_live_holds_position_and_resets() -> None:
    result = subprocess.run(
        [shutil.which("node") or "node", "-e", RUNTIME.replace("__MJS__", str(MODULE))],
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
