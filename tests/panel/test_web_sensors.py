from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest
from waiting import LONGER_THAN_A_STOP

WEB = Path(__file__).parents[2] / "web"

SCRIPT = f"""
import assert from 'node:assert/strict';
const dec = await import('file://{WEB}/ui/decimate.mjs');
const ring = await import('file://{WEB}/ui/ring.mjs');
const clockMod = await import('file://{WEB}/sensors/clock.mjs');
const src = await import('file://{WEB}/sensors/source.mjs');
const ctl = await import('file://{WEB}/ui/controls.mjs');

const row = (t, m, lo = m, hi = m) => ({{t, m: [m], lo: [lo], hi: [hi]}});

// merging keeps extremes and ignores unmeasured values
const merged = dec.mergeRows([row(0, 1, 0, 2), row(1, 3, 2, 9), {{t: 2, m: [null], lo: [null], hi: [null]}}]);
assert.equal(merged.m[0], 2); assert.equal(merged.lo[0], 0); assert.equal(merged.hi[0], 9);
assert.equal(dec.mergeRows([{{t: 0, m: [null], lo: [null], hi: [null]}}]).m[0], null);

// envelope points: bounded count, spike survives, the line breaks across a long gap
const rows = Array.from({{length: 4000}}, (_, i) => row(i / 100, i === 2000 ? 50 : 1));
const points = dec.envelopePoints(rows, 0, {{from: 0, to: 40, buckets: 100}});
assert.ok(points.length <= 100);
assert.equal(Math.max(...points.map(p => p.hi)), 50);
assert.ok(points.every((p, i) => i === 0 || p.x > points[i - 1].x));
const gapped = dec.envelopePoints([row(0, 1), row(1, 1), row(30, 1)], 0, {{from: 0, to: 40, buckets: 400, maxGap: 5}});
assert.deepEqual(gapped.map(p => p.y), [1, 1, null, 1]);
// the shift moves row times onto the caller's axis and the window selects on that axis
const shifted = dec.envelopePoints([row(100, 1), row(101, 1)], 0, {{from: -2, to: 0, buckets: 10, shift: -101}});
assert.equal(shifted.length, 2); assert.equal(shifted.at(-1).x, 0);
assert.deepEqual(dec.envelopePoints([], 0, {{from: 0, to: 1, buckets: 5}}), []);

// compaction folds old rows by second and leaves new rows alone
const many = Array.from({{length: 1000}}, (_, i) => row(i / 10, 1));
const compacted = dec.compactRows(many, 50, 1);
assert.equal(compacted.filter(r => r.t >= 50).length, 500);
assert.equal(compacted.filter(r => r.t < 50).length, 50);

// history reply -> rows in the requested series order, missing series stay null
const reply = {{t: [1, 2], series: {{b: {{mean: [2, 3], min: [1, 2], max: [3, 4]}}, a: {{mean: [5, 6], min: [4, 5], max: [6, 7]}}}}}};
const converted = dec.rowsFromHistory(reply, ['a', 'b', 'z']);
assert.deepEqual(converted[1].m, [6, 3, null]); assert.deepEqual(converted[0].hi, [6, 3, null]);

// the store only takes newer rows, replaces on backfill, and bounds memory
const store = ring.createHistoryStore({{fineSeconds: 10, coarseSeconds: 1, retainSeconds: 100}});
store.append([row(1, 1), row(2, 1)]);
assert.equal(store.append([row(2, 1), row(3, 1)]), 1);
store.replace(Array.from({{length: 5000}}, (_, i) => row(i / 10, 1)));
assert.ok(store.rows().length < 700);
assert.ok(store.newest() > 499);
assert.ok(store.rows()[0].t >= store.newest() - 100 - 1);

// clock: the smallest (arrival - server) wins, so latency spikes do not move the axis
const clock = clockMod.createClockMap();
assert.equal(clock.offset(), 0);
clock.observe(1000, 5.30); clock.observe(1001, 6.05); clock.observe(1002, 7.90);
assert.ok(Math.abs(clock.offset() - (6.05 - 1001)) < 1e-9);
clock.observe(NaN, 1);
assert.equal(clock.ready(), true);
clock.reset();
assert.equal(clock.ready(), false);

// source: backfill, then cursor polls without ?since= when there is no cursor, restart on a new source_id
const calls = [];
let source_id = 'A';
let server = 100;
const api = {{
  async get(path) {{
    calls.push(path);
    server += 1;
    const now = server;
    return {{status: 'ok', source_id, server_monotonic: now, cursor: now - 0.5, axes: ['x'], t: [now - 0.5],
      series: {{x: {{mean: [1], min: [0], max: [2]}}}}}};
  }},
}};
const sourceStore = ring.createHistoryStore();
const sourceClock = clockMod.createClockMap();
const source = src.createHistorySource({{api, path: '/api/imu/history', params: () => ({{signal: 'gyro'}}), store: sourceStore, clock: sourceClock, intervalMs: 5}});
source.start();
await new Promise(r => setTimeout(r, 120));
assert.match(calls[0], /window=\\d+&max_points=600/);
assert.ok(calls[0].includes('signal=gyro') && !calls[0].includes('since'));
assert.ok(calls.slice(1).every(c => c.includes('since=') && c.includes('max_points=60')));
assert.ok(sourceStore.rows().length > 3 && sourceClock.ready());
const before = calls.length;
source_id = 'B';
await new Promise(r => setTimeout(r, 80));
assert.ok(calls.slice(before).some(c => !c.includes('since=') && c.includes('max_points=600')), 'a new source backfills');
// a longer chart window triggers a fresh backfill
const longer = calls.length;
ctl.setTimeWindow(3600);
await new Promise(r => setTimeout(r, 60));
assert.ok(calls.slice(longer).some(c => c.includes('window=3600') && c.includes('max_points=600')));
source.stop();
console.log('ok');
"""


@pytest.mark.skipif(shutil.which("node") is None, reason="node is required for the web module checks")
def test_sensor_chart_logic_and_history_source(tmp_path: Path) -> None:
    script = tmp_path / "check.mjs"
    script.write_text(SCRIPT, encoding="utf-8")
    result = subprocess.run(["node", str(script)], capture_output=True, text=True, timeout=LONGER_THAN_A_STOP, check=False)
    assert result.returncode == 0 and result.stdout.strip().endswith("ok"), result.stdout + result.stderr
