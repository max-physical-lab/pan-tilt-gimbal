from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

WEB = Path(__file__).parents[1] / "web"
V2 = WEB / "v2" / "motor"

LOADER = f"""
import {{register}} from 'node:module';
register('data:text/javascript,' + encodeURIComponent(`
  export async function resolve(specifier, context, next) {{
    if (specifier.startsWith('/gimbal_')) return next('file://{WEB}' + specifier, context);
    return next(specifier, context);
  }}`));
"""

# Node assertions over the motor page's pure and safety-critical modules (no DOM needed).
SCRIPT = f"""
import assert from 'node:assert/strict';
const load = name => import('file://{V2}/' + name);
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));

// slider <-> rate is a bijection within one slider step, for both gear ratios
const {{sliderToRadS, radSToSlider}} = await load('speed-math.mjs');
for (const ratio of [4, 6]) for (const position of [-1000, -500, -1, 0, 1, 250, 1000]) {{
  assert.ok(Math.abs(radSToSlider(sliderToRadS(position, ratio), ratio) - position) <= 1, `${{ratio}}/${{position}}`);
}}
assert.equal(sliderToRadS(0, 6), 0);

// CAN health: totals never raise alarms, window deltas do; power-off is idle, stale is bad
const {{assessCan, createCounterWindow, extractCounters}} = await load('can-health.mjs');
const feedback = (n, timeouts = 0, errors = 0) => ({{
  state: 'running',
  receive: {{received_frames: n * 3, invalid_frames: 0, receive_errors: 0, transaction_errors: 0, inbox_overwrites: 0}},
  tx: {{position: {{count: n, errors, skipped_busy: 0, skipped_deadline: 0, last_write_duration_ms: 0.2, last_queue_wait_ms: 0.1}},
        encoder_poll: {{count: n, errors: 0, skipped_busy: 0, skipped_deadline: 0}}}},
  axes: Object.fromEntries([1, 2].map(id => [id, {{sample_count: n, measured_rate_hz: 100, latest_age_seconds: 0.01, mean_period_seconds: 0.01,
    minimum_period_seconds: 0.009, maximum_period_seconds: 0.012, poll_requests: n, poll_timeouts: timeouts, latest: {{source: 'poll'}}}}])),
}});
const snapshot = {{fresh: true, powerOn: true, axes: {{1: {{online: true}}, 2: {{online: true}}}}}};
const window = createCounterWindow(60);
window.push(0, extractCounters(feedback(1000)));
assert.equal(assessCan({{feedback: feedback(1000), window, snapshot}}).level, 'ok', 'a short window never alarms');
window.push(30, extractCounters(feedback(4000)));
assert.equal(assessCan({{feedback: feedback(4000), window, snapshot}}).level, 'ok');
window.push(40, extractCounters(feedback(5000, 50)));
const lossy = assessCan({{feedback: feedback(5000, 50), window, snapshot}});
assert.equal(lossy.level, 'warn');
assert.match(lossy.reasons[0], /輪詢逾時/);
window.push(50, extractCounters(feedback(6000, 50, 3)));
assert.equal(assessCan({{feedback: feedback(6000, 50, 3), window, snapshot}}).level, 'bad', 'command write errors are bad');
window.push(51, extractCounters(feedback(10)));  // counters went backwards: service restarted
assert.equal(window.delta('tx.f5.count').total, null);
assert.equal(assessCan({{feedback: feedback(10), window, snapshot: {{...snapshot, powerOn: false}}}}).level, 'idle');
assert.equal(assessCan({{feedback: feedback(10), window, snapshot: {{...snapshot, fresh: false}}}}).level, 'bad');

// pose gates: nothing moves without a captured reference, a ready axis and a fresh readback
const {{poseGates}} = await load('pose-gates.mjs');
const base = {{fresh: true, powerOn: true, capabilities: {{t_ref_path_scaling: true, latest_pose_retarget: true}}, path: null,
  axes: {{1: {{online: true, can_enabled: true}}, 2: {{online: true, can_enabled: true}}}},
  motion: {{1: {{reference_captured: false, state: 'speed'}}, 2: {{reference_captured: false, state: 'speed'}}}}}};
assert.equal(poseGates(base, false).canMove, false);
assert.equal(poseGates(base, false).canCapture, true);
const ready = {{...base, motion: {{1: {{reference_captured: true, state: 'settled'}}, 2: {{reference_captured: true, state: 'ready'}}}}}};
assert.equal(poseGates(ready, false).canMove, true);
assert.equal(poseGates(ready, true).canMove, false, 'busy locks everything');
assert.equal(poseGates({{...ready, fresh: false}}, false).canMove, false);
assert.equal(poseGates({{...ready, path: {{state: 'running'}}}}, false).canMove, false);
assert.equal(poseGates({{...ready, path: {{state: 'running'}}}}, false).canRetarget, true);
assert.equal(poseGates({{...ready, path: {{state: 'fault'}}}}, false).faulted, true);

// speed controller: lease + heartbeat, then a stop lock revokes intent and silences the axis
const {{createSpeedController}} = await load('speed.mjs');
const calls = [];
let blocked = false;
const model = {{
  snapshot: {{get: () => ({{axes: {{}}}})}}, show() {{}}, api: {{clearEmergencyStopKey() {{}}}},
  call: async (path, options) => {{ calls.push([path, JSON.parse(options.body)]); return {{status: 'ok', lease_generation: 7}}; }},
}};
const resets = [];
const speed = createSpeedController({{model, isBlocked: () => blocked, onTarget() {{}}, onReset: id => resets.push(id)}});
assert.equal(speed.command(1, 0.5), true);
await sleep(120);
assert.deepEqual(calls[0], ['/api/motor/speed', {{node_id: 1, angular_velocity_rad_s: 0.5}}]);
await sleep(600);
const beat = calls.find(([path]) => path.endsWith('/heartbeat'));
assert.deepEqual(beat[1], {{node_id: 1, angular_velocity_rad_s: 0.5, lease_generation: 7}});
blocked = true;
assert.equal(speed.command(1, 0.9), false, 'a stopping axis refuses new rates');
assert.deepEqual(resets, [1]);
const sent = calls.length;
await sleep(700);
assert.equal(calls.length, sent, 'no heartbeat after the intent is revoked');
speed.revoke(1);
console.log('ok');
process.exit(0);
"""


@pytest.mark.skipif(shutil.which("node") is None, reason="node is required")
def test_motor_page_logic(tmp_path: Path) -> None:
    (tmp_path / "loader.mjs").write_text(LOADER, encoding="utf-8")
    (tmp_path / "check.mjs").write_text(SCRIPT, encoding="utf-8")
    result = subprocess.run(
        ["node", "--import", str(tmp_path / "loader.mjs"), str(tmp_path / "check.mjs")],
        capture_output=True, text=True, timeout=30, check=False,
    )
    assert result.returncode == 0 and result.stdout.strip() == "ok", result.stdout + result.stderr
