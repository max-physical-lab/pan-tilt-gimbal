from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest
from waiting import LONGER_THAN_A_STOP

WEB = Path(__file__).parents[2] / "web"
MOTOR = WEB / "motor"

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
const load = name => import('file://{MOTOR}/' + name);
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
assert.equal(poseGates({{...ready, path: {{state: 'running', path_id: 'a'}}}}, false).canRetarget, true);
assert.equal(poseGates({{...ready, path: {{state: 'fault'}}}}, false).faulted, true);
const recovered = poseGates({{...base, path: {{state: 'fault'}}}}, false);
assert.equal(recovered.faulted, false, 'a motor power cycle clears the fault with the references; the old path still says how it ended');
assert.equal(recovered.canCapture, true);

// speed controller: lease + heartbeat, then a stop lock revokes intent and silences the axis
const {{createSpeedController}} = await load('speed.mjs');
const calls = [];
let blocked = false;
const model = {{
  snapshot: {{get: () => ({{axes: {{}}, leases: {{1: {{operator_claim: 'theirs'}}}}}})}}, show() {{}}, api: {{clearEmergencyStopKey() {{}}}},
  call: async (path, options) => {{ calls.push([path, JSON.parse(options.body)]); return path.endsWith('/claim') ? {{status: 'ok', operator_claim: 'mine'}} : {{status: 'ok', lease_generation: 7}}; }},
}};
const resets = [];
const speed = createSpeedController({{model, isBlocked: () => blocked, onTarget() {{}}, onReset: id => resets.push(id)}});
assert.equal(speed.command(1, 0.5), true);
await sleep(120);
assert.deepEqual(calls[0], ['/api/motor/speed/claim', {{node_id: 1, replaces: 'theirs', wait_seconds: 2.5}}]);
assert.deepEqual(calls[1], ['/api/motor/speed', {{node_id: 1, angular_velocity_rad_s: 0.5, wait_seconds: 2.5, operator_claim: 'mine'}}]);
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

// losing the axis: the intent goes, no stop is sent (it would halt the new operator), the next rate claims again
{{
  const sent = [];
  const notices = [];
  let lost = false;
  const shared = {{...model, show: text => notices.push(text), call: async (path, options) => {{
    sent.push([path, JSON.parse(options.body)]);
    if (path.endsWith('/claim')) {{ lost = false; return {{operator_claim: 'mine'}}; }}
    if (lost) throw Object.assign(new Error('refused'), {{reason: 'not_axis_operator'}});
    return {{status: 'ok', lease_generation: 7}};
  }}}};
  const mine = createSpeedController({{model: shared, isBlocked: () => false, onTarget() {{}}, onReset() {{}}}});
  mine.command(1, 0.5);
  await sleep(100);
  mine.command(1, 0.6);
  await sleep(100);
  assert.equal(sent.filter(([path]) => path.endsWith('/claim')).length, 1, 'one claim serves the whole gesture');
  lost = true;
  mine.command(1, 0.7);
  await sleep(700);
  assert.equal(sent.length, 4, 'nothing follows the refused rate');
  assert.equal(mine.hasIntent(1), false);
  assert.match(notices.at(-1), /其他操作者/);
  mine.command(1, 0.2);
  await sleep(100);
  assert.deepEqual(sent.slice(4).map(([path]) => path), ['/api/motor/speed/claim', '/api/motor/speed']);
  mine.revoke(1);
}}
// a stop while the claim is on its way: the rate behind it is never sent
{{
  const sent = [];
  let answer;
  const slow = {{...model, call: path => {{ sent.push(path); return new Promise(resolve => {{ answer = resolve; }}); }}}};
  const mine = createSpeedController({{model: slow, isBlocked: () => false, onTarget() {{}}, onReset() {{}}}});
  mine.command(1, 0.5);
  await sleep(50);
  mine.revoke(1);
  answer({{operator_claim: 'mine'}});
  await sleep(100);
  assert.deepEqual(sent, ['/api/motor/speed/claim']);
}}
// a slider released before the claim is answered: the axis stays this page's, so the next press moves it
{{
  const sent = [];
  let answer;
  const slow = {{...model, call: (path, options) => {{
    sent.push([path, JSON.parse(options.body)]);
    return path.endsWith('/claim') ? new Promise(resolve => {{ answer = resolve; }}) : Promise.resolve({{status: 'ok', lease_generation: 7}});
  }}}};
  const mine = createSpeedController({{model: slow, isBlocked: () => false, onTarget() {{}}, onReset() {{}}}});
  mine.command(1, 0.5);
  await sleep(50);
  mine.command(1, 0);
  answer({{operator_claim: 'mine'}});
  await sleep(100);
  mine.command(1, 0.2);
  await sleep(100);
  assert.deepEqual(sent.map(([path, body]) => [path, body.angular_velocity_rad_s, body.operator_claim]), [
    ['/api/motor/speed/claim', undefined, undefined], ['/api/motor/speed', 0, undefined], ['/api/motor/speed', 0.2, 'mine'],
  ]);
  mine.revoke(1);
}}

// the page's age counts from when the server built it, not from when it was served
const {{buildSnapshot}} = await load('snapshot.mjs');
const served = age => buildSnapshot({{receivedAtMs: 1000, status: {{_client_rtt_ms: 0, _response_age_ms: age, gimbal: {{status_age_seconds: 2}}}}}});
assert.equal(served(0).fresh, true);
assert.equal(served(900).ageSeconds, 2.9);
assert.equal(served(900).fresh, false);

// diagnosis: the wedged encoder service and a silent bus are named, and a healthy page says nothing
const {{diagnose, readinessReason}} = await load('diagnose.mjs');
const healthy = {{available: true, fresh: true, powerOn: true, readiness: {{}}, transport: {{state: 'ready'}}}};
assert.deepEqual(diagnose(healthy), []);
const wedged = {{...healthy, fresh: false, ageSeconds: 122.6, readiness: {{reason: 'waiting_for_servo42d_boot_and_can_response', power_evidence: {{state: 'gpio_high_can_silent'}}}},
  transport: {{state: 'degraded', last_error: 'GimbalCanError: encoder feedback service is closing'}}}};
const findings = diagnose(wedged);
assert.equal(findings.length, 3);
assert.match(findings[1], /LR7843/);
assert.match(findings[2], /重啟 pan-tilt-gimbal-api/);
assert.equal(readinessReason(wedged), '等待驅動器開機並回應 CAN');
assert.equal(diagnose({{available: false}}).length, 1);

// leaving the page only sends keep-alive stops when this page commanded motion
const {{createStopController}} = await load('stop.mjs');
let keepAlives = 0;
const stopModel = {{...model, api: {{clearEmergencyStopKey() {{}}, emergencyStopAll: () => {{ keepAlives += 1; }}}}}};
blocked = false;
const speed2 = createSpeedController({{model: stopModel, isBlocked: () => false, onTarget() {{}}, onReset() {{}}}});
const stops = createStopController({{model: stopModel, speed: speed2}});
stops.emergencyStopAll();
assert.equal(keepAlives, 0, 'no intent, no keep-alive stop');
speed2.command(2, 0.3);
await sleep(150);
stops.emergencyStopAll();
assert.equal(keepAlives, 1);

// system verdict: each failure is named in operator words; a quiet system is "ok"
const {{assessSystem}} = await import('file://{WEB}/system/verdict.mjs');
const good = {{
  status: {{gimbal: {{status_age_seconds: 0.4, motor_power: {{enabled: true}}, can_transport: {{state: 'ready'}}, imu: {{fresh: true}}, camera: {{enabled: false}},
    system_health: {{age_seconds: 1, temperature_c: 50, load_1m: 0.5, tailscale_backend: 'Running'}}}}}},
  link: {{ok: true, path: 'tailnet', medianMs: 60}}, cooling: {{motor: {{duty_percent: 40}}, host: {{duty_percent: 30}}}}, display: 'live',
}};
assert.equal(assessSystem(good).level, 'ok');
assert.equal(assessSystem({{...good, link: {{ok: true, path: 'tailnet', medianMs: 900}}}}).level, 'warn');
assert.equal(assessSystem({{...good, link: {{ok: false, error: '無法連線'}}}}).level, 'bad');
const stale = assessSystem({{...good, status: {{gimbal: {{...good.status.gimbal, status_age_seconds: 137}}}}}});
assert.equal(stale.level, 'bad');
assert.match(stale.reasons[0], /讀回過期 137 秒/);
const hot = structuredClone(good); hot.status.gimbal.system_health.temperature_c = 82;
assert.equal(assessSystem(hot).level, 'bad');
assert.equal(assessSystem({{...good, status: null}}).level, 'bad', 'no status at all is bad, not silently ok');
assert.equal(assessSystem({{...good, display: 'error'}}).level, 'warn');
const idleCan = structuredClone(good); idleCan.status.gimbal.can_transport = {{state: 'not_required'}}; idleCan.status.gimbal.motor_power.enabled = false;
assert.equal(assessSystem(idleCan).level, 'ok', 'motors off is idle, not a fault');

console.log('ok');
process.exit(0);
"""


@pytest.mark.skipif(shutil.which("node") is None, reason="node is required")
def test_motor_page_logic(tmp_path: Path) -> None:
    (tmp_path / "loader.mjs").write_text(LOADER, encoding="utf-8")
    (tmp_path / "check.mjs").write_text(SCRIPT, encoding="utf-8")
    result = subprocess.run(
        ["node", "--import", str(tmp_path / "loader.mjs"), str(tmp_path / "check.mjs")],
        capture_output=True, text=True, timeout=LONGER_THAN_A_STOP, check=False,
    )
    assert result.returncode == 0 and result.stdout.strip() == "ok", result.stdout + result.stderr
