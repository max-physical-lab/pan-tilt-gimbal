from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

from test_web_motor import LOADER, MOTOR
from waiting import LONGER_THAN_A_STOP

# Pure logic behind the three trajectory charts and the limits panel, run under node.
SCRIPT = f"""
import assert from 'node:assert/strict';
const load = name => import('file://{MOTOR}/' + name);
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));

// derivative of a smooth velocity gives acceleration; noise is averaged, constants stay constant
const {{smooth, differentiate, deriveKinematics, sampleAt}} = await load('derive.mjs');
const t = Array.from({{length: 200}}, (_, i) => i * 0.02);
const ramp = t.map(x => 3 * x);
const slopes = differentiate(t, ramp);
assert.ok(slopes.every(value => Math.abs(value - 3) < 1e-9));
assert.ok(smooth(t, t.map(() => 5)).every(value => value === 5));
const noisy = t.map((x, i) => 3 * x + (i % 2 ? 0.3 : -0.3));
const kin = deriveKinematics(t, noisy);
const mid = kin.a.slice(60, 140);
assert.ok(mid.every(value => Math.abs(value - 3) < 1.5), 'smoothing keeps the trend of a noisy ramp');
assert.equal(sampleAt([0, 1], [0, 10], 0.25), 2.5);
assert.equal(sampleAt([0, 1], [0, 10], 2), null);
assert.equal(deriveKinematics([0], [null]).a[0], null, 'a missing sample stays missing');

// chart spec: caps sit at 80 % of the half-height, over-limit series carry the alert limit
const {{buildChartSpec, CAP_FRACTION, CHARTS}} = await load('trajectory-charts.mjs');
assert.equal(CAP_FRACTION, 0.8);
const axis = (cap, f5 = 14) => ({{limits: {{max_velocity_dps: cap, max_acceleration_dps2: 20, max_jerk_dps3: 80}}, f5_effective_velocity_dps: f5,
  velocity: [0, 5, 0], acceleration: [0, 1, 0], jerk: [0, 2, 0], start: 0, target: 10, peaks: {{}}}});
const plan = {{time: [0, 1, 2], duration_seconds: 2, axes: {{'1': axis(15), '2': axis(15, 13.5)}}}};
const velocity = CHARTS.find(chart => chart.key === 'velocity');
const all = new Set(['plan1', 'plan2', 'meas1', 'meas2']);
const spec = buildChartSpec(velocity, {{plan, measured: {{}}, cursor: null}}, all);
assert.deepEqual(spec.axes.left.range, [-15 / 0.8, 15 / 0.8]);
assert.equal(spec.series.length, 2, 'before a run: two curves');
assert.ok(spec.hlines.some(line => line.y === 15) && spec.hlines.some(line => line.y === -15));
assert.ok(spec.hlines.some(line => line.y === 13.5), 'the F5 effective cap is drawn on the velocity chart');
assert.ok(spec.series.every(series => series.over.limit === 15));
const measured = {{1: {{t: [0, 1], v: [0, 4], a: [0, 1], j: [0, 0]}}, 2: {{t: [0, 1], v: [0, 3], a: [0, 1], j: [0, 0]}}}};
assert.equal(buildChartSpec(velocity, {{plan, measured, cursor: 1}}, all).series.length, 4, 'after a run: four curves');
assert.equal(buildChartSpec(velocity, {{plan, measured, cursor: 1}}, new Set(['plan1'])).series.length, 1, 'checkboxes hide curves');
assert.equal(buildChartSpec(velocity, {{plan, measured, cursor: 1}}, all).vlines.length, 1);
const mixed = {{...plan, axes: {{'1': axis(15), '2': axis(30)}}}};
assert.equal(buildChartSpec(velocity, {{plan: mixed, measured: {{}}, cursor: null}}, all).axes.left.range[1], 30 / 0.8, 'the larger cap sets the scale');

// F5 speed field: the same integer rule as the backend
const {{f5Field}} = await load('limits-panel.mjs');
assert.equal(f5Field(15, 6, 0.97), 14);
assert.equal(f5Field(15, 4, 0.97), 9);
assert.equal(f5Field(960, 6, 0.97), 931);

// trajectory model: preview while idle, frozen plan + measured curves during a run, clear on edit
const {{createTrajectoryModel}} = await load('trajectory-model.mjs');
const calls = [];
let monotonic = 100;
const fake = {{
  call: async url => {{
    calls.push(url);
    if (url.includes('/preview')) return {{status: 'ok', duration_seconds: 2, time: [0, 2], axes: {{}}, tag: calls.length}};
    if (url.includes('/position/trace')) return {{latest_sequence: 5, samples: url.includes('999999999') ? [] : [{{sequence: 6, monotonic}}]}};
    if (url.includes('encoder-trace')) {{
      if (url.includes('999999999')) return {{latest_sequence: 10, samples: []}};
      monotonic += 0.03;
      return {{latest_sequence: 11, samples: [{{sequence: 11, monotonic, encoder_velocity_degrees_per_second: 4}}, {{sequence: 12, monotonic: monotonic + 0.03, encoder_velocity_degrees_per_second: 5}}]}};
    }}
    throw new Error('unexpected ' + url);
  }},
}};
const traj = createTrajectoryModel({{model: fake}});
traj.request({{pan: 1, tilt: 2, tRef: 3, rate: 100}}, {{ready: false}});
assert.match(traj.state.get().error, /參考位置/);
traj.request({{pan: 1, tilt: 2, tRef: 3, rate: 100}});
traj.request({{pan: 5, tilt: 2, tRef: 3, rate: 100}});
await sleep(450);
assert.equal(calls.filter(url => url.includes('/preview')).length, 1, 'rapid edits collapse into one preview request');
assert.ok(calls.at(-1).includes('pan=5'));
const planned = traj.state.get().preview;
assert.ok(planned);
assert.equal(await traj.beginRun(), true);
assert.equal(traj.state.get().phase, 'running');
traj.request({{pan: 9, tilt: 9, tRef: 9, rate: 100}});
await sleep(500);
assert.equal(calls.filter(url => url.includes('/preview')).length, 1, 'the plan is frozen while running');
assert.equal(traj.state.get().plan, planned);
assert.ok(traj.state.get().measured[1].t.length >= 2, 'measured samples are collected relative to the path start');
const rest = {{1: {{state: 'settled'}}, 2: {{state: 'settled'}}}};
const moving = {{1: {{state: 'moving'}}, 2: {{state: 'moving'}}}};
traj.started({{path: {{state: 'running'}}, motion: moving}});
assert.equal(traj.state.get().phase, 'running');
traj.observe({{path: {{state: 'settled'}}, motion: rest}});
await sleep(100);
assert.equal(traj.state.get().phase, 'done');
traj.request({{pan: 7, tilt: 2, tRef: 3, rate: 100}});
await sleep(450);
assert.equal(traj.state.get().phase, 'idle', 'editing after a finished run returns to live preview');
assert.deepEqual(traj.state.get().measured, {{}});
assert.equal(await traj.beginRun(), true);
traj.started({{path: {{state: 'running'}}, motion: moving}});
traj.observe({{path: {{state: 'power_off'}}, motion: {{1: {{state: 'speed'}}, 2: {{state: 'speed'}}}}}});
await sleep(100);
assert.equal(traj.state.get().phase, 'fault', 'a path the power-off ended is not collected any longer');

// every way a path can end ends the run and its trace requests; what the previous path left behind does not
for (const [ending, phase] of [['complete', 'done'], ['cancelled', 'done'], ['already_at_target', 'done'], ['fault', 'fault'], ['power_off', 'fault']]) {{
  traj.request({{pan: 7, tilt: 2, tRef: 3, rate: 100}});
  await sleep(300);
  assert.equal(await traj.beginRun(), true);
  traj.observe({{path: {{state: ending}}, motion: rest}});
  await sleep(50);
  assert.equal(traj.state.get().phase, 'running', `the previous path's ${{ending}} ended a run that has not started`);
  if (ending !== 'already_at_target') traj.started({{path: {{state: 'running'}}, motion: moving}});
  else traj.started({{path: {{state: ending}}, motion: rest}});
  traj.observe({{path: {{state: ending}}, motion: rest}});
  await sleep(100);
  assert.equal(traj.state.get().phase, phase, ending);
  const asked = calls.length;
  await sleep(600);
  assert.equal(calls.length, asked, `${{ending}}: still asking for the trace`);
}}
// the start button: the run begins before the start is sent, and is told how it was answered
{{
  const element = () => ({{style: {{}}, dataset: {{}}, options: [], children: [], listeners: {{}}, classList: {{add() {{}}, toggle() {{}}}},
    append(...nodes) {{ this.children.push(...nodes); }}, replaceChildren(...nodes) {{ this.children = nodes; }}, setAttribute() {{}}, removeAttribute() {{}},
    addEventListener(name, listener) {{ this.listeners[name] = listener; }}}});
  globalThis.document = {{createElement: element, createTextNode: text => ({{text}})}};
  globalThis.Node = class {{}};
  const {{createStore}} = await import('file://{MOTOR}/../core/store.mjs');
  const {{buildSnapshot}} = await load('snapshot.mjs');
  const {{mountPosePanel}} = await load('pose-panel.mjs');
  const order = [];
  let accepted = true;
  const root = element();
  mountPosePanel(root, {{
    model: {{snapshot: createStore(buildSnapshot({{}})), busy: createStore(false)}}, mode: createStore('pose'),
    pose: {{move: async () => {{ order.push('move'); return accepted; }}}},
    hooks: {{beforeMove: async () => order.push('begin'), moveStarted: () => order.push('started'), moveFailed: () => order.push('failed')}},
  }});
  const all = node => [node, ...(node.children || []).flatMap(all)];
  const press = all(root).filter(node => node.listeners?.click)[1].listeners.click;
  await press();
  accepted = false;
  await press();
  assert.deepEqual(order, ['begin', 'move', 'started', 'begin', 'move', 'failed']);
}}
console.log('ok');
process.exit(0);
"""


@pytest.mark.skipif(shutil.which("node") is None, reason="node is required")
def test_trajectory_logic(tmp_path: Path) -> None:
    (tmp_path / "loader.mjs").write_text(LOADER, encoding="utf-8")
    (tmp_path / "check.mjs").write_text(SCRIPT, encoding="utf-8")
    result = subprocess.run(
        ["node", "--import", str(tmp_path / "loader.mjs"), str(tmp_path / "check.mjs")],
        capture_output=True, text=True, timeout=LONGER_THAN_A_STOP, check=False,
    )
    assert result.returncode == 0 and result.stdout.strip() == "ok", result.stdout + result.stderr
