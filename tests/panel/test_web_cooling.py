from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest
from waiting import LONGER_THAN_A_STOP

WEB = Path(__file__).parents[2] / "web"

SCRIPT = f"""
import assert from 'node:assert/strict';

// Minimal DOM: enough for h(), tile(), button() and the cooling cards to build and read back text.
class El {{
  constructor(tag) {{ this.tag = tag; this.children = []; this.attrs = {{}}; this.hidden = false; this.value = ''; this.style = {{}}; this.className = ''; this.listeners = {{}}; }}
  append(...items) {{ this.children.push(...items); }}
  replaceChildren(...items) {{ this.children = items; }}
  setAttribute(key, value) {{ this.attrs[key] = value; }}
  addEventListener(type, fn) {{ (this.listeners[type] ||= []).push(fn); }}
  get textContent() {{ return this.children.map(child => (typeof child === 'object' ? child.textContent : String(child))).join(''); }}
  set textContent(text) {{ this.children = [String(text)]; }}
  get classList() {{ return {{toggle: () => {{}}}}; }}
  all(tag) {{ return this.children.filter(child => typeof child === 'object').flatMap(child => [...(child.tag === tag ? [child] : []), ...child.all(tag)]); }}
}}
globalThis.document = {{createElement: tag => new El(tag), activeElement: null}};

const {{mountReadouts}} = await import('file://{WEB}/cooling/readouts.mjs');
const {{mountCurve}} = await import('file://{WEB}/cooling/curve.mjs');
const {{createCoolingModel}} = await import('file://{WEB}/cooling/model.mjs');
const {{powerRange, signalOf}} = await import('file://{WEB}/cooling/live.mjs');
const {{createStore}} = await import('file://{WEB}/core/store.mjs');
const format = await import('file://{WEB}/ui/format.mjs');

assert.equal(format.probeLabel, undefined, 'probe helpers are gone');
assert.equal(format.watts(12.34), '12.3 W');

const fans = [{{id: 'A', available: true, fg_hz: 50, rpm: 1500}}, {{id: 'B', available: false, signal_state: 'stuck'}}];
const motor = {{
  signal: 'power', mode: 'auto', duty_percent: 30, requested_duty_percent: 30, failsafe: false, fans,
  power_w: 12.34, power_raw_w: 14, power_available: true, power_error: null, power_source: 'ina3221',
  automatic_profile_configured: false,
  settings: {{full_scale_watts: 60, start_watts: 4, hysteresis_watts: 1, minimum_duty_percent: 15, maximum_duty_percent: 45, attack_seconds: 1, release_seconds: 20, failsafe_duty_percent: 20}},
}};
const host = {{
  signal: 'temperature', mode: 'auto', duty_percent: 40, requested_duty_percent: 40, failsafe: true, failsafe_reason: 'cpu_temperature_unavailable', fans: [],
  temperature_c: 51.2, temperature_available: true, temperature_source: 'cpu', automatic_profile_configured: false,
  settings: {{start_temperature_c: 45, target_temperature_c: 60, minimum_duty_percent: 20, hysteresis_c: 2, failsafe_duty_percent: 60}},
}};

// readouts: motor shows power (no temperature, no probe tiles); failsafe names the power reading
const model = {{view: createStore(null)}};
const root = new El('section');
mountReadouts(root, model);
model.view.set(motor);
let tiles = root.children.map(tile => tile.textContent);
assert.equal(tiles.length, 3 + fans.length, 'power, duty, mode and one tile per fan; no probe tiles');
assert.match(tiles[0], /馬達功率12\\.3 W原始 14\\.0 W/);
assert.doesNotMatch(tiles.join(''), /溫度|探針|°C/);
assert.match(tiles[3], /50\.0 Hz/);
model.view.set({{...motor, failsafe: true, failsafe_reason: 'power_unavailable', power_w: null, power_available: false, power_error: 'ina3221 offline'}});
tiles = root.children.map(tile => tile.textContent);
assert.match(tiles[0], /ina3221 offline/);
assert.match(tiles[2], /無法讀取馬達功率，保護輸出 20 %/);
model.view.set(host);
tiles = root.children.map(tile => tile.textContent);
assert.match(tiles[0], /控溫溫度51\\.2 °C/);
assert.match(tiles[2], /無可用溫度，保護輸出 60 %/);

// settings card: fields and hint follow the signal; the unconfigured-curve banner is host-only
const card = new El('section');
const saved = [];
const curveModel = {{view: createStore(null), saveSettings: values => saved.push(values)}};
mountCurve(card, curveModel);
const [banner, form, hint, apply] = card.children;
curveModel.view.set(motor);
assert.equal(form.all('input').length, 8);
assert.equal(banner.hidden, true, 'no curve banner for motor');
assert.match(form.textContent, /滿檔功率 W.*起轉功率 W.*遲滯 W.*最高 PWM %.*功率上升平滑 秒.*功率下降平滑 秒.*讀不到功率時風扇 %/);
assert.match(hint.textContent, /最高 PWM × 馬達功率 ÷ 滿檔功率/);
apply.listeners.click[0]();
assert.deepEqual(saved[0], {{full_scale_watts: 60, start_watts: 4, hysteresis_watts: 1, minimum_duty_percent: 15, maximum_duty_percent: 45, attack_seconds: 1, release_seconds: 20, failsafe_duty_percent: 20}});
curveModel.view.set(host);
assert.equal(form.all('input').length, 5);
assert.equal(banner.hidden, false, 'host keeps the unconfigured-curve banner');
assert.match(form.textContent, /起轉溫度 °C.*全速溫度 °C/);

// model: the history and stream samples carry power and no probes
class FakeSource {{ constructor(url) {{ FakeSource.last = this; this.url = url; }} close() {{}} }}
FakeSource.CLOSED = 2;
globalThis.EventSource = FakeSource;
const api = {{
  get: async path => {{ assert.match(path, /^\\/api\\/cooling\\/motor\\/history/); return {{samples: [{{age: 5, duty: 20, requested: 20, power: 3.2, fg: {{A: 100}}}}]}}; }},
  post: async () => ({{cooling: motor}}),
}};
const cooling = createCoolingModel('motor', {{api}});
await cooling.start();
FakeSource.last.onmessage({{data: JSON.stringify({{status: 'ok', cooling: motor}})}});
const [past, now] = cooling.samples.items();
assert.equal(past.power, 3.2);
assert.equal(now.power, 12.34);
assert.ok(!('probes' in past) && !('probes' in now));
assert.equal(cooling.probeIds, undefined);
cooling.stop();

// chart: power axis starts at zero, keeps a minimum span and reaches curve lines only when near
assert.equal(signalOf(motor).axis, 'W');
assert.equal(signalOf(host).axis, '°C');
const idle = powerRange([0.2, 0.3, null], motor.settings);
assert.equal(idle[0], 0);
assert.ok(idle[1] >= 5 && idle[1] < 12, 'idle motor: start line near, full-scale far');
const busy = powerRange([30, 58, 61], motor.settings);
assert.ok(busy[1] >= motor.settings.full_scale_watts, 'full-scale line is reachable when power is close');
assert.deepEqual(powerRange([], {{}}).map(Math.round), [0, 6]);
console.log('ok');
process.exit(0);
"""


@pytest.mark.skipif(shutil.which("node") is None, reason="node is required for the web module checks")
def test_cooling_page_follows_the_driving_signal(tmp_path: Path) -> None:
    check = tmp_path / "check.mjs"
    check.write_text(SCRIPT, encoding="utf-8")
    result = subprocess.run(["node", str(check)], capture_output=True, text=True, timeout=LONGER_THAN_A_STOP, check=False)
    assert result.returncode == 0 and result.stdout.strip().endswith("ok"), result.stdout + result.stderr
