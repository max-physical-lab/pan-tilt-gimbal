from pathlib import Path
import shutil
import subprocess

import pytest


def test_pi_cooling_panel_reports_cpu_temperature_and_three_modes() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text()
    render_fan = page.split("function renderFan(fan, hostTemperature = null) {", 1)[1].split(
        "function render(data) {", 1
    )[0]

    assert 'aria-label="Pi 主機板散熱"' in page
    assert 'id="fan-cpu-temperature"' in page
    assert "fan.temperature_available" in render_fan
    assert "fan.output_configured === true" in render_fan
    assert "['auto', 'on', 'off']" in render_fan
    assert "settings.target_temperature_c" in render_fan
    assert "GPIO26 風扇" not in page
    assert 'id="fan-output-note"' not in page
    assert "只替 Pi 主機板散熱" not in page
    assert "PWM 變速待確認風扇接法" not in page
    assert "50°C 是警戒點，不是硬上限" not in page


def test_fan_panel_has_user_adjustable_curve_and_50_degree_default() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text()
    assert 'id="fan-setting-target" type="number"' in page
    assert 'value="50"' in page
    assert 'id="fan-start-temperature"' in page
    assert 'id="fan-minimum-duty"' in page
    assert 'id="fan-hysteresis"' in page
    assert "'/api/fan/settings'" in page


def test_nidec_panel_separates_power_cutoff_from_speed() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text()
    render_nidec = page.split("function renderNidecFan(fan) {", 1)[1].split(
        "function render(data) {", 1
    )[0]

    assert "2× Nidec W40S12BS4A5-07" in page
    assert "Q3 電源切斷 GPIO21" in page
    assert "Q3 共地開關" not in page
    assert "GPIO18 PWM" in render_nidec or "requested_duty_percent" in render_nidec
    assert "power_gate" in render_nidec
    assert "未設定馬達溫度門檻；自動模式會全速保護" in render_nidec
    assert "'/api/nidec-fan/status'" in page
    assert "'/api/nidec-fan/mode'" in page
    assert "'/api/nidec-fan/power'" in page
    assert "'/api/nidec-fan/pwm'" in page


def test_fan_cards_offer_auto_manual_and_hide_sensor_hints() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text()
    for text in ("DS18B20", "4.7 kΩ", "nidec-fan-sensors", "nidec-apply-duty", "nidec-manual-duty", "data-nidec-mode"):
        assert text not in page
    # Pi: auto/manual views; manual is stop/run through the existing mode API.
    assert 'data-fan-view="auto"' in page and 'data-fan-view="manual"' in page
    assert 'id="fan-manual-controls"' in page and 'id="fan-auto-controls"' in page
    assert 'data-fan-mode="off"' in page and 'data-fan-mode="on"' in page
    assert 'data-fan-mode="auto"' not in page
    assert "call('/api/fan/mode'" in page
    # Nidec: independent Q3 gate buttons plus an exponential PWM slider.
    assert 'data-nidec-view="auto"' in page and 'data-nidec-view="manual"' in page
    assert 'data-nidec-power="off"' in page and 'data-nidec-power="on"' in page
    assert 'id="nidec-pwm-slider"' in page
    assert "call('/api/nidec-fan/power'" in page
    assert "** 2 * NIDEC_PWM_PERIOD_NS" in page
    assert "Math.sqrt(" in page
    assert "const NIDEC_PWM_PERIOD_NS = 40000" in page


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise the inline browser logic")
def test_fan_view_toggle_and_nidec_slider_curve_behaviour() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text()
    runtime = r"""
const fs = require('node:fs');
const assert = require('node:assert/strict');
const page = fs.readFileSync(0, 'utf8');
const start = page.indexOf('    function renderNidecFan(fan) {');
const end = page.indexOf('    function render(data) {', start);
const hs = page.lastIndexOf("    document.querySelectorAll('[data-fan-view]')");
const he = page.indexOf("    document.querySelectorAll('#nidec-start-temperature");
assert.ok(start >= 0 && end > start && hs >= 0 && he > hs);
class El {
  constructor() { this.hidden = false; this.disabled = false; this.value = ''; this.textContent = ''; this.dataset = {}; this.attrs = {}; this.l = {}; this.className = ''; }
  setAttribute(k, v) { this.attrs[k] = v; }
  addEventListener(n, f) { this.l[n] = f; }
  get valueAsNumber() { return this.value === '' ? NaN : Number(this.value); }
}
const els = new Map();
const q = sel => { if (!els.has(sel)) els.set(sel, new El()); return els.get(sel); };
const mk = (key, val) => { const e = new El(); e.dataset[key] = val; return e; };
const lists = {
  '[data-nidec-view]': [mk('nidecView', 'auto'), mk('nidecView', 'manual')],
  '[data-nidec-power]': [mk('nidecPower', 'off'), mk('nidecPower', 'on')],
  '[data-fan-view]': [mk('fanView', 'auto'), mk('fanView', 'manual')],
};
const document = {querySelector: q, querySelectorAll: s => lists[s] || []};
const calls = [];
const action = fn => Promise.resolve().then(fn);
const call = async (url, opts) => { calls.push([url, JSON.parse(opts.body)]); return {}; };
const {createLiveSlider} = await import('file://__MJS__');
const app = new Function('document', 'call', 'action', 'createLiveSlider', `
  const show = () => {};
  let actionBusy = false, nidecSettingsDirty = false, nidecViewOverride = null, nidecLiveSlider = null, nidecFrequencyDirty = false;
  let fanViewOverride = null, lastFanStatus = null, lastFanHostTemperature = null, lastNidecStatus = null;
  const NIDEC_PWM_PERIOD_NS = 40000;
  const renderFan = () => {};
  ${page.slice(start, end)}
  ${page.slice(hs, he)}
  return {renderNidecFan};
`)(document, call, action, createLiveSlider);
const fan = (mode, gate, duty) => ({output_configured: true, mode, duty_percent: duty, power_gate: {enabled: gate}, settings: {}});

app.renderNidecFan(fan('auto', true, 50));
assert.equal(q('#nidec-auto-controls').hidden, false);
assert.equal(q('#nidec-manual-controls').hidden, true);
lists['[data-nidec-view]'][1].l.click();
assert.equal(q('#nidec-manual-controls').hidden, false);
assert.equal(q('#nidec-auto-controls').hidden, true);
// slider position is the inverse of the squared curve; Q3 stopped still enables the slider
app.renderNidecFan(fan('manual', false, 25));
assert.equal(q('#nidec-pwm-slider').value, '500');
assert.equal(q('#nidec-pwm-slider').disabled, false);
assert.equal(lists['[data-nidec-power]'][0].disabled, true); // already stopped
assert.equal(lists['[data-nidec-power]'][1].disabled, false);
assert.match(q('#nidec-pwm-readout').textContent, /25%/);
// Q3 buttons hit /power only
lists['[data-nidec-power]'][1].l.click();
// dragging posts live (coalesced to the latest value); duty_ns = (v/1000)^2 * period; low end finer than linear
q('#nidec-pwm-slider').value = '500';
q('#nidec-pwm-slider').l.input();
q('#nidec-pwm-slider').l.change();
q('#nidec-pwm-slider').value = '100';
q('#nidec-pwm-slider').l.change();
for (let i = 0; i < 5; i++) await new Promise(r => setImmediate(r));
assert.deepEqual(calls.filter(c => c[0].endsWith('/power')), [['/api/nidec-fan/power', {enabled: true}]]);
assert.deepEqual(calls.filter(c => c[0].endsWith('/pwm')).map(c => c[1].duty_ns), [10000, 400]);
assert.equal(calls.length, 3);
// without speed control the PWM slider, minimum PWM and fake RPM are hidden
app.renderNidecFan({...fan('manual', true, 100), control_capability: 'on_off', powered: true});
assert.equal(q('#nidec-pwm-control').hidden, true);
assert.equal(q('#nidec-minimum-duty-field').hidden, true);
assert.equal(q('#nidec-fan-duty').textContent, '運轉');
assert.equal(q('#nidec-fan-duty-label').textContent, '風扇輸出');
assert.match(q('#nidec-fan-rpm').textContent, /未測量/);
assert.equal(q('#nidec-pwm-readout').textContent, '僅開／關');
assert.equal(q('#nidec-minimum-duty').value, '45');
app.renderNidecFan({...fan('manual', false, 0), control_capability: 'on_off', powered: false});
assert.equal(q('#nidec-fan-duty').textContent, '停止');
// gate PWM: slider stays, the frequency field appears with the live value, and no fake RPM is shown
app.renderNidecFan({...fan('manual', true, 25), control_capability: 'variable_speed', speed_control: 'gate_pwm',
  powered: true, tachometer: {signal_state: 'disabled'}, power_gate: {enabled: true, pwm: {frequency_hz: 10000}}});
assert.equal(q('#nidec-pwm-control').hidden, false);
assert.equal(q('#nidec-gate-frequency-field').hidden, false);
assert.equal(q('#nidec-gate-frequency').value, '10000');
assert.equal(q('#nidec-fan-duty-label').textContent, '要求／Q3 導通比');
assert.match(q('#nidec-fan-rpm').textContent, /未測量/);
app.renderNidecFan({...fan('manual', true, 100), control_capability: 'on_off', powered: true});
assert.equal(q('#nidec-gate-frequency-field').hidden, true);
// returning to auto uses the mode API and clears the manual override
lists['[data-nidec-view]'][0].l.click();
await new Promise(r => setImmediate(r));
assert.deepEqual(calls[3], ['/api/nidec-fan/mode', {mode: 'auto'}]);
})().catch(e => { console.error(e); process.exitCode = 1; });
""".replace("const fs = require", "(async () => {\nconst fs = require", 1).replace(
        "__MJS__", str(Path(__file__).parents[1] / "web" / "gimbal_control_interlocks.mjs")
    )
    result = subprocess.run(
        [shutil.which("node") or "node", "-e", runtime], input=page, text=True, capture_output=True, check=False
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_panel_mutations_use_idempotency_and_reconcile_ambiguous_responses() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text()
    client = (Path(__file__).parents[1] / "web" / "gimbal_control_api_client.mjs").read_text()
    assert "headers.set('Idempotency-Key', idempotencyKey)" in client
    assert "pending?.owner === ownerAtSubmit" in client
    assert "controlOwnerInstanceId" in client
    assert "retry_requires_new_key" in client
    assert "control_owner_instance_id" in client
    assert "重做相同操作會沿用" in client
    assert "keepalive: true" in client
    assert "apiClient.emergencyStopAll();" in page
    assert "navigator.sendBeacon('/api/motor/speed'" not in page


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise the browser API module")
def test_non_motor_and_legacy_controls_have_scoped_idempotency() -> None:
    client_path = Path(__file__).parents[1] / "web" / "gimbal_control_api_client.mjs"
    runtime = r"""
const assert = require('node:assert/strict');
const {pathToFileURL} = require('node:url');
const requests = [];
const response = () => ({ok: true, status: 200, headers: new Headers(), json: async () => ({status: 'ok'})});
(async () => {
  const {createGimbalControlApiClient} = await import(pathToFileURL(process.argv[1]).href);
  const client = createGimbalControlApiClient({fetchImpl: async (path, options) => {
    requests.push({path, options});
    return response();
  }});
  const setStatus = data => client.observeStatus({...data, _client_rtt_ms: 2});
  await client.call('/api/fan/mode', {method: 'POST', body: JSON.stringify({mode: 'on'})});
  await client.call('/api/camera/power', {method: 'POST', body: JSON.stringify({enabled: true})});
  assert.equal(requests[0].options.headers.get('Idempotency-Key'), null);
  assert.match(requests[1].options.headers.get('Idempotency-Key'), /^camera\.[0-9a-z]+\.[a-f0-9-]{36}$/);
  await assert.rejects(
    client.call('/api/motor/stop', {method: 'POST', body: JSON.stringify({node_id: 1})}),
    /控制服務狀態尚未就緒/,
  );
  assert.equal(requests.length, 2); // fail closed before any CAN mutation request

  setStatus({status: 'ok', gimbal: {axes: []}}); // confirmed legacy monolith response shape
  await client.call('/api/motor/stop', {method: 'POST', body: JSON.stringify({node_id: 1})});
  assert.equal(requests[2].options.headers.get('Idempotency-Key'), null);

  setStatus({status: 'ok', gimbal: {control_owner_instance_id: null}}); // new facade capability, incomplete identity
  await assert.rejects(
    client.call('/api/motor/stop', {method: 'POST', body: JSON.stringify({node_id: 1})}),
    /控制服務狀態尚未就緒/,
  );
  assert.equal(requests.length, 3); // a broken new facade must not downgrade to legacy

  setStatus({
    status: 'ok',
    gimbal: {
      control_owner_instance_id: 'a'.repeat(32),
      control_owner_time_unix_ms: Date.now(),
    },
  });
  await client.call('/api/motor/stop', {method: 'POST', body: JSON.stringify({node_id: 1})});
  assert.match(requests[3].options.headers.get('Idempotency-Key'), /^a{32}\.[0-9a-z]+\.[a-f0-9-]{36}$/);
})().catch(error => { console.error(error); process.exitCode = 1; });
"""
    subprocess.run(
        [shutil.which("node") or "node", "-e", runtime, str(client_path)],
        check=True,
        timeout=5,
    )


def test_digital_fan_mode_keeps_auto_controls_but_never_offers_pwm_duty() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text()
    render_fan = page.split("function renderFan(fan, hostTemperature = null) {", 1)[1].split(
        "function render(data) {", 1
    )[0]

    assert "fan.driver === 'gpio_on_off'" in render_fan
    assert "const pwmOutput = connected && fan.driver === 'linux_pwm_sysfs'" in render_fan
    assert "fan-minimum-duty').disabled = !pwmOutput" in render_fan
    assert "fan.enabled ? '開' : '關'" in render_fan


def test_legacy_gpio_status_is_truthful_and_disables_pwm_controls() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text()
    render_fan = page.split("function renderFan(fan, hostTemperature = null) {", 1)[1].split(
        "function render(data) {", 1
    )[0]

    assert "fan.mode === 'gpio_controlled'" in render_fan
    assert "fan.enabled ? 'GPIO 開' : 'GPIO 關'" in render_fan
    assert "fan.enabled ? '開' : '關'" in render_fan
    assert "legacyGpio || selected" in render_fan
    assert "自動溫控與變速尚未部署" in render_fan
    assert "renderFan(data.gimbal.fan || null, health.temperature_c)" in page
    assert "Number.isFinite(Number(hostTemperature))" in render_fan


def test_live_fan_refresh_preserves_unsaved_values_until_server_confirms_save() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text()
    render_fan = page.split("function renderFan(fan, hostTemperature = null) {", 1)[1].split(
        "function render(data) {", 1
    )[0]
    save_handler = page.split("document.querySelector('#fan-save-settings').addEventListener('click', () => {", 1)[1].split(
        "document.querySelectorAll('[data-telemetry-window]')", 1
    )[0]

    assert "let fanSettingsDirty = false" in page
    assert "fanSettingsDirty = !current || !fanSettingsMatch(current, actual)" in page
    assert "if (!fanSettingsSubmissionInFlight)" in render_fan
    assert "fanSettingsSubmissionInFlight = settings" in save_handler
    assert "applyFanSettingsReadback(response, settings)" in save_handler
    assert "fanSettingsReadbackMissing = true" in page
    assert 'id="fan-settings-status" class="fan-settings-status" role="status" aria-live="polite"' in page
    assert 'id="fan-restore-settings"' in page
    assert "fanSettingsConflict = true" in render_fan
    assert "全速溫度需至少高於開始散熱 2°C" in page
    assert "草稿已保留" in page
    assert "if (status.textContent !== message) status.textContent = message" in page


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise the inline browser logic")
def test_fan_settings_draft_conflict_restore_save_and_retry_transitions() -> None:
    page = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text()
    runtime = r"""
const fs = require('node:fs');
const assert = require('node:assert/strict');
const page = fs.readFileSync(0, 'utf8');
const helpersStart = page.indexOf('    let fanSettingsDirty = false;');
const helpersEnd = page.indexOf('    function render(data) {', helpersStart);
const handlersStart = page.indexOf('    FAN_SETTING_FIELDS.forEach(([selector]) => {', helpersEnd);
const handlersEnd = page.indexOf("    document.querySelectorAll('[data-telemetry-window]')", handlersStart);
assert.ok(helpersStart >= 0 && helpersEnd > helpersStart && handlersStart > helpersEnd && handlersEnd > handlersStart);

class Element {
  constructor(selector, attrs = {}) {
    this.selector = selector;
    this.value = attrs.value || '';
    this.min = attrs.min;
    this.max = attrs.max;
    this.step = attrs.step;
    this.required = Boolean(attrs.required);
    this.disabled = false;
    this.customError = '';
    this.listeners = {};
    this.dataset = {};
    this._textContent = '';
    this.textContentWrites = 0;
    this.hidden = false;
    this.className = '';
    this.attributes = {};
  }
  get textContent() { return this._textContent; }
  set textContent(value) {
    const next = String(value);
    if (this._textContent !== next) this.textContentWrites += 1;
    this._textContent = next;
  }
  get valueAsNumber() { return this.value.trim() === '' ? NaN : Number(this.value); }
  get validity() {
    const value = this.valueAsNumber;
    let valid = !this.customError && (!this.required || this.value.trim() !== '');
    if (this.value.trim() !== '' && !Number.isFinite(value)) valid = false;
    if (Number.isFinite(value) && this.min != null && value < Number(this.min)) valid = false;
    if (Number.isFinite(value) && this.max != null && value > Number(this.max)) valid = false;
    if (Number.isFinite(value) && this.step != null) {
      const base = this.min == null ? 0 : Number(this.min);
      if (Math.abs((value - base) / Number(this.step) - Math.round((value - base) / Number(this.step))) > 1e-8) valid = false;
    }
    return {valid};
  }
  setCustomValidity(message) { this.customError = message; }
  addEventListener(name, callback) { this.listeners[name] = callback; }
  setAttribute(name, value) { this.attributes[name] = value; }
  emit(name) { return this.listeners[name]?.(); }
}

const attrs = {
  '#fan-start-temperature': {value: '42', min: 30, max: 65, step: 0.5, required: true},
  '#fan-setting-target': {value: '50', min: 35, max: 75, step: 0.5, required: true},
  '#fan-minimum-duty': {value: '45', min: 20, max: 90, step: 1, required: true},
  '#fan-hysteresis': {value: '2', min: 0.5, max: 5, step: 0.5, required: true},
};
const elements = new Map();
const modes = ['auto', 'on', 'off'].map(mode => {
  const button = new Element(`[data-fan-mode=${mode}]`);
  button.dataset.fanMode = mode;
  return button;
});
const document = {
  querySelector(selector) {
    if (!elements.has(selector)) elements.set(selector, new Element(selector, attrs[selector] || {}));
    return elements.get(selector);
  },
  querySelectorAll(selector) { return selector === '[data-fan-mode]' ? modes : []; },
};
let callImpl = async (_url, options) => ({status: 'ok', fan: {settings: JSON.parse(options.body)}});
let lastRequest = null;
let actionPromise = Promise.resolve();
const call = (url, options) => {
  lastRequest = {url, options};
  return callImpl(url, options);
};
const action = fn => {
  actionPromise = Promise.resolve().then(fn).catch(() => {});
  return actionPromise;
};
const show = () => {};
const logic = page.slice(helpersStart, helpersEnd);
const handlers = page.slice(handlersStart, handlersEnd);
const app = new Function('document', 'show', 'call', 'action', `
  let actionBusy = false;
  ${logic}
  ${handlers}
  return {
    renderFan,
    el: selector => document.querySelector(selector),
    state: () => ({dirty: fanSettingsDirty, conflict: fanSettingsConflict, inFlight: fanSettingsSubmissionInFlight, mismatch: fanSettingsReadbackMismatch, missing: fanSettingsReadbackMissing, saved: fanSettingsSaved, baseline: fanSettingsBaseline, latest: fanSettingsLatest, current: currentFanSettings()}),
  };
`)(document, show, call, action);
const makeFan = (settings, driver = 'linux_pwm_sysfs') => ({
  output_configured: true, driver, mode: 'auto', enabled: true,
  temperature_available: true, temperature_c: 42.8, duty_percent: 45,
  settings: {...settings},
});
const base = {start_temperature_c: 42, target_temperature_c: 50, minimum_duty_percent: 45, hysteresis_c: 2};
const tick = () => new Promise(resolve => setImmediate(resolve));

(async () => {
  app.renderFan(makeFan(base));
  assert.equal(app.el('#fan-start-temperature').value, '42');
  const statusWrites = app.el('#fan-settings-status').textContentWrites;
  app.renderFan(makeFan(base));
  assert.equal(app.el('#fan-settings-status').textContentWrites, statusWrites); // don't re-announce unchanged live status

  app.el('#fan-start-temperature').value = '44';
  app.el('#fan-start-temperature').emit('input');
  app.renderFan(makeFan(base)); // stale 1.5-second poll must not replace the draft
  assert.equal(app.el('#fan-start-temperature').value, '44');
  assert.equal(app.state().dirty, true);
  assert.equal(app.el('#fan-save-settings').disabled, false);

  app.el('#fan-start-temperature').value = '42';
  app.el('#fan-start-temperature').emit('input');
  assert.equal(app.state().dirty, false); // reverting to server value clears dirty state
  assert.equal(app.el('#fan-save-settings').disabled, true);

  app.el('#fan-start-temperature').value = '44';
  app.el('#fan-start-temperature').emit('input');
  app.renderFan(makeFan({...base, start_temperature_c: 43, hysteresis_c: 3}));
  assert.equal(app.el('#fan-start-temperature').value, '44');
  assert.equal(app.state().conflict, true);
  assert.equal(app.el('#fan-save-settings').textContent, '覆蓋並儲存');
  app.el('#fan-restore-settings').emit('click');
  assert.equal(app.el('#fan-start-temperature').value, '43');
  assert.equal(app.state().dirty, false);
  assert.equal(app.state().conflict, false, JSON.stringify(app.state()));

  app.el('#fan-setting-target').value = '55';
  app.el('#fan-setting-target').emit('input');
  app.el('#fan-save-settings').emit('click');
  let resolveReply;
  callImpl = () => new Promise(resolve => { resolveReply = resolve; });
  await tick();
  assert.equal(lastRequest.url, '/api/fan/settings');
  assert.equal(JSON.parse(lastRequest.options.body).target_temperature_c, 55);
  assert.ok(app.state().inFlight);
  app.el('#fan-setting-target').value = '50'; // deliberately change back to the old server value during the POST
  app.el('#fan-setting-target').emit('input');
  app.el('#fan-hysteresis').value = '3'; // user keeps editing while POST is unresolved
  app.el('#fan-hysteresis').emit('input');
  app.renderFan(makeFan({...base, start_temperature_c: 43, target_temperature_c: 55})); // server applies POST before its reply arrives
  assert.equal(app.el('#fan-setting-target').value, '50');
  assert.equal(app.el('#fan-hysteresis').value, '3');
  const submitted = JSON.parse(lastRequest.options.body);
  resolveReply({status: 'ok', fan: {settings: submitted}});
  await actionPromise; await tick();
  assert.equal(app.state().inFlight, null);
  assert.equal(app.state().dirty, true); // post-submit edit remains a draft
  assert.equal(app.el('#fan-setting-target').value, '50');
  assert.equal(app.el('#fan-hysteresis').value, '3');
  assert.equal(app.el('#fan-save-settings').disabled, false);

  callImpl = async (_url, options) => ({status: 'ok', fan: {settings: JSON.parse(options.body)}});
  app.el('#fan-save-settings').emit('click');
  await actionPromise; await tick();
  assert.equal(app.state().dirty, false);
  assert.equal(app.state().saved, true); // POST readback confirms this page's write

  app.el('#fan-start-temperature').value = '46';
  app.el('#fan-start-temperature').emit('input');
  app.el('#fan-setting-target').value = '47';
  app.el('#fan-setting-target').emit('input');
  assert.equal(app.el('#fan-save-settings').disabled, true); // target must be >= start + 2°C
  assert.match(app.el('#fan-settings-status').textContent, /至少高於開始散熱 2°C/);
  app.el('#fan-restore-settings').emit('click');

  app.el('#fan-start-temperature').value = '44';
  app.el('#fan-start-temperature').emit('input');
  callImpl = async (_url, options) => {
    const sent = JSON.parse(options.body);
    return {status: 'ok', fan: {settings: {...sent, start_temperature_c: 43}}};
  };
  app.el('#fan-save-settings').emit('click');
  await actionPromise; await tick();
  assert.equal(app.state().mismatch, true);
  assert.equal(app.state().conflict, true);
  assert.equal(app.el('#fan-start-temperature').value, '44');
  assert.equal(app.el('#fan-save-settings').disabled, false);
  assert.match(app.el('#fan-settings-status').textContent, /回讀值與送出不同/);
  app.renderFan(makeFan({...base, start_temperature_c: 43, hysteresis_c: 3}));
  assert.equal(app.state().conflict, false, JSON.stringify(app.state()));
  assert.equal(app.state().mismatch, true);
  assert.match(app.el('#fan-settings-status').textContent, /回讀值與送出不同/); // known mismatch stays distinct from missing readback
  assert.doesNotMatch(app.el('#fan-settings-status').textContent, /尚未取得控制器回讀/);
  app.el('#fan-restore-settings').emit('click');

  app.el('#fan-start-temperature').value = '44';
  app.el('#fan-start-temperature').emit('input');
  callImpl = async () => ({status: 'ok'}); // successful response without a settings readback
  app.el('#fan-save-settings').emit('click');
  await actionPromise; await tick();
  assert.equal(app.state().missing, true);
  assert.match(app.el('#fan-settings-status').textContent, /尚未取得控制器回讀/);
  app.renderFan(makeFan({...base, start_temperature_c: 43, hysteresis_c: 3})); // the next live poll supplies current controller state
  assert.equal(app.state().missing, false);
  assert.equal(app.state().mismatch, false);
  assert.doesNotMatch(app.el('#fan-settings-status').textContent, /尚未取得控制器回讀/);
  app.el('#fan-restore-settings').emit('click');

  app.el('#fan-start-temperature').value = '44';
  app.el('#fan-start-temperature').emit('input');
  app.renderFan(makeFan({...base, start_temperature_c: 44, target_temperature_c: 50, hysteresis_c: 3}));
  assert.equal(app.state().dirty, false);
  assert.equal(app.state().saved, false); // external matching value is synced, not falsely attributed to this page

  app.el('#fan-hysteresis').value = '4';
  app.el('#fan-hysteresis').emit('input');
  callImpl = async () => { throw new Error('offline'); };
  app.el('#fan-save-settings').emit('click');
  await actionPromise; await tick();
  assert.equal(app.state().dirty, true);
  assert.equal(app.el('#fan-save-settings').disabled, false); // failure retains a retryable draft
  assert.match(app.el('#fan-settings-status').textContent, /儲存失敗/);

  app.renderFan(makeFan({...base, start_temperature_c: 44, target_temperature_c: 55, hysteresis_c: 3}, 'gpio_on_off'));
  assert.equal(app.el('#fan-minimum-duty').disabled, true);
  app.el('#fan-start-temperature').value = '45';
  app.el('#fan-start-temperature').emit('input');
  callImpl = async (_url, options) => ({status: 'ok', fan: {settings: JSON.parse(options.body)}});
  app.el('#fan-save-settings').emit('click');
  await actionPromise; await tick();
  assert.equal(Object.hasOwn(JSON.parse(lastRequest.options.body), 'minimum_duty_percent'), false);
})().catch(error => { console.error(error); process.exitCode = 1; });
"""
    result = subprocess.run(
        [shutil.which("node") or "node", "-e", runtime],
        input=page,
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
