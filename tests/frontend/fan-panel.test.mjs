import assert from 'node:assert/strict';
import test from 'node:test';

import {mountFanPanel} from '../../web/assets/js/fan-panel.mjs';

class Element {
  constructor(selector, mode = null) {
    this.selector = selector;
    this.value = ({
      '#fan-start-temperature': '42',
      '#fan-setting-target': '50',
      '#fan-minimum-duty': '45',
      '#fan-hysteresis': '2',
    })[selector] || '';
    this.min = ({
      '#fan-start-temperature': 30,
      '#fan-setting-target': 35,
      '#fan-minimum-duty': 20,
      '#fan-hysteresis': 0.5,
    })[selector];
    this.max = ({
      '#fan-start-temperature': 65,
      '#fan-setting-target': 75,
      '#fan-minimum-duty': 90,
      '#fan-hysteresis': 5,
    })[selector];
    this.step = ({
      '#fan-start-temperature': 0.5,
      '#fan-setting-target': 0.5,
      '#fan-minimum-duty': 1,
      '#fan-hysteresis': 0.5,
    })[selector];
    this.required = Boolean(this.step);
    this.disabled = false;
    this.hidden = false;
    this.textContent = '';
    this.className = '';
    this.dataset = mode ? {fanMode: mode} : {};
    this.listeners = new Map();
    this.attributes = new Map();
  }

  get valueAsNumber() { return this.value.trim() === '' ? NaN : Number(this.value); }

  get validity() {
    const value = this.valueAsNumber;
    const valid = (!this.required || this.value.trim() !== '')
      && (!this.value.trim() || Number.isFinite(value))
      && (!Number.isFinite(value) || this.min == null || value >= this.min)
      && (!Number.isFinite(value) || this.max == null || value <= this.max)
      && (!Number.isFinite(value) || this.step == null
        || Math.abs(value / this.step - Math.round(value / this.step)) < 1e-8);
    return {valid};
  }

  addEventListener(name, callback) {
    const listeners = this.listeners.get(name) || [];
    listeners.push(callback);
    this.listeners.set(name, listeners);
  }

  emit(name) {
    for (const callback of this.listeners.get(name) || []) callback();
  }

  setAttribute(name, value) { this.attributes.set(name, value); }
}

function createHarness() {
  const elements = new Map();
  const modes = ['auto', 'on', 'off'].map(mode => new Element(`[data-fan-mode=${mode}]`, mode));
  const documentRef = {
    querySelector(selector) {
      if (!elements.has(selector)) elements.set(selector, new Element(selector));
      return elements.get(selector);
    },
    querySelectorAll(selector) { return selector === '[data-fan-mode]' ? modes : []; },
  };
  const requests = [];
  let latestAction = Promise.resolve();
  const call = async (url, options) => {
    const settings = JSON.parse(options.body);
    requests.push({url, settings});
    return {status: 'ok', fan: {settings}};
  };
  const panel = mountFanPanel({
    documentRef,
    call,
    runAction: callback => { latestAction = Promise.resolve().then(callback); return latestAction; },
    isBusy: () => false,
    show: () => {},
  });
  return {panel, documentRef, elements, modes, requests, latestAction: () => latestAction};
}

const fan = (driver, settings = {}) => ({
  output_configured: true,
  driver,
  mode: 'auto',
  enabled: true,
  temperature_available: true,
  temperature_c: 42.8,
  duty_percent: 45,
  settings: {start_temperature_c: 42, target_temperature_c: 50, minimum_duty_percent: 45, hysteresis_c: 2, ...settings},
});

test('開關型風扇只呈現開關能力與可調的啟動溫度、回差', () => {
  const harness = createHarness();
  harness.panel.render(fan('gpio_on_off'));

  assert.equal(harness.documentRef.querySelector('#fan-duty').textContent, '開');
  assert.equal(harness.documentRef.querySelector('#fan-target-metric').hidden, true);
  assert.equal(harness.documentRef.querySelector('#fan-target-setting-row').hidden, true);
  assert.equal(harness.documentRef.querySelector('#fan-minimum-setting-row').hidden, true);
  assert.equal(harness.documentRef.querySelector('#fan-setting-target').disabled, true);
  assert.equal(harness.documentRef.querySelector('#fan-minimum-duty').disabled, true);
  assert.equal(harness.documentRef.querySelector('#fan-settings').dataset.capability, 'gpio-on-off');

  const start = harness.documentRef.querySelector('#fan-start-temperature');
  start.value = '44';
  start.emit('input');
  harness.documentRef.querySelector('#fan-save-settings').emit('click');
  return harness.latestAction().then(() => {
    assert.deepEqual(harness.requests, [{url: '/api/fan/settings', settings: {
      start_temperature_c: 44,
      hysteresis_c: 2,
    }}]);
    assert.equal(harness.documentRef.querySelector('#fan-settings-status').textContent, '設定已儲存並由控制器確認。');
  });
});

test('PWM 型風扇保留全速溫度與最低輸出設定', () => {
  const harness = createHarness();
  harness.panel.render(fan('linux_pwm_sysfs'));

  assert.equal(harness.documentRef.querySelector('#fan-target-metric').hidden, false);
  assert.equal(harness.documentRef.querySelector('#fan-target-setting-row').hidden, false);
  assert.equal(harness.documentRef.querySelector('#fan-minimum-setting-row').hidden, false);
  assert.equal(harness.documentRef.querySelector('#fan-setting-target').disabled, false);
  assert.equal(harness.documentRef.querySelector('#fan-minimum-duty').disabled, false);
  assert.equal(harness.documentRef.querySelector('#fan-settings').dataset.capability, 'pwm');
});

test('輪詢不會覆蓋尚未儲存的風扇設定草稿', () => {
  const harness = createHarness();
  harness.panel.render(fan('linux_pwm_sysfs'));
  const start = harness.documentRef.querySelector('#fan-start-temperature');
  start.value = '44';
  start.emit('input');
  harness.panel.render(fan('linux_pwm_sysfs'));

  assert.equal(start.value, '44');
  assert.match(harness.documentRef.querySelector('#fan-settings-status').textContent, /即時更新不會覆蓋草稿/);
  assert.equal(harness.documentRef.querySelector('#fan-save-settings').disabled, false);
});
