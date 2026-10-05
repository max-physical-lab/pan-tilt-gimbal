import {h} from '../ui/dom.mjs';
import {segmented, slider} from '../ui/controls.mjs';
import {hertz, percent} from '../ui/format.mjs';

const ACTUATOR_TEXT = {
  pwm_wire: gpio => `風扇自帶 PWM 線 · GPIO${gpio} · 開漏`,
  mosfet_pwm: gpio => `Q2 MOSFET 閘極 · GPIO${gpio} · 硬體 PWM`,
  mosfet_onoff: gpio => `Q2 MOSFET 閘極 · GPIO${gpio} · 僅開關`,
};

/** Mode buttons, the speed slider, and (when the backend offers choices) the PWM frequency. */
export function mountControl(root, model, {sliderStep}) {
  const caption = h('div', {class: 'l'});
  const readout = h('span', {class: 'v small'}, '—');
  const hint = h('div', {class: 'l'});
  const modes = segmented([{value: 'auto', label: '自動'}, {value: 'full', label: '全速'}, {value: 'stop', label: '停止'}], model.setMode);
  const speed = slider({step: sliderStep, onChange: value => { readout.textContent = percent(value); model.setDuty(value); }});
  const frequency = h('div', {class: 'freq'});
  let frequencyButtons = null;
  root.append(caption, modes.el, h('div', {class: 'l'}, '手動速度 ', readout), speed.el, hint, frequency);

  model.view.subscribe(view => {
    if (!view) return;
    caption.textContent = (ACTUATOR_TEXT[view.actuator] || (() => view.actuator))(view.gpio);
    modes.set(view.mode);
    speed.sync(view.duty_percent);
    if (view.mode !== 'manual') readout.textContent = percent(view.duty_percent);
    hint.textContent = view.stall_percent ? `低於約 ${view.stall_percent} % 風扇不轉` : '';
    frequency.hidden = !view.frequency_choices_hz.length;
    if (view.frequency_choices_hz.length && !frequencyButtons) {
      frequencyButtons = segmented(view.frequency_choices_hz.map(hz => ({value: hz, label: hertz(hz)})), model.setFrequency);
      frequency.append(h('div', {class: 'l'}, 'PWM 頻率'), frequencyButtons.el);
    }
    frequencyButtons?.set(view.frequency_hz);
  });
}
