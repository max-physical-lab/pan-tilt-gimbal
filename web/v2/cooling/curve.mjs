import {h} from '../ui/dom.mjs';
import {button} from '../ui/controls.mjs';

const FIELDS = [
  ['start_temperature_c', '起轉溫度 °C', 0.5],
  ['target_temperature_c', '全速溫度 °C', 0.5],
  ['minimum_duty_percent', '最低 PWM %', 1],
  ['hysteresis_c', '遲滯 °C', 0.5],
];

/** Auto-mode curve: off below start−hysteresis, minimum→100 % between start and target. */
export function mountCurve(root, model) {
  const banner = h('div', {class: 'notice', hidden: true}, '自動曲線尚未設定：自動模式會維持全速，儲存下方設定即啟用。');
  const inputs = Object.fromEntries(FIELDS.map(([key, , step]) => [key, h('input', {type: 'number', step})]));
  const form = h('div', {class: 'fields'}, FIELDS.map(([key, label]) => h('label', {}, h('span', {class: 'l'}, label), inputs[key])));
  const apply = button('儲存曲線', () => {
    model.saveSettings(Object.fromEntries(FIELDS.map(([key]) => [key, Number(inputs[key].value)])));
    dirty = false;
  });
  let dirty = false;
  for (const input of Object.values(inputs)) input.addEventListener('input', () => { dirty = true; });
  root.append(banner, form, apply);

  model.view.subscribe(view => {
    if (!view?.settings) return;
    banner.hidden = view.automatic_profile_configured !== false;
    if (dirty) return;
    for (const [key] of FIELDS) {
      if (document.activeElement !== inputs[key]) inputs[key].value = view.settings[key];
    }
  });
}
