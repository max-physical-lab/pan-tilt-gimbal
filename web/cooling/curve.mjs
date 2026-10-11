import {h} from '../ui/dom.mjs';
import {button} from '../ui/controls.mjs';

const FIELDS = {
  power: [
    ['full_scale_watts', '滿檔功率 W', 1],
    ['start_watts', '起轉功率 W', 0.5],
    ['hysteresis_watts', '遲滯 W', 0.5],
    ['minimum_duty_percent', '最低 PWM %', 1],
    ['maximum_duty_percent', '最高 PWM %', 1],
    ['attack_seconds', '功率上升平滑 秒', 0.1],
    ['release_seconds', '功率下降平滑 秒', 1],
    ['failsafe_duty_percent', '讀不到功率時風扇 %', 1],
  ],
  temperature: [
    ['start_temperature_c', '起轉溫度 °C', 0.5],
    ['target_temperature_c', '全速溫度 °C', 0.5],
    ['minimum_duty_percent', '最低 PWM %', 1],
    ['hysteresis_c', '遲滯 °C', 0.5],
    ['failsafe_duty_percent', '無溫度時風扇 %', 1],
  ],
};

const HINT = {
  power: 'PWM = 最高 PWM × 馬達功率 ÷ 滿檔功率（不低於最低 PWM）；功率低於起轉功率減遲滯時風扇關閉。「讀不到功率時風扇 %」是無法讀取馬達功率時的保護輸出，調高較保守。',
  temperature: '「無溫度時風扇 %」：自動模式讀不到溫度時使用的輸出；調高較保守，調低代表你接受沒有溫度時散熱不足。',
};

/** Auto-mode settings; the fields follow the signal that drives the fan (motor power or CPU temperature). */
export function mountCurve(root, model) {
  const banner = h('div', {class: 'notice', hidden: true}, '自動曲線尚未設定：自動模式會維持全速，儲存下方設定即啟用。');
  const form = h('div', {class: 'fields'});
  const hint = h('div', {class: 'l'});
  let fields = [];
  let inputs = {};
  let dirty = false;
  const apply = button('儲存曲線', () => {
    model.saveSettings(Object.fromEntries(fields.map(([key]) => [key, Number(inputs[key].value)])));
    dirty = false;
  });
  root.append(banner, form, hint, apply);

  /** Rebuild the form only when the signal changes (the first view, in practice). */
  function build(signal) {
    fields = FIELDS[signal] || FIELDS.temperature;
    inputs = Object.fromEntries(fields.map(([key, , step]) => {
      const input = h('input', {type: 'number', step});
      input.addEventListener('input', () => { dirty = true; });
      return [key, input];
    }));
    form.replaceChildren(...fields.map(([key, label]) => h('label', {}, h('span', {class: 'l'}, label), inputs[key])));
    hint.textContent = HINT[signal] || HINT.temperature;
    dirty = false;
  }

  let built = null;
  model.view.subscribe(view => {
    if (!view?.settings) return;
    if (built !== view.signal) { built = view.signal; build(view.signal); }
    banner.hidden = view.signal === 'power' || view.automatic_profile_configured !== false;
    if (dirty) return;
    for (const [key] of fields) {
      if (document.activeElement !== inputs[key]) inputs[key].value = view.settings[key];
    }
  });
}
