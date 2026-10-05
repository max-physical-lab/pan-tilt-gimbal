import {h} from '../ui/dom.mjs';
import {celsius, hertz, MODE_LABEL, percent, rpm} from '../ui/format.mjs';

const FAILSAFE_TEXT = {
  temperature_curve_not_configured: '自動曲線尚未設定，自動模式維持全速',
  cpu_temperature_unavailable: '主機溫度不可用，已全速保護',
  temperature_unavailable: '溫度不可用，已全速保護',
};

function tile(label) {
  const value = h('div', {class: 'v'}, '—');
  const sub = h('div', {class: 'l'});
  return {
    el: h('div', {class: 'tile'}, h('div', {class: 'l'}, label), value, sub),
    set(text, note = '') { value.textContent = text; sub.textContent = note; },
  };
}

/** Temperature, applied PWM, mode, and one FG tile per fan the backend reports. */
export function mountReadouts(root, model) {
  const temperature = tile('溫度');
  const duty = tile('實際 PWM');
  const mode = tile('模式');
  const fanTiles = new Map();
  root.append(temperature.el, duty.el, mode.el);

  model.view.subscribe(view => {
    if (!view) return;
    temperature.set(celsius(view.temperature_c), view.temperature_available ? view.temperature_source : view.temperature_error || '無讀值');
    duty.set(percent(view.duty_percent), `要求 ${percent(view.requested_duty_percent)}`);
    mode.set(MODE_LABEL[view.mode] || view.mode, view.failsafe ? FAILSAFE_TEXT[view.failsafe_reason] || '保護中' : view.output_error || '');
    for (const fan of view.fans) {
      if (!fanTiles.has(fan.id)) {
        fanTiles.set(fan.id, tile(`風扇 ${fan.id} · FG`));
        root.append(fanTiles.get(fan.id).el);
      }
      fanTiles.get(fan.id).set(hertz(fan.fg_hz), fan.available ? rpm(fan.rpm) : `無訊號（${fan.signal_state ?? '—'}）`);
    }
  });
}
