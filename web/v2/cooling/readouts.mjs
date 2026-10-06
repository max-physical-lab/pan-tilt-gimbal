import {h} from '../ui/dom.mjs';
import {tile} from '../ui/tile.mjs';
import {celsius, hertz, MODE_LABEL, percent, probeLabel, rpm} from '../ui/format.mjs';
import {probeColor} from './live.mjs';

const failsafeText = (reason, view) => {
  const hold = view.settings?.failsafe_duty_percent;
  const holding = Number.isFinite(hold) ? `，保護輸出 ${hold} %` : '';
  if (reason === 'temperature_curve_not_configured') return `自動曲線尚未設定${holding}`;
  return `無可用溫度${holding}`;
};

/** Control temperature, one tile per probe (online or not), applied PWM, mode, and one FG tile per fan. */
export function mountReadouts(root, model) {
  const temperature = tile('控溫溫度');
  const duty = tile('實際 PWM');
  const mode = tile('模式');
  const probeTiles = new Map();
  const fanTiles = new Map();
  const probes = h('section', {class: 'tiles'});
  root.append(temperature.el, duty.el, mode.el);
  root.before(probes); // the sensors themselves come first; the derived readouts follow

  model.view.subscribe(view => {
    if (!view) return;
    const ids = model.probeIds();
    const live = (view.probes || []).filter(probe => probe.available).length;
    const source = view.controlling_probe ? `取自最熱的 ${probeLabel(view.controlling_probe)}（${live}/${ids.length} 顆有讀值）` : '';
    temperature.set(celsius(view.temperature_c), view.temperature_available ? source || view.temperature_source : view.temperature_error || '無讀值');
    duty.set(percent(view.duty_percent), `要求 ${percent(view.requested_duty_percent)}`);
    mode.set(MODE_LABEL[view.mode] || view.mode, view.failsafe ? failsafeText(view.failsafe_reason, view) : view.output_error || '');
    for (const [index, id] of ids.entries()) {
      if (!probeTiles.has(id)) {
        const entry = tile(probeLabel(id));
        entry.el.style.borderLeft = `5px solid ${probeColor(index)}`;
        probeTiles.set(id, entry);
        probes.append(entry.el);
      }
      const probe = (view.probes || []).find(item => item.id === id);
      probeTiles.get(id).el.classList.toggle('off', !probe?.available);
      probeTiles.get(id).set(
        probe?.available ? celsius(probe.temperature_c) : '離線',
        probe?.available ? (id === view.controlling_probe ? '控溫中（最熱）' : id) : probe?.error || '未偵測到',
      );
    }
    for (const fan of view.fans) {
      if (!fanTiles.has(fan.id)) {
        fanTiles.set(fan.id, tile(`風扇 ${fan.id} · FG`));
        root.append(fanTiles.get(fan.id).el);
      }
      fanTiles.get(fan.id).set(hertz(fan.fg_hz), fan.available ? rpm(fan.rpm) : `無訊號（${fan.signal_state ?? '—'}）`);
    }
  });
}
