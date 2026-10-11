import {tile} from '../ui/tile.mjs';
import {celsius, hertz, MODE_LABEL, percent, rpm, watts} from '../ui/format.mjs';

const failsafeText = (reason, view) => {
  const hold = view.settings?.failsafe_duty_percent;
  const holding = Number.isFinite(hold) ? `，保護輸出 ${hold} %` : '';
  if (view.signal === 'power') return `無法讀取馬達功率${holding}`;
  if (reason === 'temperature_curve_not_configured') return `自動曲線尚未設定${holding}`;
  return `無可用溫度${holding}`;
};

/** The signal that drives the fan: motor power (smoothed, with the raw reading) or CPU temperature. */
function setSignal(signalTile, view) {
  if (view.signal === 'power') {
    signalTile.set(watts(view.power_w), view.power_available ? `原始 ${watts(view.power_raw_w)} · 風扇依平滑功率調速` : view.power_error || '無讀值');
  } else {
    signalTile.set(celsius(view.temperature_c), view.temperature_available ? view.temperature_source : view.temperature_error || '無讀值');
  }
}

/** Driving signal, applied PWM, mode, and one FG tile per fan. */
export function mountReadouts(root, model) {
  const signal = tile('控制訊號');
  const duty = tile('實際 PWM');
  const mode = tile('模式');
  const fanTiles = new Map();
  root.append(signal.el, duty.el, mode.el);

  model.view.subscribe(view => {
    if (!view) return;
    signal.label(view.signal === 'power' ? '馬達功率' : '控溫溫度');
    setSignal(signal, view);
    duty.set(percent(view.duty_percent), `要求 ${percent(view.requested_duty_percent)}`);
    mode.set(MODE_LABEL[view.mode] || view.mode, view.failsafe ? failsafeText(view.failsafe_reason, view) : view.output_error || '');
    for (const fan of view.fans) {
      if (!fanTiles.has(fan.id)) {
        fanTiles.set(fan.id, tile(`風扇 ${fan.id} · FG`));
        root.append(fanTiles.get(fan.id).el);
      }
      fanTiles.get(fan.id).set(hertz(fan.fg_hz), fan.available ? rpm(fan.rpm) : `無訊號（${fan.signal_state ?? '—'}）`);
    }
  });
}
