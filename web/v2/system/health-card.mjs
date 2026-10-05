import {h} from '../ui/dom.mjs';
import {ago, celsius, duration, fixed} from '../ui/format.mjs';
import {tile} from '../ui/tile.mjs';

const flags = (now, ever) => (now.length ? `目前：${now.join('、')}` : ever.length ? `曾發生：${ever.join('、')}` : '正常');

/** Pi board health: temperature, load, uptime and power-supply quality (undervoltage / throttling). */
export function mountHealthCard(root, {model}) {
  const temperature = tile('SoC 溫度');
  const load = tile('負載（1／5／15 分）');
  const uptime = tile('運轉時間');
  const supply = tile('電源品質');
  const warnings = h('ul', {class: 'reasons'});
  root.append(h('h3', {}, 'Pi 健康'), h('div', {class: 'tiles'}, temperature.el, load.el, uptime.el, supply.el), warnings);

  model.status.subscribe(({value}) => {
    const health = value?.gimbal?.system_health;
    if (!health) return;
    const fresh = health.age_seconds <= 10;
    const note = `資料 ${ago(health.age_seconds)}`;
    temperature.set(fresh ? celsius(health.temperature_c) : '—', note);
    load.set(fresh ? [health.load_1m, health.load_5m, health.load_15m].map(item => fixed(item, 2)).join(' / ') : '—', note);
    uptime.set(fresh ? duration(health.uptime_seconds) : '—', note);
    supply.set(fresh ? flags([health.undervoltage_now && '欠壓', health.throttled_now && '降頻'].filter(Boolean), [health.undervoltage_ever && '欠壓', health.throttled_ever && '降頻'].filter(Boolean)) : '—', `throttled ${health.throttled_raw ?? '—'}`);
    warnings.replaceChildren(...(fresh ? health.warnings || [] : []).map(text => h('li', {}, text)));
  });
}
