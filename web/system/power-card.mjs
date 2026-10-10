import {h} from '../ui/dom.mjs';
import {ago, fixed} from '../ui/format.mjs';
import {tile} from '../ui/tile.mjs';

/** INA3221 read-back per measured load: power as the headline, voltage and current underneath. */
export function mountPowerCard(root, {model}) {
  const tiles = h('div', {class: 'tiles'});
  const total = tile('合計功率');
  const note = h('div', {class: 'l'});
  root.append(h('h3', {}, '電壓／電流／功率'), tiles, note);
  const byId = new Map();

  model.power.subscribe(({value, error}) => {
    const power = value?.power;
    if (error || !power?.available) {
      note.textContent = error ? `電源量測服務無回應：${error}` : `量測不可用：${power?.error ?? '—'}`;
      for (const item of byId.values()) item.set('—', '');
      total.set('—', '');
      return;
    }
    note.textContent = `INA3221 ${power.address} · 分流 ${power.shunt_ohm} Ω · 資料 ${ago(power.age_seconds)}`;
    const items = power.channels.map(channel => {
      if (!byId.has(channel.id)) byId.set(channel.id, tile(channel.label));
      byId.get(channel.id).set(
        fixed(channel.watts, 2, ' W'),
        `${fixed(channel.volts, 2, ' V')} · ${fixed(channel.amps, 3, ' A')}${channel.shunt_saturated ? ' · 飽和' : ''}`);
      return byId.get(channel.id).el;
    });
    total.set(fixed(power.total_watts, 2, ' W'), '三路合計');
    tiles.replaceChildren(...items, total.el);
  });
  tiles.append(total.el);
}
