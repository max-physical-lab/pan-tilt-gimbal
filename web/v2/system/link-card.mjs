import {drawChart} from '../ui/chart.mjs';
import {h} from '../ui/dom.mjs';
import {fixed} from '../ui/format.mjs';
import {tile} from '../ui/tile.mjs';

const PATHS = {cable: '有線', tailnet: 'Tailscale', local: '本機', unknown: '未知路徑'};

/** How this browser reaches Lyra, and how Lyra reaches the network: path, latency history, interfaces. */
export function mountLinkCard(root, {model}) {
  const path = tile('瀏覽器 → 面板');
  const latency = tile('往返延遲');
  const tailscale = tile('Tailscale');
  const canvas = h('canvas', {class: 'chart short'});
  const interfaces = h('div', {class: 'stack'});
  root.append(h('h3', {}, '連線'), h('div', {class: 'tiles'}, path.el, latency.el, tailscale.el), canvas, interfaces);

  model.link.subscribe(({value, error}) => {
    path.set(error && !value ? '中斷' : PATHS[value?.path] || PATHS.unknown, error || '');
    latency.set(value ? `${fixed(value.medianMs, 0)} ms` : '—', '近 5 次中位數');
    if (value) {
      const points = value.history.map((ms, index) => ({x: index - value.history.length + 1, y: ms}));
      drawChart(canvas, {series: [{axis: 'left', color: '#0173B2', points}], axes: {x: {label: '最近樣本', range: [-39, 0]}, left: {label: 'ms', zero: true}}});
    }
  });

  model.status.subscribe(({value}) => {
    const health = value?.gimbal?.system_health;
    tailscale.set(health?.tailscale_backend || '—', (health?.tailscale_ips || []).join(' · '));
    const entries = Object.entries(health?.interfaces || {}).filter(([name]) => name !== 'lo');
    interfaces.replaceChildren(...entries.map(([name, info]) => h('div', {class: 'l'},
      h('strong', {}, name), ` ${info.state}　${info.addresses.filter(address => !address.startsWith('fe80') && !address.includes(':')).join(' · ') || '無 IPv4'}`)));
  });
}
