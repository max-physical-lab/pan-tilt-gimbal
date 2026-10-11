import {h} from '../ui/dom.mjs';
import {GROUP_COLORS} from '../ui/chart.mjs';
import {segmented} from '../ui/controls.mjs';
import {createHistoryStore} from '../ui/ring.mjs';
import {createLiveChart} from '../ui/live-chart.mjs';
import {createClockMap} from './clock.mjs';
import {createHistorySource} from './source.mjs';

const CHANNELS = [
  {id: 'motor_1', label: '馬達 1', color: GROUP_COLORS[0]},
  {id: 'motor_2', label: '馬達 2', color: GROUP_COLORS[1]},
  {id: 'fan', label: '風扇', color: GROUP_COLORS[2]},
];
const SIGNALS = {
  watts: {label: '功率', unit: 'W', digits: 2},
  amps: {label: '電流', unit: 'A', digits: 3},
  volts: {label: '電壓', unit: 'V', digits: 2},
};

/** INA3221 power chart; the quantity is switchable. Rows are stored per channel in `CHANNELS` order. */
export function mountPowerChart(root, api) {
  let signal = 'watts';
  const store = createHistoryStore();
  const clock = createClockMap();
  const source = createHistorySource({api, path: '/api/power-monitor/history', params: () => ({signal}), ids: CHANNELS.map(({id}) => id), store, clock});
  const chart = createLiveChart({
    title: '功率監測（INA3221）', unit: SIGNALS[signal].unit, series: CHANNELS, store, clock, zero: signal !== 'volts',
    format: value => value.toFixed(SIGNALS[signal].digits),
  });
  const choose = segmented(Object.entries(SIGNALS).map(([value, {label}]) => ({value, label})), value => {
    signal = value;
    choose.set(value);
    chart.setUnit(SIGNALS[value].unit, number => number.toFixed(SIGNALS[value].digits));
    store.clear();
    source.reload();
  });
  choose.set(signal);
  const note = h('div', {class: 'l'}, '功率＝電流 × 最近的匯流排電壓（電壓每秒更新 20 次），是估計值，不是校正過的儀器讀數。');
  chart.el.insertBefore(choose.el, chart.el.children[2]);
  chart.el.append(note);
  root.append(chart.el);
  source.start();
  return {chart, source};
}
