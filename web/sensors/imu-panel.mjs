import {GROUP_COLORS} from '../ui/chart.mjs';
import {createHistoryStore} from '../ui/ring.mjs';
import {createLiveChart} from '../ui/live-chart.mjs';
import {createClockMap} from './clock.mjs';
import {createHistorySource} from './source.mjs';

const AXES = ['x', 'y', 'z'].map((id, index) => ({id, label: id.toUpperCase(), color: GROUP_COLORS[index]}));
const SIGNALS = [
  {signal: 'gyro', title: 'IMU 角速度', unit: 'dps', digits: 2},
  {signal: 'accel', title: 'IMU 加速度', unit: 'g', digits: 3},
];

/** Gyro and accelerometer charts fed by the observer's /history (via the panel's /api/imu proxy). */
export function mountImuCharts(root, api) {
  return SIGNALS.map(({signal, title, unit, digits}) => {
    const store = createHistoryStore();
    const clock = createClockMap();
    const source = createHistorySource({api, path: '/api/imu/history', params: () => ({signal}), store, clock});
    const chart = createLiveChart({title, unit, series: AXES, store, clock, format: value => value.toFixed(digits)});
    root.append(chart.el);
    source.start();
    return {chart, source};
  });
}
