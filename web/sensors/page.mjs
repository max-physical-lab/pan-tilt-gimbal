import {h} from '../ui/dom.mjs';
import {createApi} from '../core/api.mjs';
import {mountTimeWindowControl} from '../ui/controls.mjs';
import {mountImuCharts} from './imu-panel.mjs';
import {mountPowerChart} from './power-panel.mjs';
import {mountRateControls} from './rate-controls.mjs';

/** Live IMU and power curves on one shared chart module, with the sampling-rate controls on top. */
export function mountSensorsPage(root) {
  const api = createApi('', {timeoutMs: 6000});
  const controls = h('section', {class: 'card'});
  const timeWindow = h('div');
  const charts = h('div', {class: 'stack sensors'});
  root.append(h('header', {class: 'bar'}, h('h1', {}, '感測器')), controls, timeWindow, charts);
  mountRateControls(controls, api);
  mountTimeWindowControl(timeWindow);
  mountImuCharts(charts, api);
  mountPowerChart(charts, api);
}
