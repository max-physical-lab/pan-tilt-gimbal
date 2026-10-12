import {h} from '../ui/dom.mjs';
import {button} from '../ui/controls.mjs';
import {createPoller} from '../core/poll.mjs';

const percent = value => (value == null ? '—' : `${Math.round(value * 100)} %`);

function fill(select, values, current, suffix = ' Hz') {
  const key = values.join(',');
  if (select.dataset.options !== key) {
    select.dataset.options = key;
    select.replaceChildren(...values.map(value => h('option', {value}, `${value}${suffix}`)));
  }
  if (document.activeElement !== select) select.value = String(current);
}

/**
 * Sampling-rate controls for the IMU (sensor rate and delivery rate) and the INA3221. The options
 * come from the services, which validate every change against the real I²C clock and refuse what the
 * bus cannot carry, so a refusal is shown with the service's own reason and nothing is half applied.
 */
export function mountRateControls(root, api) {
  const imuOdr = h('select', {'aria-label': 'IMU 感測取樣率'});
  const imuStream = h('select', {'aria-label': 'IMU 串流率'});
  const powerRate = h('select', {'aria-label': '功率讀取率'});
  const summary = h('div', {class: 'l'}, '讀取中…');
  const notice = h('div', {class: 'notice', hidden: true});
  const apply = button('套用', () => submit(), {disabled: true});
  let dirty = false;
  let busy = false;
  const field = (label, control) => h('label', {}, h('span', {class: 'l'}, label), control);
  for (const control of [imuOdr, imuStream, powerRate]) control.addEventListener('change', () => { dirty = true; });
  root.append(
    h('h2', {}, '取樣設定'),
    h('div', {class: 'fields'}, field('IMU 感測取樣率', imuOdr), field('IMU 串流率（送到網頁與分析）', imuStream), field('功率讀取率', powerRate)),
    summary, notice, h('div', {class: 'row'}, apply),
  );

  const imu = createPoller(() => api.get('/api/imu/settings'), 5000);
  const power = createPoller(() => api.get('/api/power-monitor/status').then(reply => reply.power), 3000);

  function paint() {
    const a = imu.store.get().value;
    const p = power.store.get().value;
    apply.disabled = busy || !a || !p;
    if (a && !dirty) {
      fill(imuOdr, a.supported_odr_hz, a.odr_hz);
      fill(imuStream, a.supported_stream_hz ?? [a.stream_hz ?? 52], a.stream_hz ?? 52);
    }
    if (p?.rate && !dirty) fill(powerRate, p.rate.supported_read_hz, p.rate.read_hz);
    const sampling = p?.sampling;
    summary.textContent = a && p?.rate
      ? `IMU ${a.odr_hz} Hz（串流 ${a.stream_hz ?? 52} Hz，匯流排 ${percent(a.bus_occupancy_estimate)}）　功率 ${p.rate.read_hz} Hz`
        + `（實測 ${sampling?.achieved_hz ?? '—'} Hz，匯流排 ${percent(p.rate.bus_occupancy_estimate)}）　I²C ${(a.bus_clock_hz / 1000).toFixed(0)} kHz`
      : '讀取中…';
    // Measured with the fans at full speed: 52/104 Hz keep the activity classification quiet; 208 Hz trips it
    // in about a third of the windows and 416 Hz in all of them.
    if (a && Number(imuStream.value) >= 208) {
      summary.textContent += '　⚠ 串流 ≥ 208 Hz 時，風扇全速的振動會被判成 IMU 活動；做實驗與分類請用 ≤ 104 Hz。';
    }
  }

  async function submit() {
    busy = true;
    paint();
    notice.hidden = true;
    try {
      const body = {odr_hz: Number(imuOdr.value), stream_hz: Number(imuStream.value)};
      await api.post('/api/imu/settings', body);
      await api.post('/api/power-monitor/settings', {read_hz: Number(powerRate.value)});
      dirty = false;
    } catch (error) {
      notice.textContent = `設定未套用：${error.message}`;
      notice.hidden = false;
    } finally {
      busy = false;
      refresh(imu);
      refresh(power);
      paint();
    }
  }
  // Re-read right after a change rather than waiting for the next poll.
  function refresh(poller) { poller.stop(); poller.start(); }

  imu.store.subscribe(paint);
  power.store.subscribe(paint);
  imu.start();
  power.start();
}
