import {createPoller} from '../core/poll.mjs';
import {h} from '../ui/dom.mjs';
import {button} from '../ui/controls.mjs';
import {fixed} from '../ui/format.mjs';
import {AXIS_IDS, AXIS_NAMES} from './snapshot.mjs';

const POLL_MS = 2000;
const FIELDS = [
  {key: 'max_velocity_dps', label: '最大速度', unit: '°/s', step: 0.5},
  {key: 'max_acceleration_dps2', label: '最大加速度', unit: '°/s²', step: 1},
  {key: 'max_jerk_dps3', label: '最大 jerk', unit: '°/s³', step: 5},
  {key: 'f5_speed_command_scale', label: 'F5 速度係數', unit: '×', step: 0.01},
];
const HELP = [
  'F5 是 SERVO42D 的絕對位置命令：Pi 每個更新週期送一個目標座標，命令裡的「速度」欄位是驅動器趕往該座標時允許的馬達轉速上限（整數 rpm）。',
  '平台最大速度會換成這個欄位：欄位 ＝ 平台速度 × 減速比 ÷ 6 × 係數，再無條件捨去成整數，所以實際上限是 rpm 階梯（Pan 每 1 rpm ＝ 1.0 °/s，Tilt 每 1 rpm ＝ 1.5 °/s）。',
  '驅動器的 F5 速度欄位最大是 3000 rpm（平台約 Pan 3000 °/s、Tilt 4500 °/s，再除以速度係數），超過驅動器會拒收，所以最大速度只受這個協定上限限制；最大加速度與 jerk 沒有上限，只需是正數。規劃器預設的 15 °/s、20 °/s²、80 °/s³ 只是保守的起始值。',
  '改動只對閒置、已擷取參考的軸生效，立刻用於下一次規劃；解除參考或重啟服務會回到預設值。',
];

/** Same rule as the backend: platform velocity -> integer F5 speed field (motor rpm at 16 subdivisions). */
export function f5Field(velocity, ratio, scale, subdivision = 16) {
  return Math.floor((velocity * ratio * subdivision) / (6 * 16) * scale + 1e-9);
}

function axisColumn(id, {model, limits, onApplied}) {
  const inputs = Object.fromEntries(FIELDS.map(field => [field.key, h('input', {type: 'number', step: field.step, min: 0})]));
  const hints = Object.fromEntries(FIELDS.map(field => [field.key, h('span', {class: 'l'})]));
  const f5 = h('div', {class: 'l f5'});
  const status = h('div', {class: 'l'});
  let dirty = false;
  const read = () => Object.fromEntries(FIELDS.map(field => [field.key, Number(inputs[field.key].value)]));
  const send = async values => {
    const ok = await model.run(() => model.call('/api/motion/limits', {method: 'POST', body: JSON.stringify({node_id: id, ...values})}), `${AXIS_NAMES[id]} 運動參數已更新`);
    if (ok) { dirty = false; onApplied(); }
  };
  const apply = button('套用', () => send(read()), {class: 'primary'});
  const restore = button('還原預設', () => {
    const defaults = limits.get().value?.axes?.[String(id)]?.defaults;
    if (defaults) send(defaults);
  });
  for (const input of Object.values(inputs)) input.addEventListener('input', () => { dirty = true; renderF5(); });

  function renderF5(entry = limits.get().value?.axes?.[String(id)]) {
    if (!entry) return;
    const values = read();
    const ratio = entry.f5.gear_reduction_ratio;
    const field = f5Field(values.max_velocity_dps, ratio, values.f5_speed_command_scale);
    const effective = (field * 6) / ratio;
    f5.textContent = `F5 速度欄位 ${field} rpm（馬達端）→ 平台實際上限 ${fixed(effective, 1)} °/s；1 rpm ＝ ${fixed(entry.f5.one_rpm_step_platform_dps, 1)} °/s；驅動器硬體上限 ${entry.f5.driver_max_motor_rpm} rpm`;
  }

  const column = h('div', {class: 'limit-col'}, h('h4', {}, AXIS_NAMES[id]),
    ...FIELDS.map(field => h('label', {}, h('span', {class: 'l'}, `${field.label}（${field.unit}）`), inputs[field.key], hints[field.key])),
    f5, h('div', {class: 'row'}, apply, restore), status);

  return {
    el: column,
    render(entry, busy) {
      if (!entry) return;
      const editable = entry.editable && !busy;
      for (const field of FIELDS) {
        const input = inputs[field.key];
        if (!dirty && document.activeElement !== input) input.value = entry.current[field.key];
        input.disabled = !editable;
        const ceiling = entry.ceilings[field.key];
        if (ceiling == null) input.removeAttribute('max');
        else input.max = ceiling;
        hints[field.key].textContent = `預設 ${entry.defaults[field.key]} · ${ceiling == null ? '無上限' : `${field.key === 'max_velocity_dps' ? '驅動器上限 ' : '上限 '}${fixed(ceiling, ceiling < 10 ? 2 : 0)}`}`;
      }
      apply.disabled = !editable;
      restore.disabled = !editable;
      status.textContent = entry.editable ? '' : entry.reference_captured ? '軸移動中，停穩後才能修改。' : '先擷取參考位置才能修改。';
      renderF5(entry);
    },
  };
}

/** Collapsed "advanced" panel: per-axis planner limits and the F5 speed scale, editable while idle. */
export function mountLimitsPanel(root, {model, onApplied = () => {}}) {
  const poller = createPoller(() => model.call('/api/motion/limits', {}, 3000), POLL_MS);
  const columns = Object.fromEntries(AXIS_IDS.map(id => [id, axisColumn(id, {model, limits: poller.store, onApplied: () => { poller.stop(); poller.start(); onApplied(); }})]));
  const help = h('details', {class: 'help'}, h('summary', {class: 'l'}, '什麼是 F5 速度欄位？為什麼不是 3000 rpm？'), ...HELP.map(text => h('p', {class: 'l'}, text)));
  const error = h('div', {class: 'notice', hidden: true});
  const details = h('details', {class: 'limits'}, h('summary', {}, '運動參數（進階）'), error, h('div', {class: 'limit-grid'}, ...AXIS_IDS.map(id => columns[id].el)), help);
  root.append(details);
  const render = () => {
    const {value, error: failure} = poller.store.get();
    error.hidden = !failure;
    error.textContent = failure || '';
    for (const id of AXIS_IDS) columns[id].render(value?.axes?.[String(id)], model.busy.get());
  };
  poller.store.subscribe(render);
  model.busy.subscribe(render);
  poller.start();
  return {refresh() { poller.stop(); poller.start(); }};
}
