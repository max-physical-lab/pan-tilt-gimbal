import {axisReadbackPresentation, axisTorqueControlState, axisStopControlState, createLiveSlider} from '/gimbal_control_interlocks.mjs';
import {buildAxisControlStatus} from '/gimbal_pose_controls.mjs';
import {h} from '../ui/dom.mjs';
import {button} from '../ui/controls.mjs';
import {fixed} from '../ui/format.mjs';
import {tile} from '../ui/tile.mjs';
import {AXIS_NAMES, finite} from './snapshot.mjs';
import {radSToSlider, SLIDER_MAX} from './speed-math.mjs';

const READBACK_TEXT = {
  stale: '資料過期，讀值已隱藏', refreshing: '狀態更新中', unavailable: '軸狀態無法讀取',
  offline: '離線', power_off: '馬達電源關閉',
};
const RECENT_COMMAND_MS = 5000;

const rateLabel = rate => `${rate > 0 ? '+' : ''}${fixed(rate, 3)} rad/s`;

function platformAngle(axis) {
  const direct = finite(axis.platform_angle_degrees);
  const ratio = finite(axis.gear_reduction_ratio_motor_rev_per_platform_rev);
  const motor = finite(axis.encoder_cumulative_degrees);
  return direct ?? (ratio && motor != null ? motor / ratio : null);
}

/** Mode A card for one axis: live readings, the rate slider, stop and torque hold/release. */
export function mountAxisCard(root, id, {model, speed, stop, mode}) {
  const angle = tile('平台角度');
  const rate = tile('角速度');
  const driver = tile('驅動器轉速');
  const target = tile('目標角速度');
  const pill = h('span', {class: 'pill'});
  const interlock = h('div', {class: 'notice', hidden: true});
  const input = h('input', {type: 'range', min: -SLIDER_MAX, max: SLIDER_MAX, step: 1, value: 0, 'aria-label': `${AXIS_NAMES[id]} 角速度`});
  const live = createLiveSlider(input, {
    onInput: position => target.set(rateLabel(speed.fromSlider(id, position) ? speed.desired(id) : 0)),
    send: () => undefined,
    onError: error => model.show(error.message, 'error'),
  });
  const hold = button('保持力矩', () => model.run(() => model.call('/api/motor/enable', {method: 'POST', body: JSON.stringify({node_id: id, enabled: true})}), '力矩已保持'));
  const release = button('放鬆力矩', () => model.run(() => model.call('/api/motor/enable', {method: 'POST', body: JSON.stringify({node_id: id, enabled: false})}), '力矩已放鬆'));
  const halt = button('停止', () => stop.request(id), {class: 'stop'});
  const zero = button('歸零速度', () => { live.reset(0); speed.command(id, 0); target.set(rateLabel(0)); });
  root.append(
    h('div', {class: 'row spread'}, h('h3', {}, AXIS_NAMES[id]), pill),
    h('div', {class: 'tiles'}, angle.el, rate.el, driver.el, target.el),
    input, h('div', {class: 'row'}, halt, zero, hold, release), interlock,
  );

  function leaseRate(snapshot) {
    const lease = snapshot.leases[String(id)] || {};
    const health = snapshot.health[String(id)] || {};
    if (lease.active !== true) return 0;
    return finite(health.last_requested_angular_velocity_rad_s) ?? 0;
  }

  function render() {
    const snapshot = model.snapshot.get();
    const axis = snapshot.axes[id];
    const busy = model.busy.get();
    const readback = axis ? axisReadbackPresentation({online: axis.online, error: axis.error, statusAgeSeconds: snapshot.ageSeconds}) : {kind: 'unavailable'};
    const current = readback.kind === 'current';
    const status = axis ? buildAxisControlStatus(axis, snapshot.ageSeconds) : {label: '未確認', tone: 'off'};
    pill.textContent = current ? status.label : READBACK_TEXT[readback.kind];
    pill.dataset.state = current && status.tone === 'on' ? 'open' : 'stale';
    const blocked = stop.isBlocked(id);
    const reference = snapshot.motion[id]?.reference_captured === true;
    if ((!current || !snapshot.powerOn || axis.can_enabled !== true) && speed.hasIntent(id)) speed.revoke(id);
    input.disabled = !live.isActive() && (mode.get() === 'pose' || busy || !current || !snapshot.powerOn || axis?.can_enabled !== true || blocked);
    halt.disabled = axisStopControlState().disabled;
    zero.disabled = input.disabled;
    const torque = axisTorqueControlState({statusAgeSeconds: snapshot.ageSeconds, motorPowerOn: snapshot.powerOn, canEnabled: axis?.can_enabled, hasPositionReference: reference, actionBusy: busy});
    hold.disabled = torque.holdDisabled;
    release.disabled = torque.releaseDisabled;
    hold.setAttribute('aria-pressed', String(axis?.can_enabled === true));
    release.setAttribute('aria-pressed', String(axis?.can_enabled === false));
    angle.set(current ? `${fixed(platformAngle(axis), 2)}°` : '—', axis?.can_enabled == null ? '' : axis.can_enabled ? '力矩保持中' : '力矩已放鬆');
    const velocity = axis?.encoder_velocity_state === 'valid' ? finite(axis.encoder_platform_angular_velocity_degrees_per_second) : null;
    rate.set(current && velocity != null ? `${fixed(velocity, 2)}°/s` : '—', 'Encoder 差分');
    driver.set(current && finite(axis.speed_rpm) != null ? `${axis.speed_rpm} RPM` : '—', '驅動器回報');
    const recent = Date.now() - speed.lastCommandAt(id) <= RECENT_COMMAND_MS;
    const commanded = current ? (recent ? speed.desired(id) ?? 0 : leaseRate(snapshot)) : 0;
    target.set(rateLabel(commanded), blocked ? '停止鎖定中' : '');
    live.syncValue(radSToSlider(commanded, speed.ratioOf(id)));
    const message = stop.interlock.get()[id] || '';
    interlock.textContent = message;
    interlock.hidden = !message;
  }

  for (const store of [model.snapshot, model.busy, stop.interlock, mode]) store.subscribe(render);
  return {reset: () => live.reset(0), setTarget: value => target.set(rateLabel(value))};
}
