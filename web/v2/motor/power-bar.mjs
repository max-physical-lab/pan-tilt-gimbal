import {motorPowerControlState} from '/gimbal_control_interlocks.mjs';
import {button} from '../ui/controls.mjs';
import {fixed} from '../ui/format.mjs';
import {h} from '../ui/dom.mjs';
import {tile} from '../ui/tile.mjs';
import {diagnose, readinessReason} from './diagnose.mjs';

const TRANSPORT = {ready: '正常', degraded: '連線異常', recovering: '重新連線中', not_required: '待機'};
const READINESS = {off: '關閉', starting: '啟動中', partial: '部分在線', ready: '可控制'};

/** Motor supply, CAN link, readiness and readback freshness, plus the power switch. */
export function mountPowerBar(root, {model}) {
  const power = tile('馬達電源');
  const link = tile('CAN 通道');
  const ready = tile('控制就緒');
  const age = tile('讀回新鮮度');
  const on = button('開啟馬達電源', () => model.run(() => model.call('/api/power/motor', {method: 'POST', body: JSON.stringify({enabled: true})}), '電源已開啟'), {class: 'primary'});
  const off = button('關閉馬達電源', () => {
    if (!window.confirm('確定要關閉馬達電源嗎？')) return;
    model.run(() => model.call('/api/power/motor', {method: 'POST', body: JSON.stringify({enabled: false, manual_confirmation: true})}), '電源已關閉');
  }, {class: 'stop'});
  const findings = h('ul', {class: 'notice findings', hidden: true});
  root.append(power.el, link.el, ready.el, age.el, on, off, findings);

  function render() {
    const snapshot = model.snapshot.get();
    const known = snapshot.available && snapshot.fresh && snapshot.powerKnown;
    power.set(!snapshot.available ? '無法讀取' : !snapshot.fresh ? '資料過期' : !snapshot.powerKnown ? '未確認' : snapshot.powerOn ? '開啟' : '關閉', 'GPIO17');
    link.set(TRANSPORT[snapshot.transport?.state] || '—', snapshot.transport?.state === 'ready' ? '' : '詳見下方診斷');
    ready.set(READINESS[snapshot.readiness?.state] || '—', readinessReason(snapshot));
    const reasons = diagnose(snapshot);
    findings.replaceChildren(...reasons.map(text => h('li', {}, text)));
    findings.hidden = reasons.length === 0;
    age.set(snapshot.ageSeconds == null ? '—' : `${fixed(snapshot.ageSeconds, 1)} s`, snapshot.fresh ? (snapshot.refreshing ? '更新中' : '新鮮') : '過期');
    const controls = motorPowerControlState({
      statusAvailable: snapshot.available,
      statusAgeSeconds: snapshot.ageSeconds,
      motorPowerOn: known || snapshot.powerKnown ? snapshot.powerOn : null,
      actionBusy: model.busy.get(),
    });
    on.hidden = controls.powerOnHidden;
    on.disabled = controls.powerOnDisabled;
    off.hidden = controls.manualCutHidden;
    off.disabled = controls.manualCutDisabled;
  }
  model.snapshot.subscribe(render);
  model.busy.subscribe(render);
}
