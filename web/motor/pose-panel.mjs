import {h} from '../ui/dom.mjs';
import {button} from '../ui/controls.mjs';
import {fixed} from '../ui/format.mjs';
import {poseGates} from './pose-gates.mjs';

const numberInput = (props, value) => h('input', {type: 'number', value, ...props});
const field = (label, input) => h('label', {}, h('span', {class: 'l'}, label), input);

/** Mode B panel: target angles, the speed scale (1/T_ref), the update rate, and the path buttons. */
/**
 * hooks: onParams(values, ready) when the plan inputs change; beforeMove() -> Promise<boolean> to
 * freeze the preview; moveStarted() once the start is accepted and read back; moveFailed(); retargeted().
 */
export function mountPosePanel(root, {model, pose, mode, hooks = {}}) {
  const pan = numberInput({step: 0.1}, 0);
  const tilt = numberInput({step: 0.1}, 0);
  const tRef = numberInput({min: 0.05, max: 3600, step: 0.05}, 3);
  const rate = h('select');
  const scale = h('div', {class: 'l'});
  const text = h('div', {class: 'l'});
  const progress = h('progress', {max: 1, value: 0});
  const values = () => ({pan: Number(pan.value), tilt: Number(tilt.value), tRef: Number(tRef.value), rate: Number(rate.value)});
  const capture = button('擷取參考位置', () => pose.capture());
  const move = button('開始', async () => {
    await hooks.beforeMove?.();
    if (await pose.move(values())) hooks.moveStarted?.();
    else hooks.moveFailed?.();
  }, {class: 'primary'});
  const retarget = button('替換目標', async () => {
    if (await pose.retarget(values())) hooks.retargeted?.();
  });
  const cancel = button('平滑停止', () => pose.cancel(), {class: 'stop'});
  const release = button('解除參考', () => pose.release());
  root.append(
    h('div', {class: 'fields'}, field('Pan 相對目標 °', pan), field('Tilt 相對目標 °', tilt), field('T_ref 秒', tRef), field('位置更新率', rate)),
    scale, progress, h('div', {class: 'row'}, capture, move, retarget, cancel, release), text,
  );
  for (const input of [pan, tilt, tRef, rate]) input.addEventListener('input', () => { renderScale(); hooks.onParams?.(values(), true); });

  function renderScale() {
    const seconds = Number(tRef.value);
    scale.textContent = seconds > 0 ? `速度尺度 1/T_ref = ${fixed(1 / seconds, 3)} s⁻¹（T_ref ＝ 到達目標的參考時間）` : 'T_ref 必須大於 0';
  }

  function syncRates(snapshot) {
    const wanted = snapshot.updateRates.map(String);
    if (wanted.join() === [...rate.options].map(option => option.value).join()) return;
    const previous = rate.value;
    rate.replaceChildren(...snapshot.updateRates.map(hz => h('option', {value: hz}, hz > 100 ? `${hz} Hz（待實測）` : `${hz} Hz`)));
    if (wanted.includes(previous)) rate.value = previous;
  }

  function render() {
    root.hidden = mode.get() !== 'pose';
    const snapshot = model.snapshot.get();
    const gates = poseGates(snapshot, model.busy.get());
    syncRates(snapshot);
    for (const id of [1, 2]) {
      const range = snapshot.motion[id]?.position_range_degrees || {};
      const input = id === 1 ? pan : tilt;
      for (const [bound, name] of [['minimum', 'min'], ['maximum', 'max']]) {
        if (Number.isFinite(range[bound])) input[name] = String(range[bound]);
        else input.removeAttribute(name);
      }
    }
    pan.disabled = tilt.disabled = !gates.canEditTargets;
    tRef.disabled = rate.disabled = !gates.canEditPlan;
    capture.disabled = !gates.canCapture;
    move.disabled = !gates.canMove;
    retarget.disabled = !gates.canRetarget;
    cancel.disabled = !gates.canStop;
    release.disabled = !gates.canRelease;
    const path = snapshot.path;
    progress.hidden = !(gates.active && Number.isFinite(path?.duration_seconds) && path.duration_seconds > 0);
    progress.value = progress.hidden ? 0 : Math.min(1, (path.elapsed_seconds || 0) / path.duration_seconds);
    text.textContent = gates.text;
    hooks.onParams?.(values(), gates.captured && !gates.active && !gates.faulted);
  }

  renderScale();
  for (const store of [model.snapshot, model.busy, mode]) store.subscribe(render);
}
