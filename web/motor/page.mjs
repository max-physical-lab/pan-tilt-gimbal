import {h} from '../ui/dom.mjs';
import {button, segmented} from '../ui/controls.mjs';
import {mountAxisCard} from './axis-card.mjs';
import {mountCamera} from './camera.mjs';
import {mountCanPanel} from './can-panel.mjs';
import {createModeController} from './mode.mjs';
import {createMotorModel} from './model.mjs';
import {createPoseController} from './pose.mjs';
import {mountLimitsPanel} from './limits-panel.mjs';
import {mountPosePanel} from './pose-panel.mjs';
import {mountPowerBar} from './power-bar.mjs';
import {createSpeedController} from './speed.mjs';
import {createStopController} from './stop.mjs';
import {createTrajectoryModel} from './trajectory-model.mjs';
import {mountTrajectoryCharts} from './trajectory-charts.mjs';
import {AXIS_IDS} from './snapshot.mjs';

const NOTICE_MS = 6000;

/**
 * Wiring only: one model, the two control modes, and the sections. Each section reads the model's
 * snapshot and calls a controller; none of them talks to the network on its own.
 */
export function mountMotorPage(root) {
  const model = createMotorModel();
  const cards = {};
  const speed = createSpeedController({
    model,
    isBlocked: id => stop.isBlocked(id),
    onTarget: (id, rate) => cards[id]?.setTarget(rate),
    onReset: id => cards[id]?.reset(),
  });
  const stop = createStopController({model, speed});
  const pose = createPoseController({model, speed});
  const modes = createModeController({model, pose});

  const notice = h('div', {class: 'notice', hidden: true});
  const power = h('section', {class: 'tiles'});
  const modeLabel = h('span', {class: 'pill'});
  const modeSwitch = segmented([{value: 'speed', label: '分軸速度'}, {value: 'pose', label: '目標姿態'}], modes.select);
  const stopAll = button('全部停止', () => AXIS_IDS.forEach(id => stop.request(id)), {class: 'stop'});
  const axes = h('section', {class: 'card-grid'});
  const poseCard = h('section', {class: 'card'});
  const chartsCard = h('section', {class: 'card'});
  const limitsCard = h('section', {class: 'card'});
  const camera = h('section', {class: 'card'});
  const can = h('section', {class: 'card'});

  root.append(
    h('header', {class: 'bar'}, h('h1', {}, '馬達控制')), notice, power,
    h('h2', {}, '模式'), h('div', {class: 'row spread'}, modeSwitch.el, modeLabel, stopAll),
    axes, poseCard, chartsCard, limitsCard,
    h('h2', {}, '鏡頭'), camera,
    h('h2', {}, '排程'), can,
  );
  mountPowerBar(power, {model});
  for (const id of AXIS_IDS) {
    const card = h('div', {class: 'card'});
    axes.append(card);
    cards[id] = mountAxisCard(card, id, {model, speed, stop, mode: modes.mode});
  }
  const trajectory = createTrajectoryModel({model});
  const limits = mountLimitsPanel(limitsCard, {model, onApplied: () => trajectory.refresh()});
  let lastParams = '';
  mountPosePanel(poseCard, {
    model, pose, mode: modes.mode,
    hooks: {
      onParams(values, ready) {
        const key = JSON.stringify([values, ready]);
        if (key === lastParams) return;
        lastParams = key;
        trajectory.request(values, {ready});
      },
      beforeMove: () => trajectory.beginRun(),
      moveStarted: () => trajectory.started(model.snapshot.get()),
      moveFailed: () => { trajectory.abortRun(); lastParams = ''; },
      retargeted: () => trajectory.note('已替換為新目標：規劃曲線是原目標的規劃，實測曲線是實際走過的軌跡。'),
    },
  });
  mountTrajectoryCharts(chartsCard, {trajectory});
  model.snapshot.subscribe(snapshot => trajectory.observe(snapshot));
  mountCamera(camera, {model});
  mountCanPanel(can, {model});

  const renderMode = () => {
    const label = modes.label();
    modeLabel.textContent = label.label;
    modeLabel.dataset.state = label.tone === 'on' ? 'open' : label.tone === 'pending' ? 'stale' : 'bad';
    modeSwitch.set(modes.mode.get());
    modeSwitch.setDisabled(!modes.canSwitch());
    axes.hidden = modes.mode.get() === 'pose';
    chartsCard.hidden = limitsCard.hidden = modes.mode.get() !== 'pose';
  };
  for (const store of [modes.mode, model.snapshot, model.busy, pose.transition]) store.subscribe(renderMode);

  let hideTimer;
  model.notice.subscribe(item => {
    clearTimeout(hideTimer);
    notice.hidden = !item;
    if (!item) return;
    notice.textContent = item.text;
    notice.dataset.tone = item.tone;
    hideTimer = setTimeout(() => { notice.hidden = true; }, NOTICE_MS);
  });

  // Leaving or hiding the page must never leave a motor running on an old lease.
  addEventListener('pagehide', stop.emergencyStopAll);
  document.addEventListener('visibilitychange', () => {
    if (document.visibilityState === 'hidden') stop.emergencyStopAll();
  });
  model.start();
  return model;
}
