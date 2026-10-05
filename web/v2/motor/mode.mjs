import {buildControlModeStatus} from '/gimbal_pose_controls.mjs';
import {createStore} from '../core/store.mjs';
import {AXIS_IDS} from './snapshot.mjs';
import {poseGates} from './pose-gates.mjs';

/** Mode A (per-axis speed) vs mode B (target pose); a captured reference pins the page to B. */
export function createModeController({model, pose}) {
  const mode = createStore('speed');

  model.snapshot.subscribe(snapshot => {
    if (AXIS_IDS.some(id => snapshot.motion[id]?.reference_captured === true) && mode.get() !== 'pose') mode.set('pose');
  });

  async function select(next) {
    if (next === mode.get() || model.isActionPending()) return;
    const snapshot = model.snapshot.get();
    const gates = poseGates(snapshot, false);
    if (next === 'pose') {
      mode.set('pose');
      await pose.enter();
      return;
    }
    if (!gates.anyReference) {
      pose.transition.set(null);
      mode.set('speed');
      return;
    }
    if (!snapshot.fresh) return model.show('位置狀態已過期；恢復新鮮讀回後才能解除位置參考。', 'warning');
    if (gates.active || !gates.canRelease) return model.show('兩軸需先停止並確認到位，才能解除位置參考。', 'warning');
    if (await pose.release()) mode.set('speed');
    return undefined;
  }

  const label = () => {
    const snapshot = model.snapshot.get();
    return buildControlModeStatus({
      statusAgeSeconds: snapshot.ageSeconds,
      selectedMode: mode.get() === 'pose' ? 'position' : 'speed',
      motionById: snapshot.motion,
      transition: pose.transition.get(),
    });
  };

  const canSwitch = () => {
    const snapshot = model.snapshot.get();
    return !model.busy.get() && snapshot.fresh && !poseGates(snapshot, false).active;
  };

  return {mode, select, label, canSwitch};
}
