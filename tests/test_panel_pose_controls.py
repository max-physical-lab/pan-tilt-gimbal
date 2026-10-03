from __future__ import annotations

import shutil
import subprocess

import pytest


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to run the isolated panel module contract")
def test_pose_request_payload_and_capability_interlock() -> None:
    source = r"""
      import assert from 'node:assert/strict';
      import {
        buildLatestPoseRetargetRequest,
        buildPosePathRequest,
        createPoseControlPanel,
      } from './web/gimbal_pose_controls.mjs';

      const elements = new Map();
      function element(id) {
        if (!elements.has(id)) elements.set(id, {
          id, disabled: true, hidden: false, value: '', textContent: '',
          listeners: {}, addEventListener(name, callback) { this.listeners[name] = callback; },
          setAttribute(name, value) { this[name] = value; },
          removeAttribute(name) { delete this[name]; },
        });
        return elements.get(id);
      }
      const axes = [1, 2].map(id => ({
        dataset: {axis: String(id)},
        querySelector(selector) { return element(`axis-${id}-${selector}`); },
      }));
      globalThis.document = {
        querySelector(selector) { return element(selector); },
        querySelectorAll(selector) { return selector === '.axis' ? axes : []; },
      };
      const snapshot = {
        motorPowerOn: true,
        statusAgeSeconds: 0.1,
        actionBusy: false,
        axesById: {
          1: {online: true, can_enabled: true},
          2: {online: true, can_enabled: true},
        },
        motionById: {
          1: {reference_captured: true, state: 'ready', position_range_degrees: {minimum: -60, maximum: 60}},
          2: {reference_captured: true, state: 'ready', position_range_degrees: {minimum: -360, maximum: 360}},
        },
      };
      const modeSelect = element('#control-mode');
      modeSelect.value = 'position';
      const calls = [];
      const modeTransitionEvents = [];
      let modeStopStatus = 'ok';
      let catchModeTransitionError = false;
      const panel = createPoseControlPanel({
        call: async (path, options) => {
          calls.push({path, options});
          return {status: 'ok'};
        },
        action: async callback => {
          modeTransitionEvents.push('action');
          try { return await callback(); }
          catch (error) {
            if (catchModeTransitionError) return false;
            throw error;
          }
        },
        modeSelect,
        getSnapshot: () => snapshot,
        stopAxis: async nodeId => { modeTransitionEvents.push(`stop-${nodeId}`); return {status: modeStopStatus}; },
        clearSpeedLease: nodeId => modeTransitionEvents.push(`clear-${nodeId}`),
      });
      const move = element('#pose-move');
      const retarget = element('#pose-retarget');
      const control = element('#pose-controls');
      panel.updatePathStatus({});
      assert.equal(move.disabled, true, 'no capability readback must lock motion');
      assert.equal(control.hidden, false);
      await assert.rejects(move.listeners.click(), /未確認支援 T_ref 姿態路徑/);
      assert.equal(calls.length, 0, 'missing capability must not dispatch a motion request');
      panel.updatePathStatus({capabilities: {t_ref_path_scaling: false}});
      assert.equal(move.disabled, true, 'explicitly unsupported capability must lock motion');
      await assert.rejects(move.listeners.click(), /未確認支援 T_ref 姿態路徑/);
      assert.equal(calls.length, 0, 'unsupported capability must not dispatch a motion request');
      panel.updatePathStatus({capabilities: {
        t_ref_path_scaling: true, latest_pose_retarget: true,
      }, path: null});
      assert.equal(move.disabled, false, 'fresh state and explicit capability allow motion');
      element('#pose-pan-target').value = '-12.5';
      element('#pose-tilt-target').value = '24';
      element('#pose-t-ref').value = '2.4';
      element('#pose-update-rate').value = '500';
      await move.listeners.click();
      assert.equal(calls.length, 1);
      assert.equal(calls[0].path, '/api/motion/position/path');
      assert.equal(calls[0].options.method, 'POST');
      assert.deepEqual(JSON.parse(calls[0].options.body), {
        action: 'start',
        waypoints: [{pan_degrees: -12.5, tilt_degrees: 24}],
        t_ref_seconds: 2.4,
        update_rate_hz: 500,
      });
      assert.equal(retarget.disabled, false, 'a running path allows an explicit latest-target replacement');
      assert.equal(element('#pose-pan-target').disabled, false, 'target angles stay editable while running');
      assert.equal(element('#pose-t-ref').disabled, true, 'T_ref cannot be silently reused for a retarget');
      element('#pose-pan-target').value = '8';
      element('#pose-tilt-target').value = '-17';
      await retarget.listeners.click();
      assert.equal(calls.length, 2);
      assert.deepEqual(JSON.parse(calls[1].options.body), {
        action: 'retarget_latest',
        waypoints: [{pan_degrees: 8, tilt_degrees: -17}],
      });
      snapshot.statusAgeSeconds = 3;
      panel.updatePathStatus({capabilities: {
        t_ref_path_scaling: true, latest_pose_retarget: true,
      }, path: {state: 'settled'}});
      assert.equal(move.disabled, true, 'stale status must lock pose movement');
      assert.equal(element('#pose-release').disabled, true, 'stale status must lock reference release');
      await assert.rejects(move.listeners.click(), /狀態已過期/);
      await assert.rejects(element('#pose-release').listeners.click(), /狀態已過期/);
      assert.equal(calls.length, 2, 'stale status must never dispatch another target');
      snapshot.statusAgeSeconds = 0.1;
      modeSelect.value = 'speed';
      panel.updatePathStatus({capabilities: {t_ref_path_scaling: true}, path: {state: 'fault'}});
      assert.equal(move.disabled, true, 'faulted path must lock future targets even outside pose mode');
      assert.match(element('#pose-status').textContent, /診斷頁/);
      await assert.rejects(move.listeners.click(), /故障/);
      assert.equal(calls.length, 2, 'faulted path must never dispatch another target');

      snapshot.motionById[1].state = 'fault';
      panel.updatePathStatus({capabilities: {t_ref_path_scaling: true}, path: {state: 'settled'}});
      assert.equal(move.disabled, true, 'faulted axis state must lock future targets');
      await assert.rejects(move.listeners.click(), /故障/);
      assert.equal(calls.length, 2, 'faulted axis must never dispatch another target');

      snapshot.motionById[1] = {reference_captured: false, state: 'ready'};
      snapshot.motionById[2] = {reference_captured: false, state: 'ready'};
      modeSelect.value = 'speed';
      panel.updatePathStatus({capabilities: {t_ref_path_scaling: true}, path: null});
      modeTransitionEvents.length = 0;
      modeSelect.value = 'position';
      await modeSelect.listeners.change();
      assert.deepEqual(modeTransitionEvents, [
        'clear-1', 'clear-2', 'action', 'stop-1', 'stop-2',
      ], 'both browser speed intents are cleared before the serialized stop requests');
      assert.equal(modeSelect.value, 'position');

      modeTransitionEvents.length = 0;
      modeSelect.value = 'speed';
      await modeSelect.listeners.change();
      assert.deepEqual(modeTransitionEvents, [], 'speed mode without position references needs no API transition');

      catchModeTransitionError = true;
      modeStopStatus = 'degraded';
      modeTransitionEvents.length = 0;
      modeSelect.value = 'position';
      await modeSelect.listeners.change();
      assert.deepEqual(modeTransitionEvents, [
        'clear-1', 'clear-2', 'action', 'stop-1', 'stop-2',
      ]);
      assert.match(element('#pose-status').textContent, /停止未確認/);
      assert.equal(calls.length, 2, 'a failed stop must not proceed to position reference capture');
      assert.deepEqual(buildPosePathRequest({
        panDegrees: -12.5, tiltDegrees: 24, tRefSeconds: 2.4, updateRateHz: 500,
      }), {
        action: 'start',
        waypoints: [{pan_degrees: -12.5, tilt_degrees: 24}],
        t_ref_seconds: 2.4,
        update_rate_hz: 500,
      });
      assert.deepEqual(buildLatestPoseRetargetRequest({panDegrees: 8, tiltDegrees: -17}), {
        action: 'retarget_latest',
        waypoints: [{pan_degrees: 8, tilt_degrees: -17}],
      });
    """
    result = subprocess.run(
        [shutil.which("node") or "node", "--input-type=module", "-e", source],
        capture_output=True,
        text=True,
        check=False,
    )

    assert result.returncode == 0, result.stderr
