from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to run the panel stop-queue contract")
def test_stop_click_during_busy_action_is_visible_and_dispatched_once() -> None:
    source = r"""
      import assert from 'node:assert/strict';
      import {createAxisStopRequestQueue} from './web/gimbal_stop_requests.mjs';

      let safetyActionPending = true;
      let releaseSafetyAction;
      const safetyActionGate = new Promise(resolve => { releaseSafetyAction = resolve; });
      const visibleOutcomes = [];
      const serverStops = [];
      const queue = createAxisStopRequestQueue({
        isActionPending: () => safetyActionPending,
        waitForAction: () => safetyActionGate,
        onAccepted: (nodeId, {queued}) => {
          if (queued) visibleOutcomes.push(`axis ${nodeId}: stop queued behind active action`);
        },
        submit: async nodeId => {
          serverStops.push(nodeId);
          return {status: 'stopping', nodeId};
        },
      });

      const first = queue.request(1);
      assert.equal(first.accepted, true);
      assert.equal(first.queued, true);
      assert.equal(queue.isBlocked(1), true, 'speed must lock as soon as stop is accepted');
      assert.deepEqual(visibleOutcomes, ['axis 1: stop queued behind active action']);
      const repeated = queue.request(1);
      assert.equal(repeated.deduplicated, true);
      assert.strictEqual(repeated.promise, first.promise);
      const otherAxis = queue.request(2);
      assert.equal(otherAxis.queued, true);
      assert.equal(serverStops.length, 0, 'server stop must wait until the active mutation finishes');

      safetyActionPending = false;
      releaseSafetyAction();
      const results = await Promise.all([first.promise, repeated.promise, otherAxis.promise]);
      assert.deepEqual(serverStops, [1, 2], 'both accepted axis stops must be dispatched serially');
      assert.deepEqual(results, [
        {status: 'stopping', nodeId: 1},
        {status: 'stopping', nodeId: 1},
        {status: 'stopping', nodeId: 2},
      ]);
      assert.equal(queue.isBlocked(1), false, 'verified successful submission releases the stop lock');
      assert.deepEqual(visibleOutcomes, [
        'axis 1: stop queued behind active action',
        'axis 2: stop queued behind active action',
      ]);

      let attempts = 0;
      let visibleFailure = null;
      const failingQueue = createAxisStopRequestQueue({
        isActionPending: () => false,
        waitForAction: async () => {},
        onAccepted: () => {},
        submit: async () => {
          attempts += 1;
          if (attempts === 1) throw new Error('CAN stop timeout');
          return {status: 'stopping'};
        },
      });
      const failed = failingQueue.request(1);
      const observedFailure = failed.promise.catch(error => {
        visibleFailure = error.message || '停止請求失敗，結果未確認。';
      });
      await observedFailure;
      assert.equal(visibleFailure, 'CAN stop timeout');
      assert.equal(failingQueue.isBlocked(1), true, 'uncertain stop must keep speed locked');
      const retry = failingQueue.request(1);
      assert.deepEqual(await retry.promise, {status: 'stopping'});
      assert.equal(attempts, 2, 'a failed request must release its per-axis queue entry');
      assert.equal(failingQueue.isBlocked(1), false, 'successful retry releases the per-axis lock');

      let queuedActionPending = true;
      let releaseQueuedAction;
      const queuedActionGate = new Promise(resolve => { releaseQueuedAction = resolve; });
      const dispatchedSpeeds = [];
      const timers = new Map();
      let nextTimer = 0;
      const localSpeed = {desired: 48, timer: null};
      const safetyQueue = createAxisStopRequestQueue({
        isActionPending: () => queuedActionPending,
        waitForAction: () => queuedActionGate,
        onAccepted: nodeId => {
          localSpeed.desired = 0;
          if (localSpeed.timer != null) timers.delete(localSpeed.timer);
          localSpeed.timer = null;
        },
        submit: async nodeId => {
          assert.equal(localSpeed.desired, 0);
          dispatchedSpeeds.push(`stop:${nodeId}`);
          return true;
        },
      });
      function sendSpeed(nodeId, speed) {
        if (safetyQueue.isBlocked(nodeId)) {
          localSpeed.desired = 0;
          return false;
        }
        localSpeed.desired = speed;
        const timerId = ++nextTimer;
        localSpeed.timer = timerId;
        timers.set(timerId, () => flushSpeed(nodeId));
        return true;
      }
      function flushSpeed(nodeId) {
        if (safetyQueue.isBlocked(nodeId)) {
          localSpeed.desired = 0;
          return false;
        }
        dispatchedSpeeds.push(`speed:${nodeId}:${localSpeed.desired}`);
        return true;
      }
      const staleTimerCallback = () => flushSpeed(1);
      localSpeed.timer = ++nextTimer;
      timers.set(localSpeed.timer, staleTimerCallback);
      const queuedStop = safetyQueue.request(1);
      assert.equal(queuedStop.queued, true);
      assert.equal(sendSpeed(1, 90), false, 'slider input must be rejected throughout a pending stop');
      assert.equal(localSpeed.desired, 0);
      staleTimerCallback();
      assert.deepEqual(dispatchedSpeeds, [], 'even an already dequeued timer cannot dispatch an F6 speed command');
      queuedActionPending = false;
      releaseQueuedAction();
      await queuedStop.promise;
      assert.deepEqual(dispatchedSpeeds, ['stop:1']);
      assert.equal(sendSpeed(1, 20), true, 'a fresh slider event is accepted after confirmed stop completion');
      flushSpeed(1);
      assert.deepEqual(dispatchedSpeeds, ['stop:1', 'speed:1:20']);
      let stopAttempt = 0;
      const recoveryQueue = createAxisStopRequestQueue({
        isActionPending: () => false,
        waitForAction: async () => {},
        onAccepted: () => {},
        submit: async () => {
          stopAttempt += 1;
          if (stopAttempt === 1) return false; // stale/offline post-stop status
          return true; // accepted stop plus a fresh online status cycle
        },
      });
      const unconfirmed = recoveryQueue.request(2);
      await assert.rejects(unconfirmed.promise, /停止尚未確認/);
      assert.equal(recoveryQueue.isBlocked(2), true);
      const recovered = recoveryQueue.request(2);
      assert.equal(recovered.accepted, true, 'stop remains available while recovery-locked');
      assert.equal(await recovered.promise, true);
      assert.equal(recoveryQueue.isBlocked(2), false);
      assert.equal(stopAttempt, 2);
    """
    result = subprocess.run(
        [shutil.which("node") or "node", "--input-type=module", "-e", source],
        capture_output=True,
        text=True,
        check=False,
    )

    assert result.returncode == 0, result.stderr


def test_panel_guards_every_speed_dispatch_entry_during_stop_recovery() -> None:
    source = (Path(__file__).parents[2] / "web" / "gimbal_panel.html").read_text(encoding="utf-8")
    def function_body(name: str, following: str) -> str:
        start = source.index(f"function {name}")
        end = source.index(following, start)
        return source[start:end]

    assert "axisStopRequests.isBlocked(id)" in function_body("startSpeedHeartbeat", "function scheduleSpeedFlush")
    assert "axisStopRequests.isBlocked(id)" in function_body("scheduleSpeedFlush", "async function flushSpeed")
    assert "axisStopRequests.isBlocked(id)" in function_body("flushSpeed", "function sendSpeed")
    assert "axisStopRequests.isBlocked(id)" in function_body("sendSpeed", "const poseController = createPoseControlPanel")
    assert "positionMode || actionBusy || !statusFresh || !motorPowerOn" in source
    assert "speed.disabled = !(liveSpeed?.isActive())" in source
    assert "await confirmFreshReadback({" in source
    assert "}).kind === 'current'" in source
    assert "停止請求已回應，本軸狀態已更新且在線；此狀態不代表機構已完全停穩。" in source
    assert "停止已確認，已取得停止後的最新本軸狀態。" not in source
    assert "角速度控制已鎖定；再次按「停止」可重試。" in source


def test_first_safety_mutation_dispatches_before_waiting_for_status_confirmation() -> None:
    source = (Path(__file__).parents[2] / "web" / "gimbal_panel.html").read_text(encoding="utf-8")
    action_start = source.index("async function action(")
    action_end = source.index("const speedState = new Map();", action_start)
    action_body = source[action_start:action_end]

    assert action_body.index("const result = await fn();") < action_body.index("await refresh();"), (
        "a pending status GET may delay confirmation, but must not gate the first safety POST"
    )
    stop_start = source.index("async function requestBestEffortAxisStop(")
    stop_end = source.index("async function waitForActionCycle", stop_start)
    assert "call('/api/motor/stop'" in source[stop_start:stop_end]
    power_start = source.index("document.querySelectorAll('[data-motor-power]')")
    power_end = source.index("document.querySelectorAll('[data-fan-mode]')", power_start)
    assert "action(() => call('/api/power/motor'" in source[power_start:power_end]
