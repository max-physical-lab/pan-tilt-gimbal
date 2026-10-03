from __future__ import annotations

import shutil
import subprocess

import pytest


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to run the panel stop-queue contract")
def test_stop_click_during_busy_action_is_visible_and_dispatched_once() -> None:
    source = r"""
      import assert from 'node:assert/strict';
      import {createAxisStopRequestQueue} from './web/gimbal_stop_requests.mjs';

      let actionPending = true;
      let releaseAction;
      const actionGate = new Promise(resolve => { releaseAction = resolve; });
      const visibleOutcomes = [];
      const serverStops = [];
      const queue = createAxisStopRequestQueue({
        isActionPending: () => actionPending,
        waitForAction: () => actionGate,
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
      assert.deepEqual(visibleOutcomes, ['axis 1: stop queued behind active action']);
      const repeated = queue.request(1);
      assert.equal(repeated.deduplicated, true);
      assert.strictEqual(repeated.promise, first.promise);
      const otherAxis = queue.request(2);
      assert.equal(otherAxis.queued, true);
      assert.equal(serverStops.length, 0, 'server stop must wait until the active mutation finishes');

      actionPending = false;
      releaseAction();
      const results = await Promise.all([first.promise, repeated.promise, otherAxis.promise]);
      assert.deepEqual(serverStops, [1, 2], 'both accepted axis stops must be dispatched serially');
      assert.deepEqual(results, [
        {status: 'stopping', nodeId: 1},
        {status: 'stopping', nodeId: 1},
        {status: 'stopping', nodeId: 2},
      ]);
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
      const retry = failingQueue.request(1);
      assert.deepEqual(await retry.promise, {status: 'stopping'});
      assert.equal(attempts, 2, 'a failed request must release its per-axis queue entry');
    """
    result = subprocess.run(
        [shutil.which("node") or "node", "--input-type=module", "-e", source],
        capture_output=True,
        text=True,
        check=False,
    )

    assert result.returncode == 0, result.stderr
