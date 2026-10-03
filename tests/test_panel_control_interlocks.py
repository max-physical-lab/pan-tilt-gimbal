from __future__ import annotations

import shutil
import subprocess

import pytest


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to run the panel control-policy contract")
def test_stale_status_locks_torque_and_power_on_but_preserves_manual_cut() -> None:
    source = r"""
      import assert from 'node:assert/strict';
      import {
        axisTorqueControlState,
        isControlStatusFresh,
        motorPowerControlState,
      } from './web/gimbal_control_interlocks.mjs';

      assert.equal(isControlStatusFresh(2.5), true);
      assert.equal(isControlStatusFresh(2.5001), false);
      assert.equal(isControlStatusFresh(null), false);

      const torque = axisTorqueControlState({
        statusAgeSeconds: 4,
        motorPowerOn: true,
        canEnabled: false,
        hasPositionReference: false,
        actionBusy: false,
      });
      assert.deepEqual(torque, {holdDisabled: true, releaseDisabled: true});
      const staleRelease = axisTorqueControlState({
        statusAgeSeconds: 4,
        motorPowerOn: true,
        canEnabled: true,
        hasPositionReference: false,
        actionBusy: false,
      });
      assert.equal(staleRelease.releaseDisabled, true, 'stale status must lock an otherwise-available release action');
      const freshTorque = axisTorqueControlState({
        statusAgeSeconds: 0.1,
        motorPowerOn: true,
        canEnabled: false,
        hasPositionReference: false,
        actionBusy: false,
      });
      assert.equal(freshTorque.holdDisabled, false, 'fresh status still permits the otherwise-valid hold action');

      const stalePower = motorPowerControlState({
        statusAvailable: true,
        statusAgeSeconds: 4,
        motorPowerOn: false,
        actionBusy: false,
      });
      assert.equal(stalePower.powerOnHidden, false);
      assert.equal(stalePower.powerOnDisabled, true);
      assert.equal(stalePower.manualCutHidden, false);
      assert.equal(stalePower.manualCutDisabled, false);

      const unavailablePower = motorPowerControlState({
        statusAvailable: false,
        statusAgeSeconds: null,
        motorPowerOn: null,
        actionBusy: false,
      });
      assert.equal(unavailablePower.powerOnHidden, true);
      assert.equal(unavailablePower.powerOnDisabled, true);
      assert.equal(unavailablePower.manualCutHidden, false);
      assert.equal(unavailablePower.manualCutDisabled, false);
    """
    result = subprocess.run(
        [shutil.which("node") or "node", "--input-type=module", "-e", source],
        capture_output=True,
        text=True,
        check=False,
    )

    assert result.returncode == 0, result.stderr
