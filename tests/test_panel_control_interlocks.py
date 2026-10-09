from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to run the panel control-policy contract")
def test_stale_status_locks_torque_and_power_on_but_preserves_manual_cut() -> None:
    source = r"""
      import assert from 'node:assert/strict';
      import {
        axisReadbackPresentation,
        axisStopControlState,
        axisTorqueControlState,
        bestEffortStopOutcome,
        controlStatusAgeSecondsAt,
        controlStatusAgeSecondsAtResponse,
        isControlStatusFresh,
        motorPowerControlState,
      } from './web/gimbal_control_interlocks.mjs';

      assert.equal(isControlStatusFresh(2.5), true);
      assert.equal(isControlStatusFresh(2.5001), false);
      assert.equal(isControlStatusFresh(null), false);
      const ageAtReceipt = controlStatusAgeSecondsAt(0.4, 1000, 1000);
      const ageBeforeExpiry = controlStatusAgeSecondsAt(ageAtReceipt, 1000, 3000);
      const ageAfterExpiry = controlStatusAgeSecondsAt(ageAtReceipt, 1000, 3101);
      assert.equal(isControlStatusFresh(ageBeforeExpiry), true);
      assert.equal(isControlStatusFresh(ageAfterExpiry), false, 'monotonic elapsed time expires a stalled status response');
      assert.equal(controlStatusAgeSecondsAt(0.1, 1000, 999), null, 'invalid monotonic ordering fails closed');
      const delayedResponseAge = controlStatusAgeSecondsAtResponse(0, 2600, 3600, 3600);
      assert.equal(isControlStatusFresh(delayedResponseAge), false,
        'a status response whose request already consumed the freshness budget stays expired');
      assert.equal(controlStatusAgeSecondsAtResponse(0, null, 3600, 3600), null,
        'missing request timing fails closed');
      for (const invalidRtt of [undefined, Number.NaN, -1]) {
        const age = controlStatusAgeSecondsAtResponse(0, invalidRtt, 3600, 3600);
        assert.equal(age, null, 'missing or invalid response timing must fail closed');
        assert.deepEqual(axisReadbackPresentation({online: true, statusAgeSeconds: age}), {kind: 'stale'});
        assert.equal(axisTorqueControlState({
          statusAgeSeconds: age,
          motorPowerOn: true,
          canEnabled: false,
          hasPositionReference: false,
          actionBusy: false,
        }).holdDisabled, true);
      }
      const delayedTorque = axisTorqueControlState({
        statusAgeSeconds: delayedResponseAge,
        motorPowerOn: true,
        canEnabled: false,
        hasPositionReference: false,
        actionBusy: false,
      });
      assert.equal(delayedTorque.holdDisabled, true, 'a delayed response cannot re-enable torque controls');
      const delayedPower = motorPowerControlState({
        statusAvailable: true,
        statusAgeSeconds: delayedResponseAge,
        motorPowerOn: false,
        actionBusy: false,
      });
      assert.equal(delayedPower.powerOnDisabled, true, 'a delayed response cannot enable motor power');
      assert.equal(delayedPower.manualCutDisabled, false, 'manual power cut remains available with delayed status');
      assert.deepEqual(axisStopControlState(), {disabled: false}, 'stop remains available with delayed status');

      assert.deepEqual(axisReadbackPresentation({online: true, statusAgeSeconds: 0.1}), {kind: 'current'});
      assert.deepEqual(axisReadbackPresentation({online: true, statusAgeSeconds: 3}), {kind: 'stale'});
      assert.deepEqual(axisReadbackPresentation({
        online: false, can_enabled: true, statusAgeSeconds: 0.1,
      }), {kind: 'offline'});
      assert.deepEqual(axisReadbackPresentation({
        online: false, error: 'status refresh in progress', statusAgeSeconds: 0.1,
      }), {kind: 'refreshing'});
      assert.deepEqual(axisReadbackPresentation({
        online: true, error: 'status refresh failed: timeout', statusAgeSeconds: 0.1,
      }), {kind: 'unavailable'});
      assert.deepEqual(axisReadbackPresentation({
        online: false, error: 'motor power GPIO17 is off', statusAgeSeconds: 0.1,
      }), {kind: 'power_off'});
      assert.deepEqual(axisStopControlState(), {disabled: false});
      assert.deepEqual(bestEffortStopOutcome({status: 'ok'}), {
        accepted: true, message: '停止命令已回應；正在確認最新狀態。',
      });
      assert.deepEqual(bestEffortStopOutcome({status: 'stopping'}), {
        accepted: true, message: '已要求平滑停止；正在確認最新狀態。',
      });
      assert.equal(bestEffortStopOutcome({status: 'speed_verification_stopped'}).accepted, true);
      assert.equal(bestEffortStopOutcome({
        status: 'blocked', reason: 'motor_power_gpio17_is_off',
      }).accepted, false);
      assert.equal(bestEffortStopOutcome({status: 'degraded'}).accepted, false);
      assert.equal(bestEffortStopOutcome({}).accepted, false, 'missing status must not be presented as a successful stop');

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
      assert.deepEqual(axisStopControlState(), {disabled: false}, 'stop remains available after freshness expires');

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


def test_panel_render_uses_conservative_status_age_for_controls_and_label() -> None:
    panel = Path(__file__).parents[1] / "web" / "gimbal_panel.html"
    source = panel.read_text(encoding="utf-8")
    render_start = source.index("function render(data) {")
    render_end = source.index("const controlStatusRefresh =", render_start)
    render = source[render_start:render_end]

    assert "formatFreshness(currentStatusAgeSeconds)" in render
    assert "`過期 · ${formatFreshness(currentStatusAgeSeconds)}`" in render
    assert "data.gimbal.status_age_seconds," not in render, (
        "axis control interlocks must receive the RTT-adjusted age, not raw server age"
    )
    assert "currentStatusAgeSeconds,\n        data.gimbal.motion_control" in render


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to run the panel control-policy contract")
def test_post_stop_confirmation_waits_out_the_refreshing_placeholder() -> None:
    source = r"""
      import assert from 'node:assert/strict';
      import {confirmFreshReadback} from './web/gimbal_control_interlocks.mjs';

      // The first reads land on the server's "status refresh in progress" placeholder.
      let reads = 0;
      let refreshes = 0;
      const slept = [];
      const ok = await confirmFreshReadback({
        check: () => reads >= 3,
        refresh: async () => { refreshes += 1; reads += 1; },
        sleep: async ms => { slept.push(ms); },
      });
      assert.equal(ok, true);
      assert.equal(refreshes, 3);
      assert.deepEqual(slept, [250, 250, 250]);

      // A readback that never turns current is still reported as unconfirmed, after a bounded wait.
      let calls = 0;
      const never = await confirmFreshReadback({
        check: () => false,
        refresh: async () => { calls += 1; },
        sleep: async () => {},
        attempts: 4,
      });
      assert.equal(never, false);
      assert.equal(calls, 4);

      // An already-current readback needs no extra reads.
      let extra = 0;
      assert.equal(await confirmFreshReadback({check: () => true, refresh: async () => { extra += 1; }}), true);
      assert.equal(extra, 0);
    """
    result = subprocess.run(
        ["node", "--input-type=module", "-e", source],
        cwd=Path(__file__).parents[1],
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr or result.stdout
