from __future__ import annotations

import shutil
import subprocess

import pytest


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to run the isolated panel module contract")
def test_pose_request_payloads_status_labels_and_refresh_coordination() -> None:
    source = r"""
      import assert from 'node:assert/strict';
      import {
        buildAxisControlStatus,
        buildControlModeStatus,
        createControlStatusRefreshCoordinator,
        buildLatestPoseRetargetRequest,
        buildPosePathRequest,
      } from './web/motor/pose-controls.mjs';

      assert.deepEqual(buildAxisControlStatus({
        online: false, can_enabled: null, error: 'status refresh in progress',
      }, null), {label: '更新中', tone: 'pending'});
      assert.deepEqual(buildAxisControlStatus({
        online: false, can_enabled: null, error: 'status refresh in progress',
      }, 3), {label: '更新中', tone: 'pending'});
      assert.deepEqual(buildAxisControlStatus({online: false, can_enabled: null}, 3), {
        label: '資料過期', tone: 'off',
      });
      assert.deepEqual(buildAxisControlStatus({online: false, can_enabled: true}, 0.1), {
        label: '離線 · 力矩未確認', tone: 'off',
      }, 'a cached enabled bit must not look current when the latest axis read failed');
      assert.deepEqual(buildAxisControlStatus({
        online: false, can_enabled: null, error: 'status refresh failed: timeout',
      }, 0.1), {label: '未確認', tone: 'off'});
      assert.deepEqual(buildAxisControlStatus({
        online: false, can_enabled: null, error: 'motor power GPIO17 is off',
      }, 0.1), {label: '未通電', tone: 'off'});
      assert.deepEqual(buildControlModeStatus({
        statusAgeSeconds: 3, selectedMode: 'position',
        motionById: {1: {reference_captured: true}, 2: {reference_captured: true}},
      }), {label: '未確認', tone: 'off'});
      assert.deepEqual(buildControlModeStatus({
        statusAgeSeconds: 0.1, selectedMode: 'position', transition: 'entering_position',
      }), {label: '切換中：確認兩軸停止', tone: 'pending'});
      assert.deepEqual(buildControlModeStatus({
        statusAgeSeconds: 0.1, selectedMode: 'position', transition: 'position_stopped',
      }), {label: '目標姿態（停止已確認，待擷取參考）', tone: 'pending'});
      assert.deepEqual(buildControlModeStatus({
        statusAgeSeconds: 0.1, selectedMode: 'position',
        motionById: {
          1: {mode: 'planned_position', reference_captured: true},
          2: {mode: 'planned_position', reference_captured: true},
        },
      }), {label: '目標姿態（後端已確認）', tone: 'on'});
      assert.deepEqual(buildControlModeStatus({
        statusAgeSeconds: 0.1, selectedMode: 'speed', motionById: {},
      }), {label: '後端模式未確認', tone: 'off'});
      assert.deepEqual(buildControlModeStatus({
        statusAgeSeconds: 0.1, selectedMode: 'speed',
        motionById: {1: {mode: 'speed'}, 2: {}},
      }), {label: '後端模式未確認', tone: 'off'});
      assert.deepEqual(buildControlModeStatus({
        statusAgeSeconds: 0.1, selectedMode: 'speed',
        motionById: {1: {mode: 'speed'}, 2: {mode: 'planned_position'}},
      }), {label: '兩軸模式不一致', tone: 'off'});
      assert.deepEqual(buildControlModeStatus({
        statusAgeSeconds: 0.1, selectedMode: 'speed',
        motionById: {1: {mode: 'speed'}, 2: {mode: 'speed'}},
      }), {label: '分軸角速度（後端已確認）', tone: 'on'});
      assert.deepEqual(buildControlModeStatus({
        statusAgeSeconds: 0.1, selectedMode: 'position',
        motionById: {1: {mode: 'speed'}, 2: {mode: 'speed'}},
      }), {label: '目標姿態尚未啟用', tone: 'pending'});

      assert.deepEqual(buildPosePathRequest({
        panDegrees: -12.5, tiltDegrees: 24, tRefSeconds: 2.4, updateRateHz: 500,
      }), {
        action: 'start',
        waypoints: [{pan_degrees: -12.5, tilt_degrees: 24}],
        t_ref_seconds: 2.4,
        update_rate_hz: 500,
      });
      assert.deepEqual(buildLatestPoseRetargetRequest({panDegrees: 8, tiltDegrees: -17, replaces: 'a'}), {
        action: 'retarget_latest',
        replaces: 'a',
        waypoints: [{pan_degrees: 8, tilt_degrees: -17}],
      });

      const pendingReads = [];
      const appliedSnapshots = [];
      let secondReadStarted;
      const secondReadStartedPromise = new Promise(resolve => { secondReadStarted = resolve; });
      const coordinator = createControlStatusRefreshCoordinator({
        load: () => new Promise(resolve => {
          pendingReads.push(resolve);
          if (pendingReads.length === 2) secondReadStarted();
        }),
        apply: snapshot => appliedSnapshots.push(snapshot),
      });
      const preMutationRefresh = coordinator.refresh();
      coordinator.invalidate();
      coordinator.invalidate();
      const postMutationRefresh = coordinator.refresh();
      pendingReads[0]({mode: 'planned_position', captured: true});
      await secondReadStartedPromise;
      pendingReads[1]({mode: 'speed', captured: false});
      await Promise.all([preMutationRefresh, postMutationRefresh]);
      assert.deepEqual(appliedSnapshots, [{mode: 'speed', captured: false}],
        'a status snapshot started before a mutation must not overwrite its confirmed state');
    """
    result = subprocess.run(
        [shutil.which("node") or "node", "--input-type=module", "-e", source],
        capture_output=True,
        text=True,
        check=False,
    )

    assert result.returncode == 0, result.stderr
