from __future__ import annotations

from pathlib import Path
import re
import shutil
import subprocess

import pytest


HTML = (Path(__file__).parents[1] / "web" / "gimbal_panel.html").read_text(encoding="utf-8")


def _telemetry_panel(name: str) -> str:
    match = re.search(
        rf'<div class="diagnostic-block telemetry-panel" data-telemetry-panel="{name}">(.*?)</div>\s*</div>\s*</div>',
        HTML,
        re.DOTALL,
    )
    assert match, f"missing telemetry panel: {name}"
    return match.group(0)


def test_imu_and_system_have_the_same_time_controls_and_chart_structure() -> None:
    panels = [_telemetry_panel("imu"), _telemetry_panel("system")]

    for panel in panels:
        assert panel.count('data-telemetry-window="10"') == 1
        assert panel.count('data-telemetry-window="60"') == 1
        assert panel.count('data-telemetry-window="60" aria-pressed="true"') == 1
        assert panel.count('data-telemetry-window="300"') == 1
        assert panel.count('data-telemetry-window="900"') == 1
        assert panel.count('data-telemetry-window="3600"') == 1
        assert panel.count('data-telemetry-window="21600"') == 1
        assert panel.count("data-telemetry-follow") == 1
        assert panel.count("data-telemetry-chart") == 1
        assert panel.count("data-telemetry-meta") == 1
        assert panel.count("data-telemetry-legend") == 1
        assert 'data-telemetry-state' in panel


def test_system_and_imu_keep_shared_controls_but_use_rate_appropriate_storage() -> None:
    assert "const TELEMETRY_HISTORY_KEY = 'pan-tilt-gimbal.telemetry-history.v1';" in HTML
    assert "const LEGACY_HEALTH_HISTORY_KEY = 'gimbal-re.health-history.v1';" in HTML
    assert "function loadTelemetryHistory()" in HTML
    assert "function addTelemetrySample(health, force = false)" in HTML
    assert "function renderTelemetryPanel(panel, samples, referenceTime)" in HTML
    assert "function setTelemetryWindow(seconds)" in HTML
    assert "function setTelemetryFollow(follow)" in HTML
    assert "button.textContent = telemetryFollowLive ? '暫停追隨' : '恢復追隨';" in HTML
    assert "const TELEMETRY_HISTORY_RETENTION_MS = 6 * 60 * 60 * 1000;" in HTML
    assert "const TELEMETRY_SAMPLE_INTERVAL_MS = 5000;" in HTML
    assert "const IMU_SAMPLE_PERIOD_MS = 1000 / 52;" in HTML
    assert "const IMU_HISTORY_RETENTION_MS = 6 * 60 * 60 * 1000;" in HTML
    assert "const IMU_STREAM_URL = '/api/imu/stream';" in HTML
    assert "new EventSource(IMU_STREAM_URL)" in HTML
    assert "indexedDB.open(IMU_HISTORY_DATABASE, IMU_HISTORY_DATABASE_VERSION)" in HTML
    assert "function flushImuHistoryChunk()" in HTML
    assert "function composeImuChartSamples(" in HTML
    assert "const samples = composeImuChartSamples(" in HTML
    assert "function pruneTelemetryHistory(samples, referenceTime = Date.now())" in HTML
    assert "samples.filter(sample => sample.timestamp >= cutoff && sample.timestamp <= referenceTime)" in HTML
    assert "const retained = pruneTelemetryHistory(current.map(normalizeTelemetrySample).filter(Boolean));" in HTML
    assert "localStorage.setItem(TELEMETRY_HISTORY_KEY, JSON.stringify(retained))" in HTML
    assert "telemetryHistory = pruneTelemetryHistory(telemetryHistory, now);" in HTML
    assert "addTelemetrySample(health);" in HTML
    assert "imu: Object.fromEntries(IMU_SERIES_KEYS.map(key => [key, null]))" in HTML
    assert "addTelemetrySample(null, true)" in HTML
    assert "IMU 曲線保留約 52 Hz 原始樣本" in HTML
    assert "const IMU_CHART_RENDER_INTERVAL_MS = 100;" in HTML
    assert "const IMU_READOUT_REFRESH_INTERVAL_MS = 250;" in HTML
    assert "const IMU_RECEIVE_RATE_WINDOW_MS = 5000;" in HTML
    assert "receivedAt - timestamps[0] > IMU_RECEIVE_RATE_WINDOW_MS" in HTML
    assert "setInterval(updateImuStreamReadout, IMU_READOUT_REFRESH_INTERVAL_MS);" in HTML
    assert "Never substitute the low-rate health summary for a missing live" in HTML
    assert "metrics.gyro_mean_dps" not in HTML
    assert "metrics.accel_mean_g" not in HTML


def test_imu_history_contains_xyz_channels_and_rejects_stale_samples() -> None:
    for field in (
        "gyro_x_dps", "gyro_y_dps", "gyro_z_dps",
        "accel_x_g", "accel_y_g", "accel_z_g",
    ):
        assert field in HTML
    assert "imu?.fresh === true && imu?.gyro_data_fresh === true" in HTML
    assert "imu?.fresh === true && imu?.accel_data_fresh === true" in HTML
    assert "function telemetrySeriesSegments(" in HTML
    assert "sample.timestamp - previousTimestamp > expectedSamplePeriod * (isImu ? 1.5 : 2.5)" in HTML
    assert "imuStreamReceivedGyroRateHz" in HTML
    assert "imuStreamReceivedAccelRateHz" in HTML
    assert "const imuStateLabels = {starting: '啟動中', warming_up: '暖機中', stopped: '已停止', unavailable: '無資料'};" in HTML


def test_curve_pause_does_not_stop_telemetry_sampling() -> None:
    assert "function telemetryReferenceTime()" in HTML
    assert "return telemetryFollowLive ? Date.now() : telemetryFrozenAt;" in HTML
    assert "telemetryHistory.push({" in HTML
    assert "function recordTelemetryGap()" in HTML
    assert "已暫停 · " in HTML
    assert "setInterval(updateImuStreamReadout, IMU_READOUT_REFRESH_INTERVAL_MS);" in HTML


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise inline browser logic")
def test_history_retention_prunes_by_age_orders_samples_and_enforces_count_cap() -> None:
    runtime = r"""
const fs = require('node:fs');
const assert = require('node:assert/strict');
const page = fs.readFileSync(0, 'utf8');
const start = page.indexOf('    function pruneTelemetryHistory(');
const end = page.indexOf('\n    function saveTelemetryHistory()', start);
assert.ok(start >= 0 && end > start);
const implementation = page.slice(start, end);
const prune = new Function(
  'TELEMETRY_HISTORY_RETENTION_MS',
  'TELEMETRY_HISTORY_MAX',
  `${implementation}; return pruneTelemetryHistory;`,
)(6 * 60 * 60 * 1000, 3);
const now = 1_000_000_000;
const retention = 6 * 60 * 60 * 1000;
const inWindow = prune([
  {timestamp: now - 3_000},
  {timestamp: now - retention - 1},
  {timestamp: now + 1},
  {timestamp: now - 1_000},
  {timestamp: now - 2_000},
], now);
assert.deepEqual(inWindow.map(sample => sample.timestamp), [now - 3_000, now - 2_000, now - 1_000]);
const boundary = prune([{timestamp: now - retention}, {timestamp: now}], now);
assert.deepEqual(boundary.map(sample => sample.timestamp), [now - retention, now]);
"""
    result = subprocess.run(
        [shutil.which("node") or "node", "-e", runtime],
        input=HTML,
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise inline browser logic")
def test_imu_startup_and_warmup_are_not_misreported_as_missing_data() -> None:
    runtime = r"""
const fs = require('node:fs');
const assert = require('node:assert/strict');
const page = fs.readFileSync(0, 'utf8');
const start = page.indexOf('    function renderImu(imu) {');
const end = page.indexOf('    let fanSettingsDirty = false;', start);
assert.ok(start >= 0 && end > start);
const implementation = page.slice(start, end);
const elements = new Map();
const document = {querySelector(selector) {
  if (!elements.has(selector)) elements.set(selector, {textContent: '', className: ''});
  return elements.get(selector);
}};
const finiteNumber = value => Number.isFinite(Number(value)) ? Number(value) : null;
const renderImu = new Function('document', 'finiteNumber', 'imuStreamLastSampleAt', `${implementation}; return renderImu;`)(document, finiteNumber, 0);
renderImu({state: 'starting', fresh: false});
assert.equal(elements.get('#imu-state').textContent, '啟動中');
renderImu({state: 'warming_up', fresh: false});
assert.equal(elements.get('#imu-state').textContent, '暖機中');
assert.equal(elements.get('#imu-gyro').textContent, '—');
assert.equal(elements.get('#imu-accel').textContent, '—');
renderImu({state: 'unavailable', fresh: false});
assert.equal(elements.get('#imu-state').textContent, '無資料');
"""
    result = subprocess.run(
        [shutil.which("node") or "node", "-e", runtime],
        input=HTML,
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
