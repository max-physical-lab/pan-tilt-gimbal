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


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise inline rate calculation")
def test_imu_browser_receive_rate_uses_a_stable_five_second_window() -> None:
    runtime = r"""
const fs = require('node:fs');
const assert = require('node:assert/strict');
const page = fs.readFileSync(0, 'utf8');
const match = page.match(/const IMU_RECEIVE_RATE_WINDOW_MS = (\d+);/);
assert.ok(match, 'five-second IMU receive-rate window must be configured');
const windowMs = Number(match[1]);
const start = page.indexOf('    function updateReceiveRateWindow(');
const end = page.indexOf('\n    function addTelemetrySample(', start);
assert.ok(start >= 0 && end > start);
const calculate = new Function('IMU_RECEIVE_RATE_WINDOW_MS',
  `${page.slice(start, end)}; return updateReceiveRateWindow;`)(windowMs);
const timestamps = [];
let rate = null;
for (let index = 0; index <= 260; index += 1) {
  rate = calculate(timestamps, index * (1000 / 52), true);
}
assert.ok(Math.abs(rate - 52) < 0.01, `expected stable 52 Hz rate, got ${rate}`);
assert.ok(timestamps.length >= 250 && timestamps.length <= 262,
  `expected about five seconds of samples, got ${timestamps.length}`);
"""
    result = subprocess.run(
        [shutil.which("node") or "node", "-e", runtime],
        input=HTML,
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr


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


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise IndexedDB chunk logic")
def test_imu_history_flushes_same_second_chunks_without_overwriting_prior_samples() -> None:
    runtime = r"""
const fs = require('node:fs');
const assert = require('node:assert/strict');
const page = fs.readFileSync(0, 'utf8');
const start = page.indexOf('    function flushImuHistoryChunk() {');
const end = page.indexOf('\n    function pruneImuHistory()', start);
assert.ok(start >= 0 && end > start);
const implementation = page.slice(start, end);
const records = [];
const openImuHistoryDatabase = async () => ({
  transaction() {
    const transaction = {
      objectStore() { return {put(record) { records.push(record); }}; },
    };
    for (const event of ['oncomplete', 'onerror', 'onabort']) {
      Object.defineProperty(transaction, event, {set(callback) {
        if (event === 'oncomplete') queueMicrotask(callback);
      }});
    }
    return transaction;
  },
});
const controller = new Function(
  'openImuHistoryDatabase', 'IMU_HISTORY_STORE', 'imuBrowserSessionId',
  'imuCurrentChunk', 'imuHistoryWriteChain', 'imuHistoryStorageError',
  `${implementation}; return {
    setChunk(chunk) { imuCurrentChunk = chunk; },
    flush: flushImuHistoryChunk,
    getWriteChain() { return imuHistoryWriteChain; },
  };`,
)(openImuHistoryDatabase, 'imu-samples', 'session-a', null, Promise.resolve(), null);
const sample = sequence => ({
  timestamp: 1_000_000 + sequence,
  sequence,
  droppedBefore: 0,
  imu: {gyro_x_dps: sequence, gyro_y_dps: 0, gyro_z_dps: 0, accel_x_g: 0, accel_y_g: 0, accel_z_g: 1},
});
(async () => {
  controller.setChunk({second: 1000, sourceId: 'source-a', samples: [sample(1), sample(2)]});
  await controller.flush();
  controller.setChunk({second: 1000, sourceId: 'source-a', samples: [sample(3)]});
  await controller.flush();
  await controller.getWriteChain();
  assert.equal(records.length, 2);
  assert.notEqual(records[0].id, records[1].id);
  assert.equal(records[0].firstSequence, 1);
  assert.equal(records[0].lastSequence, 2);
  assert.equal(records[1].firstSequence, 3);
  assert.equal(records[0].count + records[1].count, 3);
})().catch(error => { console.error(error); process.exitCode = 1; });
"""
    result = subprocess.run(
        [shutil.which("node") or "node", "-e", runtime],
        input=HTML,
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_curve_pause_does_not_stop_telemetry_sampling() -> None:
    assert "function telemetryReferenceTime()" in HTML
    assert "return telemetryFollowLive ? Date.now() : telemetryFrozenAt;" in HTML
    assert "telemetryHistory.push({" in HTML
    assert "function recordTelemetryGap()" in HTML
    assert "已暫停 · " in HTML
    assert "Date.now() - imuLastChartRenderAt >= IMU_CHART_RENDER_INTERVAL_MS" in HTML
    assert "telemetryFollowLive ? Date.now() : telemetryFrozenAt" in HTML


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise inline browser logic")
def test_live_chart_merges_raw_imu_samples_between_history_queries() -> None:
    runtime = r"""
const fs = require('node:fs');
const assert = require('node:assert/strict');
const page = fs.readFileSync(0, 'utf8');
const start = page.indexOf('    function composeImuChartSamples(');
const end = page.indexOf('\n    function queryImuHistory(', start);
assert.ok(start >= 0 && end > start);
const implementation = page.slice(start, end);
const compose = new Function('sourceIdAndSequence', `${implementation}; return composeImuChartSamples;`)(
  sample => `${sample.sourceId}:${sample.sequence}`,
);
const base = [
  {timestamp: 500, sourceId: 'boot-a', sequence: 1},
  {timestamp: 1000, sourceId: 'boot-a', sequence: 2},
];
const live = Array.from({length: 52}, (_, index) => ({
  timestamp: 1000 + index * (1000 / 52),
  sourceId: 'boot-a',
  sequence: index + 2,
}));
const merged = compose(base, live, 500, 2000, 1000);
assert.equal(merged.length, 53);
assert.equal(new Set(merged.map(sample => `${sample.sourceId}:${sample.sequence}`)).size, 53);
assert.equal(merged[0].sequence, 1);
assert.equal(merged.at(-1).sequence, 53);
const frozen = compose(base, live, 500, 1000, 1000);
assert.deepEqual(frozen.map(sample => sample.sequence), [1, 2]);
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
def test_staggered_imu_channels_keep_continuous_lines_and_mark_real_sample_gaps() -> None:
    runtime = r"""
const fs = require('node:fs');
const assert = require('node:assert/strict');
const page = fs.readFileSync(0, 'utf8');
const start = page.indexOf('    function telemetrySeriesSegments(');
const end = page.indexOf('\n    function renderTelemetryHistory(', start);
assert.ok(start >= 0 && end > start);
const implementation = page.slice(start, end);
const value = (sample, path) => path.split('.').reduce((item, part) => item?.[part], sample);
const finite = item => item == null || !Number.isFinite(Number(item)) ? null : Number(item);
const segments = new Function('telemetryValue', 'finiteNumber', `${implementation}; return telemetrySeriesSegments;`)(value, finite);
const period = 1000 / 52;
const staggered = [
  {timestamp: 0, imu: {gyro_x: 1, accel_x: null}},
  {timestamp: period / 2, imu: {gyro_x: null, accel_x: 10}},
  {timestamp: period, imu: {gyro_x: 2, accel_x: null}},
  {timestamp: period * 1.5, imu: {gyro_x: null, accel_x: 11}},
  {timestamp: period * 2, imu: {gyro_x: 3, accel_x: null}},
];
const gyro = segments(staggered, 'imu.gyro_x', period, true);
const accel = segments(staggered, 'imu.accel_x', period, true);
assert.deepEqual(gyro.map(segment => segment.length), [3]);
assert.deepEqual(accel.map(segment => segment.length), [2]);
const missed = segments([
  {timestamp: 0, imu: {gyro_x: 1}},
  {timestamp: period, imu: {gyro_x: 2}},
  {timestamp: period * 3, imu: {gyro_x: 3}},
], 'imu.gyro_x', period, true);
assert.deepEqual(missed.map(segment => segment.length), [2, 1]);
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


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to parse inline browser logic")
def test_dashboard_inline_javascript_parses() -> None:
    runtime = r"""
const fs = require('node:fs');
const childProcess = require('node:child_process');
const page = fs.readFileSync(0, 'utf8');
const scripts = [...page.matchAll(/<script(?:\s[^>]*)?>([\s\S]*?)<\/script>/g)];
if (!scripts.length) throw new Error('dashboard inline script was not found');
for (const [, script] of scripts) {
  const result = childProcess.spawnSync(process.execPath, ['--check', '--input-type=module'], {
    input: script,
    encoding: 'utf8',
  });
  if (result.status !== 0) throw new Error(result.stderr || 'inline module syntax check failed');
}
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
