from __future__ import annotations

from pathlib import Path
import shutil
import subprocess

import pytest


ROOT = Path(__file__).parents[1]
HTML = (ROOT / "web" / "gimbal_panel.html").read_text(encoding="utf-8")
MODULE = ROOT / "web" / "gimbal_telemetry_history.mjs"


def _telemetry_panel(name: str) -> str:
    import re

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
        for seconds in (10, 60, 300, 900, 3600, 21600):
            assert panel.count(f'data-telemetry-window="{seconds}"') == 1
        assert panel.count('data-telemetry-window="60" aria-pressed="true"') == 1
        assert panel.count("data-telemetry-follow") == 1
        assert panel.count("data-telemetry-chart") == 1
        assert panel.count("data-telemetry-meta") == 1
        assert panel.count("data-telemetry-legend") == 1
        assert "data-telemetry-state" in panel


def test_panel_retains_distinct_system_and_raw_imu_ingestion_paths() -> None:
    assert "import {TelemetryHistoryStore} from '/gimbal_telemetry_history.mjs';" in HTML
    assert "telemetryHistoryStore.appendSystemSample(health)" in HTML
    assert "telemetryHistoryStore.recordSystemGap()" in HTML
    assert "new EventSource(IMU_STREAM_URL)" in HTML
    assert "telemetryHistoryStore.ingestImu(payload)" in HTML
    assert "metrics.gyro_mean_dps" not in HTML
    assert "metrics.accel_mean_g" not in HTML
    module = MODULE.read_text(encoding="utf-8")
    assert "pan-tilt-gimbal.telemetry-history.v1" in module
    assert "gimbal-re.health-history.v1" in module
    assert "pan-tilt-gimbal-telemetry" in module
    assert "createObjectStore(IMU_HISTORY_STORE, {keyPath: 'id'})" in module
    assert "createIndex('second', 'second', {unique: false})" in module
    assert "IMU_HISTORY_DATABASE_VERSION = 1" in module
    assert "IMU_HISTORY_RETENTION_MS = 6 * 60 * 60 * 1000" in module
    assert "IMU_MEMORY_RETENTION_MS = 60 * 1000" in module
    assert "document." not in module


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise browser telemetry contracts")
def test_telemetry_store_contracts_preserve_retention_staleness_gaps_and_offline_mode() -> None:
    runtime = r"""
import assert from 'node:assert/strict';
import {TelemetryHistoryStore, TELEMETRY_WINDOWS} from './web/gimbal_telemetry_history.mjs';

const values = new Map([
  ['gimbal-re.health-history.v1', JSON.stringify([
    {timestamp: 999_000, temperature_c: 42, load_1m: 0.5, gyro_mean_dps: [1, 2, 3]},
    {timestamp: 9_999_999, temperature_c: 99},
  ])],
  ['gimbal-re.health-window-seconds.v1', '60'],
]);
const localStorage = {
  getItem: key => values.get(key) ?? null,
  setItem: (key, value) => values.set(key, value),
};
let wall = 1_000_000;
let mono = 0;
const store = new TelemetryHistoryStore({
  localStorage,
  indexedDB: null,
  now: () => wall,
  monotonicNow: () => mono,
  browserSessionId: 'contract-session',
});
assert.equal(store.loadWindowSeconds(), 60);
assert.equal(store.saveWindowSeconds(7), false);
assert.deepEqual(TELEMETRY_WINDOWS, [10, 60, 300, 900, 3600, 21600]);
assert.equal(store.getSystemHistory().length, 1, 'legacy history is retained only within six hours');
assert.equal(store.getSystemHistory()[0].imu.gyro_x_dps, null, 'legacy IMU means remain excluded');
assert.ok(values.has('pan-tilt-gimbal.telemetry-history.v1'), 'legacy health history migrates');

assert.equal(store.appendSystemSample({age_seconds: 16, temperature_c: 48, load_1m: 1}), true);
assert.equal(store.getSystemHistory().at(-1).system.temperature_c, null, 'stale system health is a gap');
assert.equal(store.appendSystemSample({age_seconds: 0, temperature_c: 48, load_1m: 1}), false,
  'system samples remain at most one per five seconds');
store.recordSystemGap();
assert.equal(store.getSystemHistory().at(-1).system.load_1m, null);

const sample = (sequence, {source = 'sensor-a', dropped = 0, gyro = [1, 2, 3], accel = [0, 0, 1]} = {}) => ({
  timestamp_ms: 1_000_000 + sequence * 20,
  sequence,
  source_id: source,
  dropped_before: dropped,
  gyro_rate_hz: 52,
  accel_rate_hz: 52,
  gyro_gap_estimate: 2,
  accel_gap_estimate: 1,
  gyro_dps: gyro,
  accel_g: accel,
});
for (let sequence = 1; sequence <= 6; sequence += 1) {
  mono = sequence * (1000 / 52);
  assert.equal(store.ingestImu(sample(sequence), mono), true);
}
const status = store.getImuStatus();
assert.ok(Math.abs(status.receivedGyroRateHz - 52) < 0.01, `receive rate ${status.receivedGyroRateHz}`);
assert.equal(status.observedAccelRateHz, 52);
assert.equal(status.gyroGapEstimate, 2);
assert.deepEqual(status.latestGyro, [1, 2, 3]);
assert.equal(store.getLiveImuSamples().length, 6);

mono += 1000 / 52;
store.ingestImu(sample(8, {dropped: 2}), mono);
assert.equal(store.getLiveImuSamples().at(-1).gapBefore, true, 'sequence gap splits rendered segments');
assert.equal(store.getImuStatus().droppedSamples, 2);
store.resetStreamConnection();
assert.equal(store.getImuStatus().receivedGyroRateHz, null);

const live = store.getLiveImuSamples();
const base = [{...live[0], sourceId: 'sensor-a'}];
const merged = store.composeImuChartSamples(base, live, 0, wall + 1000, wall);
assert.equal(merged.length, live.length, 'base and live samples merge by source and sequence');
await store.flush();
assert.match(store.storageError, /不支援 IMU 歷史儲存/, 'no IndexedDB degrades without breaking local telemetry');
"""
    result = subprocess.run(
        [shutil.which("node") or "node", "--input-type=module", "-e", runtime],
        cwd=ROOT,
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is needed to exercise IndexedDB persistence contracts")
def test_telemetry_store_round_trips_packed_indexeddb_chunks() -> None:
    runtime = r"""
import assert from 'node:assert/strict';
import {TelemetryHistoryStore} from './web/gimbal_telemetry_history.mjs';

const rows = [];
let upgraded = false;
let openArguments = null;
const database = {
  objectStoreNames: {contains: () => upgraded},
  createObjectStore(name, options) {
    assert.equal(name, 'imu_chunks');
    assert.deepEqual(options, {keyPath: 'id'});
    upgraded = true;
    return {createIndex(name, key, options) {
      assert.equal(name, 'second');
      assert.equal(key, 'second');
      assert.deepEqual(options, {unique: false});
    }};
  },
  transaction(_name, mode) {
    const transaction = {mode};
    const store = {
      put(record) {
        rows.push(structuredClone(record));
        queueMicrotask(() => transaction.oncomplete?.());
      },
      index(name) {
        assert.equal(name, 'second');
        return {openCursor(range) {
          const matches = rows.filter(row => row.second >= range.lower && row.second <= range.upper);
          const request = {};
          let index = 0;
          const emit = () => {
            if (index >= matches.length) {
              request.result = null;
              if (transaction.mode === 'readwrite') queueMicrotask(() => transaction.oncomplete?.());
            } else {
              const value = matches[index];
              request.result = {
                value,
                continue() { index += 1; queueMicrotask(emit); },
                delete() { rows.splice(rows.indexOf(value), 1); },
              };
            }
            request.onsuccess?.();
          };
          queueMicrotask(emit);
          return request;
        }};
      },
    };
    transaction.objectStore = name => {
      assert.equal(name, 'imu_chunks');
      return store;
    };
    return transaction;
  },
};
const indexedDB = {
  open(name, version) {
    openArguments = [name, version];
    const request = {result: database};
    queueMicrotask(() => {
      if (!upgraded) request.onupgradeneeded?.();
      request.onsuccess?.();
    });
    return request;
  },
};
const idbKeyRange = {
  bound(lower, upper) { return {lower, upper}; },
  upperBound(upper) { return {lower: -Infinity, upper}; },
};
const store = new TelemetryHistoryStore({
  localStorage: null,
  indexedDB,
  idbKeyRange,
  now: () => 30_000_100,
  monotonicNow: () => 0,
  browserSessionId: 'indexeddb-session',
});
const event = (sequence, timestamp, gyro, accel, dropped = 0) => ({
  timestamp_ms: timestamp,
  source_id: 'sensor-a',
  sequence,
  dropped_before: dropped,
  gyro_dps: gyro,
  accel_g: accel,
});
store.ingestImu(event(1, 1_000_000, [1, 2, 3], [0, 0, 1]), 1);
await store.flush();
store.ingestImu(event(2, 29_000_020, [4, 5, 6], [0, 0, 1]), 2);
store.ingestImu(event(3, 29_000_040, [5, 6, 7], [0, 0, 1]), 3);
store.ingestImu(event(5, 29_000_080, [7, 8, 9], [0, 0, 1], 1), 4);
const samples = await store.queryImuHistory(29_000_000, 29_001_000);
assert.deepEqual(openArguments, ['pan-tilt-gimbal-telemetry', 1]);
assert.equal(rows.length, 2, 'a second boundary flushes the previous chunk before the next chunk');
assert.equal(rows.find(row => row.second === 29_000).count, 3);
assert.ok(rows[1].timestamps instanceof Float64Array);
assert.ok(rows[1].sequences instanceof Uint32Array);
assert.ok(rows[1].values instanceof Float32Array);
assert.ok(rows[1].dropped instanceof Uint32Array);
assert.deepEqual(samples.map(sample => sample.sequence), [2, 3, 5]);
assert.equal(samples[0].imu.gyro_y_dps, 5);
assert.equal(samples[2].gapBefore, true, 'persisted sequence/drop counters preserve chart gaps');
assert.equal(samples[2].imu.accel_z_g, 1);
await store.pruneImuHistory();
assert.deepEqual(rows.map(row => row.second), [29_000], 'six-hour retention prunes old chunks');
store.ingestImu(event(6, 29_100_000, [9, 10, 11], [0, 0, 1], 1), 5);
const compressed = await store.queryImuHistory(29_000_000, 29_100_000);
assert.ok(compressed.length > 0);
assert.ok(compressed.every(sample => sample.downsampled === true), 'long views are marked downsampled');
assert.ok(compressed.some(sample => sample.sequence === 5 && sample.gapBefore),
  'downsampling retains a gap marker');
assert.equal(store.storageError, null);
"""
    result = subprocess.run(
        [shutil.which("node") or "node", "--input-type=module", "-e", runtime],
        cwd=ROOT,
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
