// Owns browser-local system history, raw IMU history, retention, and stream
// measurements. It has no DOM dependency; the panel owns presentation/rendering.

const LEGACY_HEALTH_HISTORY_KEY = 'gimbal-re.health-history.v1';
const TELEMETRY_HISTORY_KEY = 'pan-tilt-gimbal.telemetry-history.v1';
const TELEMETRY_HISTORY_MAX = 4320;
const TELEMETRY_HISTORY_RETENTION_MS = 6 * 60 * 60 * 1000;
const TELEMETRY_SAMPLE_INTERVAL_MS = 5000;
const TELEMETRY_STALE_SECONDS = 15;
const TELEMETRY_WINDOW_KEY = 'gimbal-re.health-window-seconds.v1';
export const TELEMETRY_WINDOWS = Object.freeze([10, 60, 300, 900, 3600, 21600]);

const IMU_SERIES_KEYS = Object.freeze([
  'gyro_x_dps', 'gyro_y_dps', 'gyro_z_dps', 'accel_x_g', 'accel_y_g', 'accel_z_g',
]);
const IMU_HISTORY_FLUSH_INTERVAL_MS = 1000;
const IMU_RECEIVE_RATE_WINDOW_MS = 5000;
const IMU_HISTORY_RETENTION_MS = 6 * 60 * 60 * 1000;
const IMU_MEMORY_RETENTION_MS = 60 * 1000;
const IMU_HISTORY_DATABASE = 'pan-tilt-gimbal-telemetry';
const IMU_HISTORY_DATABASE_VERSION = 1;
const IMU_HISTORY_STORE = 'imu_chunks';
const IMU_MAX_CHART_POINTS = 3600;
const IMU_CHART_BIN_COUNT = Math.floor(IMU_MAX_CHART_POINTS / 12);

function finiteNumber(value) {
  if (value == null || value === '') return null;
  const number = Number(value);
  return Number.isFinite(number) ? number : null;
}

function browserLocalStorage() {
  try { return globalThis.localStorage; } catch (_) { return null; }
}

function emptyImuSeries() {
  return Object.fromEntries(IMU_SERIES_KEYS.map(key => [key, null]));
}

function sourceIdAndSequence(sample) {
  return `${sample.sourceId}:${sample.sequence}`;
}

function normalizeTelemetrySample(sample) {
  const timestamp = finiteNumber(sample?.timestamp);
  if (timestamp == null) return null;
  const sourceSystem = sample.system || sample;
  return {
    timestamp,
    system: {
      temperature_c: finiteNumber(sourceSystem.temperature_c),
      load_1m: finiteNumber(sourceSystem.load_1m),
      undervoltage_now: sourceSystem.undervoltage_now === true,
      throttled_now: sourceSystem.throttled_now === true,
    },
    // Historical v1 IMU means are intentionally excluded: they are not raw samples.
    imu: emptyImuSeries(),
  };
}

function pruneTelemetryHistory(samples, referenceTime = Date.now()) {
  const cutoff = referenceTime - TELEMETRY_HISTORY_RETENTION_MS;
  return samples.filter(sample => sample.timestamp >= cutoff && sample.timestamp <= referenceTime)
    .sort((left, right) => left.timestamp - right.timestamp)
    .slice(-TELEMETRY_HISTORY_MAX);
}

function vectorValues(value) {
  return Array.isArray(value) && value.length === 3 && value.every(item => finiteNumber(item) != null)
    ? value.map(Number) : [null, null, null];
}

export class TelemetryHistoryStore {
  constructor({
    localStorage = browserLocalStorage(),
    indexedDB = globalThis.indexedDB,
    idbKeyRange = globalThis.IDBKeyRange,
    now = () => Date.now(),
    monotonicNow = () => globalThis.performance?.now?.() ?? Date.now(),
    browserSessionId = globalThis.crypto?.randomUUID?.()
      || `${Date.now().toString(36)}-${Math.random().toString(36).slice(2)}`,
  } = {}) {
    this.localStorage = localStorage;
    this.indexedDB = indexedDB;
    this.idbKeyRange = idbKeyRange;
    this.now = now;
    this.monotonicNow = monotonicNow;
    this.browserSessionId = browserSessionId;
    this.systemHistory = this.#loadTelemetryHistory();
    this.lastSystemSampleAt = 0;
    this.imuHistory = [];
    this.currentChunk = null;
    this.databasePromise = null;
    this.writeChain = Promise.resolve();
    this.storageError = null;
    this.lastPruneAt = 0;
    this.lastMemoryPruneAt = 0;
    this.lastHistoryQueryAt = 0;
    this.stream = this.#emptyStreamState();
  }

  #emptyStreamState() {
    return {
      lastSampleAt: 0,
      gyroReceiveTimes: [],
      accelReceiveTimes: [],
      receivedGyroRateHz: null,
      receivedAccelRateHz: null,
      latestGyro: null,
      latestAccel: null,
      lastSourceId: null,
      lastSequence: null,
      lastDropCount: 0,
      droppedSamples: 0,
      observedGyroRateHz: null,
      observedAccelRateHz: null,
      gyroGapEstimate: 0,
      accelGapEstimate: 0,
    };
  }

  #loadTelemetryHistory() {
    try {
      const current = JSON.parse(this.localStorage?.getItem(TELEMETRY_HISTORY_KEY) || 'null');
      if (Array.isArray(current)) {
        const retained = pruneTelemetryHistory(current.map(normalizeTelemetrySample).filter(Boolean), this.now());
        if (JSON.stringify(retained) !== JSON.stringify(current)) this.#saveSystemHistory(retained);
        return retained;
      }
      const legacy = JSON.parse(this.localStorage?.getItem(LEGACY_HEALTH_HISTORY_KEY) || '[]');
      if (!Array.isArray(legacy)) return [];
      const retained = pruneTelemetryHistory(legacy.map(normalizeTelemetrySample).filter(Boolean), this.now());
      if (retained.length) this.#saveSystemHistory(retained);
      return retained;
    } catch (_) {
      return [];
    }
  }

  #saveSystemHistory(samples = this.systemHistory) {
    try { this.localStorage?.setItem(TELEMETRY_HISTORY_KEY, JSON.stringify(samples)); } catch (_) {}
  }

  #updateReceiveRateWindow(timestamps, receivedAt, hasSample) {
    if (hasSample) timestamps.push(receivedAt);
    while (timestamps.length && receivedAt - timestamps[0] > IMU_RECEIVE_RATE_WINDOW_MS) timestamps.shift();
    const span = timestamps.length > 1 ? timestamps.at(-1) - timestamps[0] : 0;
    return span > 0 ? (timestamps.length - 1) * 1000 / span : null;
  }

  getSystemHistory() { return this.systemHistory; }

  appendSystemSample(health, {force = false} = {}) {
    const now = this.now();
    if (!force && this.lastSystemSampleAt && now - this.lastSystemSampleAt < TELEMETRY_SAMPLE_INTERVAL_MS) return false;
    this.lastSystemSampleAt = now;
    const healthAge = finiteNumber(health?.age_seconds);
    const systemFresh = health != null && healthAge != null && healthAge <= TELEMETRY_STALE_SECONDS;
    this.systemHistory.push({
      timestamp: now,
      system: {
        temperature_c: systemFresh ? finiteNumber(health.temperature_c) : null,
        load_1m: systemFresh ? finiteNumber(health.load_1m) : null,
        undervoltage_now: systemFresh ? health.undervoltage_now === true : null,
        throttled_now: systemFresh ? health.throttled_now === true : null,
      },
      imu: emptyImuSeries(),
    });
    this.systemHistory = pruneTelemetryHistory(this.systemHistory, now);
    this.#saveSystemHistory();
    return true;
  }

  recordSystemGap() {
    return this.appendSystemSample(null, {force: true});
  }

  loadWindowSeconds() {
    try {
      const value = Number(this.localStorage?.getItem(TELEMETRY_WINDOW_KEY));
      return TELEMETRY_WINDOWS.includes(value) ? value : 60;
    } catch (_) {
      return 3600;
    }
  }

  saveWindowSeconds(seconds) {
    if (!TELEMETRY_WINDOWS.includes(seconds)) return false;
    try { this.localStorage?.setItem(TELEMETRY_WINDOW_KEY, String(seconds)); } catch (_) {}
    this.lastHistoryQueryAt = 0;
    return true;
  }

  getImuStatus(now = this.now()) {
    const state = this.stream;
    return {
      ...state,
      ageMs: state.lastSampleAt ? Math.max(0, now - state.lastSampleAt) : null,
      latestGyro: state.latestGyro ? [...state.latestGyro] : null,
      latestAccel: state.latestAccel ? [...state.latestAccel] : null,
    };
  }

  getLiveImuSamples() { return this.imuHistory; }

  ingestImu(payload, receivedAt = this.monotonicNow()) {
    const timestamp = finiteNumber(payload?.timestamp_ms);
    const sequence = finiteNumber(payload?.sequence);
    const sourceId = typeof payload?.source_id === 'string' ? payload.source_id : null;
    if (timestamp == null || sequence == null || !sourceId) return false;
    const gyro = vectorValues(payload.gyro_dps);
    const accel = vectorValues(payload.accel_g);
    const droppedBefore = Math.max(0, Math.floor(finiteNumber(payload.dropped_before) || 0));
    const state = this.stream;
    const sameSource = sourceId === state.lastSourceId;
    const previousDropCount = sameSource ? state.lastDropCount : 0;
    const sequenceGap = sameSource && state.lastSequence != null
      ? Math.max(0, sequence - state.lastSequence - 1) : 0;
    const gapBefore = Boolean(state.lastSourceId && (
      !sameSource || (state.lastSequence != null && sequence !== state.lastSequence + 1)
      || droppedBefore > previousDropCount
    ));
    const sample = {
      timestamp, sourceId, sequence, droppedBefore, gapBefore,
      imu: {
        gyro_x_dps: gyro[0], gyro_y_dps: gyro[1], gyro_z_dps: gyro[2],
        accel_x_g: accel[0], accel_y_g: accel[1], accel_z_g: accel[2],
      },
    };
    state.lastSourceId = sourceId;
    state.lastSequence = sequence;
    state.droppedSamples += Math.max(sequenceGap, Math.max(0, droppedBefore - previousDropCount));
    state.lastDropCount = droppedBefore;
    state.lastSampleAt = this.now();
    state.observedGyroRateHz = finiteNumber(payload.gyro_rate_hz);
    state.observedAccelRateHz = finiteNumber(payload.accel_rate_hz);
    state.gyroGapEstimate = Math.max(0, Math.floor(finiteNumber(payload.gyro_gap_estimate) || 0));
    state.accelGapEstimate = Math.max(0, Math.floor(finiteNumber(payload.accel_gap_estimate) || 0));
    if (gyro.some(value => value != null)) state.latestGyro = gyro;
    if (accel.some(value => value != null)) state.latestAccel = accel;
    if (!sameSource) {
      state.gyroReceiveTimes = [];
      state.accelReceiveTimes = [];
    }
    state.receivedGyroRateHz = this.#updateReceiveRateWindow(
      state.gyroReceiveTimes, receivedAt, gyro.some(value => value != null),
    );
    state.receivedAccelRateHz = this.#updateReceiveRateWindow(
      state.accelReceiveTimes, receivedAt, accel.some(value => value != null),
    );
    this.imuHistory.push(sample);
    if (this.now() - this.lastMemoryPruneAt >= 1000) {
      this.lastMemoryPruneAt = this.now();
      const memoryCutoff = timestamp - IMU_MEMORY_RETENTION_MS;
      this.imuHistory = this.imuHistory.filter(item => item.timestamp >= memoryCutoff);
    }
    const second = Math.floor(timestamp / 1000);
    if (!this.currentChunk || this.currentChunk.second !== second || this.currentChunk.sourceId !== sourceId) {
      void this.flushImuHistoryChunk();
      this.currentChunk = {second, sourceId, samples: []};
    }
    this.currentChunk.samples.push(sample);
    if (this.now() - this.lastPruneAt >= 60_000) {
      this.lastPruneAt = this.now();
      void this.pruneImuHistory();
    }
    return true;
  }

  resetStreamConnection() {
    this.stream.lastDropCount = 0;
    this.stream.gyroReceiveTimes = [];
    this.stream.accelReceiveTimes = [];
    this.stream.receivedGyroRateHz = null;
    this.stream.receivedAccelRateHz = null;
  }

  #openImuHistoryDatabase() {
    if (this.databasePromise) return this.databasePromise;
    this.databasePromise = new Promise((resolve, reject) => {
      if (!this.indexedDB) {
        reject(new Error('此瀏覽器不支援 IMU 歷史儲存'));
        return;
      }
      const request = this.indexedDB.open(IMU_HISTORY_DATABASE, IMU_HISTORY_DATABASE_VERSION);
      request.onupgradeneeded = () => {
        const database = request.result;
        if (!database.objectStoreNames.contains(IMU_HISTORY_STORE)) {
          const store = database.createObjectStore(IMU_HISTORY_STORE, {keyPath: 'id'});
          store.createIndex('second', 'second', {unique: false});
        }
      };
      request.onsuccess = () => {
        request.result.onversionchange = () => request.result.close();
        resolve(request.result);
      };
      request.onerror = () => reject(request.error || new Error('IMU 歷史資料庫無法開啟'));
    }).catch(error => {
      this.databasePromise = null;
      throw error;
    });
    return this.databasePromise;
  }

  flushImuHistoryChunk() {
    const chunk = this.currentChunk;
    if (!chunk || !chunk.samples.length) return this.writeChain;
    this.currentChunk = null;
    const count = chunk.samples.length;
    const record = {
      id: `${this.browserSessionId}:${chunk.second}:${chunk.sourceId}:${chunk.samples[0].sequence}`,
      second: chunk.second,
      sourceId: chunk.sourceId,
      firstSequence: chunk.samples[0].sequence,
      lastSequence: chunk.samples.at(-1).sequence,
      count,
      timestamps: new Float64Array(count),
      sequences: new Uint32Array(count),
      values: new Float32Array(count * 6),
      dropped: new Uint32Array(count),
    };
    chunk.samples.forEach((sample, index) => {
      record.timestamps[index] = sample.timestamp;
      record.sequences[index] = sample.sequence;
      record.dropped[index] = sample.droppedBefore;
      IMU_SERIES_KEYS.forEach((key, axis) => {
        const value = sample.imu[key];
        record.values[index * 6 + axis] = value == null ? NaN : value;
      });
    });
    this.writeChain = this.writeChain.then(async () => {
      const database = await this.#openImuHistoryDatabase();
      await new Promise((resolve, reject) => {
        const transaction = database.transaction(IMU_HISTORY_STORE, 'readwrite');
        transaction.objectStore(IMU_HISTORY_STORE).put(record);
        transaction.oncomplete = resolve;
        transaction.onerror = () => reject(transaction.error || new Error('IMU 歷史寫入失敗'));
        transaction.onabort = () => reject(transaction.error || new Error('IMU 歷史寫入中止'));
      });
      this.storageError = null;
    }).catch(error => {
      this.storageError = error?.message || 'IMU 歷史無法保存';
    });
    return this.writeChain;
  }

  pruneImuHistory() {
    const cutoffSecond = Math.floor((this.now() - IMU_HISTORY_RETENTION_MS) / 1000);
    return this.#openImuHistoryDatabase().then(database => new Promise((resolve, reject) => {
      const transaction = database.transaction(IMU_HISTORY_STORE, 'readwrite');
      const request = transaction.objectStore(IMU_HISTORY_STORE).index('second')
        .openCursor(this.idbKeyRange.upperBound(cutoffSecond));
      request.onsuccess = () => {
        const cursor = request.result;
        if (!cursor) return;
        cursor.delete();
        cursor.continue();
      };
      transaction.oncomplete = resolve;
      transaction.onerror = () => reject(transaction.error || new Error('IMU 歷史清理失敗'));
      transaction.onabort = () => reject(transaction.error || new Error('IMU 歷史清理中止'));
    })).catch(error => {
      this.storageError = error?.message || 'IMU 歷史清理失敗';
    });
  }

  async queryImuHistory(startMs, endMs) {
    const compress = endMs - startMs > 60_000;
    const bins = compress ? Array.from({length: IMU_CHART_BIN_COUNT}, () => new Map()) : null;
    const raw = compress ? null : [];
    const lastBySource = new Map();
    const startSecond = Math.floor(startMs / 1000);
    const endSecond = Math.floor(endMs / 1000);
    await this.flushImuHistoryChunk();
    const database = await this.#openImuHistoryDatabase();
    return new Promise((resolve, reject) => {
      const transaction = database.transaction(IMU_HISTORY_STORE, 'readonly');
      const request = transaction.objectStore(IMU_HISTORY_STORE).index('second')
        .openCursor(this.idbKeyRange.bound(startSecond, endSecond));
      request.onerror = () => reject(request.error || new Error('IMU 歷史讀取失敗'));
      request.onsuccess = () => {
        const cursor = request.result;
        if (!cursor) {
          const samples = compress ? bins.flatMap(bucket => [...bucket.values()]) : raw;
          if (compress) samples.forEach(sample => { sample.downsampled = true; });
          const unique = new Map();
          for (const sample of samples) unique.set(sourceIdAndSequence(sample), sample);
          resolve([...unique.values()].sort((left, right) => left.timestamp - right.timestamp));
          return;
        }
        const chunk = cursor.value;
        for (let index = 0; index < chunk.count; index += 1) {
          const timestamp = chunk.timestamps[index];
          if (timestamp < startMs || timestamp > endMs) continue;
          const sequence = chunk.sequences[index];
          const prior = lastBySource.get(chunk.sourceId);
          if (prior && sequence <= prior.sequence) continue;
          const droppedBefore = chunk.dropped[index];
          const gapBefore = Boolean(prior && (
            sequence !== prior.sequence + 1 || droppedBefore > prior.droppedBefore
          ));
          lastBySource.set(chunk.sourceId, {sequence, droppedBefore});
          const values = Array.from(chunk.values.subarray(index * 6, index * 6 + 6), value =>
            Number.isFinite(value) ? value : null
          );
          const sample = {
            timestamp, sourceId: chunk.sourceId, sequence, droppedBefore, gapBefore,
            imu: {
              gyro_x_dps: values[0], gyro_y_dps: values[1], gyro_z_dps: values[2],
              accel_x_g: values[3], accel_y_g: values[4], accel_z_g: values[5],
            },
          };
          if (!compress) {
            raw.push(sample);
            continue;
          }
          const binIndex = Math.min(
            IMU_CHART_BIN_COUNT - 1,
            Math.floor(((timestamp - startMs) / Math.max(1, endMs - startMs)) * IMU_CHART_BIN_COUNT),
          );
          const bin = bins[binIndex];
          if (gapBefore) bin.set(`${sourceIdAndSequence(sample)}:gap`, sample);
          for (const key of IMU_SERIES_KEYS) {
            const value = finiteNumber(sample.imu[key]);
            if (value == null) continue;
            const minimumKey = `${key}:min`;
            const maximumKey = `${key}:max`;
            const minimum = bin.get(minimumKey);
            const maximum = bin.get(maximumKey);
            if (!minimum || value < minimum.imu[key]) bin.set(minimumKey, sample);
            if (!maximum || value > maximum.imu[key]) bin.set(maximumKey, sample);
          }
        }
        cursor.continue();
      };
    });
  }

  composeImuChartSamples(baseSamples, liveSamples, startMs, endMs, baseThroughMs) {
    const merged = new Map();
    for (const sample of baseSamples) {
      if (sample.timestamp >= startMs && sample.timestamp <= endMs) {
        merged.set(sourceIdAndSequence(sample), sample);
      }
    }
    for (const sample of liveSamples) {
      if (sample.timestamp < baseThroughMs || sample.timestamp < startMs || sample.timestamp > endMs) continue;
      merged.set(sourceIdAndSequence(sample), sample);
    }
    return [...merged.values()].sort((left, right) => left.timestamp - right.timestamp);
  }

  async flush() { await this.flushImuHistoryChunk(); }

  static get constants() {
    return Object.freeze({
      systemRetentionMs: TELEMETRY_HISTORY_RETENTION_MS,
      systemMaxSamples: TELEMETRY_HISTORY_MAX,
      systemSampleIntervalMs: TELEMETRY_SAMPLE_INTERVAL_MS,
      imuSamplePeriodMs: 1000 / 52,
      imuReadoutRefreshIntervalMs: 250,
      imuChartRenderIntervalMs: 100,
      imuHistoryFlushIntervalMs: IMU_HISTORY_FLUSH_INTERVAL_MS,
      imuReceiveRateWindowMs: IMU_RECEIVE_RATE_WINDOW_MS,
      imuHistoryRetentionMs: IMU_HISTORY_RETENTION_MS,
      imuStreamUrl: '/api/imu/stream',
      telemetryStaleSeconds: TELEMETRY_STALE_SECONDS,
    });
  }
}
