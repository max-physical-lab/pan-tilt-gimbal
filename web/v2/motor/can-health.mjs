import {AXIS_IDS, AXIS_NAMES, finite} from './snapshot.mjs';

/**
 * CAN/encoder health from first principles. The control loop is: command out (F5 position, 0x35
 * poll) -> measurement back (encoder samples). What can hurt it is (1) the loop being dead or
 * stale, (2) measurements arriving late or irregularly, (3) measurements lost, (4) commands
 * late or failing, (5) the bus corrupting frames. Counters only ever grow, so the signal is their
 * change over a window, never their total; totals stay available as raw evidence.
 */
export const WINDOW_SECONDS = 60;
const MIN_SPAN_SECONDS = 5;
const STALE_SAMPLE_SECONDS = 0.5;
const LOSS_WARN_PERCENT = 1;
const JITTER_WARN_RATIO = 3;

const num = value => finite(value) ?? 0;

export function extractCounters(feedback) {
  const counters = {};
  const rx = feedback?.receive;
  if (rx) {
    counters['rx.frames'] = num(rx.received_frames);
    counters['rx.errors'] = num(rx.invalid_frames) + num(rx.receive_errors) + num(rx.transaction_errors);
    counters['rx.overwrites'] = num(rx.inbox_overwrites);
  }
  for (const [name, op] of [['f5', feedback?.tx?.position], ['poll', feedback?.tx?.encoder_poll]]) {
    if (!op) continue;
    counters[`tx.${name}.count`] = num(op.count);
    counters[`tx.${name}.errors`] = num(op.errors);
    counters[`tx.${name}.late`] = num(op.skipped_busy) + num(op.skipped_deadline);
  }
  for (const id of AXIS_IDS) {
    const axis = feedback?.axes?.[String(id)];
    if (!axis) continue;
    counters[`a${id}.samples`] = num(axis.sample_count);
    counters[`a${id}.requests`] = num(axis.poll_requests);
    counters[`a${id}.timeouts`] = num(axis.poll_timeouts);
    counters[`a${id}.faults`] = num(axis.protocol_errors) + num(axis.request_errors) + num(axis.backpressure_events) + num(axis.ring_overwrites);
  }
  return counters;
}

/** Sliding window over counter snapshots; a counter going backwards means the service restarted. */
export function createCounterWindow(seconds = WINDOW_SECONDS) {
  let samples = [];
  return {
    push(now, counters) {
      const last = samples.at(-1);
      if (last && Object.keys(counters).some(key => key in last.counters && counters[key] < last.counters[key])) samples = [];
      samples.push({now, counters});
      samples = samples.filter(sample => now - sample.now <= seconds);
    },
    /** Growth of a counter over the window: {total, perSecond, span}. */
    delta(key) {
      const first = samples[0];
      const last = samples.at(-1);
      const span = first && last ? last.now - first.now : 0;
      if (!first || span < MIN_SPAN_SECONDS || !(key in last.counters) || !(key in first.counters)) return {total: null, perSecond: null, span};
      const total = last.counters[key] - first.counters[key];
      return {total, perSecond: total / span, span};
    },
  };
}

function assessAxis(id, feedback, window, axisStatus, reasons) {
  const metrics = feedback?.axes?.[String(id)];
  const latest = metrics?.latest;
  const requests = window.delta(`a${id}.requests`);
  const timeouts = window.delta(`a${id}.timeouts`);
  const lossPercent = requests.total > 0 ? (timeouts.total / requests.total) * 100 : requests.total === 0 ? 0 : null;
  const mean = finite(metrics?.mean_period_seconds);
  const max = finite(metrics?.maximum_period_seconds);
  const ageSeconds = finite(metrics?.latest_age_seconds);
  const view = {
    id, name: AXIS_NAMES[id], present: Boolean(metrics),
    rateHz: finite(metrics?.measured_rate_hz), ageMs: ageSeconds == null ? null : ageSeconds * 1000,
    periodMs: {min: finite(metrics?.minimum_period_seconds), mean, max}, lossPercent,
    timeouts: timeouts.total, requests: requests.total,
    source: latest?.source ?? null,
    autoReturn: metrics?.auto_return_period_ms == null ? null : {ms: metrics.auto_return_period_ms, uncertain: metrics.auto_return_uncertain === true},
    faults: window.delta(`a${id}.faults`).total,
  };
  if (!metrics) return view;
  if (axisStatus?.online === false) reasons.bad.push(`${AXIS_NAMES[id]} 離線，沒有 Encoder 回報`);
  else if (ageSeconds == null) reasons.bad.push(`${AXIS_NAMES[id]} 尚無 Encoder 樣本`);
  else if (ageSeconds > STALE_SAMPLE_SECONDS) reasons.bad.push(`${AXIS_NAMES[id]} 最新樣本已是 ${(ageSeconds * 1000).toFixed(0)} ms 前`);
  if (lossPercent > LOSS_WARN_PERCENT) reasons.warn.push(`${AXIS_NAMES[id]} 近 ${WINDOW_SECONDS}s 輪詢逾時 ${timeouts.total}/${requests.total}（${lossPercent.toFixed(1)}%）`);
  if (mean && max && max > mean * JITTER_WARN_RATIO) reasons.warn.push(`${AXIS_NAMES[id]} 樣本間隔最長 ${(max * 1000).toFixed(1)} ms，是均值的 ${(max / mean).toFixed(1)} 倍`);
  if (view.faults > 0) reasons.warn.push(`${AXIS_NAMES[id]} 近 ${WINDOW_SECONDS}s 有 ${view.faults} 次協定錯誤或緩衝覆寫`);
  return view;
}

function assessTx(name, op, window, reasons, label) {
  const count = window.delta(`tx.${name}.count`);
  const errors = window.delta(`tx.${name}.errors`).total;
  const late = window.delta(`tx.${name}.late`).total;
  if (errors > 0) reasons.bad.push(`${label} 近 ${WINDOW_SECONDS}s 寫入錯誤 ${errors} 次`);
  if (late > 0) reasons.warn.push(`${label} 近 ${WINDOW_SECONDS}s 延遲或略過 ${late} 次`);
  return {label, present: Boolean(op), rateHz: count.perSecond, errors, late, writeMs: finite(op?.last_write_duration_ms), queueMs: finite(op?.last_queue_wait_ms)};
}

/** Verdict and per-part metrics for the panel; `idle` means "nothing is supposed to be running". */
export function assessCan({feedback, window, snapshot}) {
  const reasons = {bad: [], warn: []};
  const result = {level: 'idle', headline: '尚未啟動', reasons: [], axes: [], tx: [], bus: null, windowSeconds: WINDOW_SECONDS};
  const state = feedback?.state;
  if (!feedback) return {...result, level: 'bad', headline: '無法讀取', reasons: ['控制服務沒有回報排程資料']};
  if (!snapshot.fresh) return {...result, level: 'bad', headline: '讀回過期', reasons: ['排程資料已過期；只代表讀回過期，不代表匯流排停止或馬達離線']};
  if (!snapshot.powerOn || state === 'not_started') return {...result, headline: snapshot.powerOn ? '尚未啟動' : '馬達電源關閉，排程待機'};
  if (state !== 'running') reasons.bad.push(state === 'stopped' ? '接收程序已停止' : '接收程序狀態未確認');
  result.axes = AXIS_IDS.map(id => assessAxis(id, feedback, window, snapshot.axes[id], reasons));
  result.tx = [assessTx('f5', feedback.tx?.position, window, reasons, 'F5 位置指令'), assessTx('poll', feedback.tx?.encoder_poll, window, reasons, '0x35 輪詢')];
  const frames = window.delta('rx.frames');
  const rxErrors = window.delta('rx.errors').total;
  const overwrites = window.delta('rx.overwrites').total;
  if (rxErrors > 0) reasons.warn.push(`匯流排接收近 ${WINDOW_SECONDS}s 有 ${rxErrors} 個錯誤幀`);
  if (overwrites > 0) reasons.warn.push(`接收 inbox 近 ${WINDOW_SECONDS}s 被覆寫 ${overwrites} 次`);
  result.bus = {framesPerS: frames.perSecond, errors: rxErrors, overwrites};
  result.level = reasons.bad.length ? 'bad' : reasons.warn.length ? 'warn' : 'ok';
  result.headline = { bad: '異常', warn: '注意', ok: '正常' }[result.level];
  result.reasons = [...reasons.bad, ...reasons.warn];
  return result;
}
