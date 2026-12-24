import {createStore} from '../core/store.mjs';
import {deriveKinematics} from './derive.mjs';
import {AXIS_IDS} from './snapshot.mjs';

const PREVIEW_DEBOUNCE_MS = 200;
const TRACE_POLL_MS = 250;
const MAX_SAMPLES = 4000;
const PRE_START_SLACK_S = 0.2;
const TRACE_TIMEOUT_MS = 3000;
const FINISHED = new Set(['settled', 'complete', 'cancelled', 'already_at_target']);
const query = params => `pan=${params.pan}&tilt=${params.tilt}&t_ref=${params.tRef}&rate=${params.rate}&points=400`;

const emptyState = () => ({preview: null, error: null, note: null, phase: 'idle', plan: null, measured: {}, cursor: null});

/**
 * What the three charts show. Idle: the planner's own curves for the parameters on screen
 * (server-side preview, re-requested as they change). From the moment a run starts the plan is
 * frozen and the measured encoder curves are collected next to it, until the user changes the
 * parameters again or clears them.
 */
export function createTrajectoryModel({model}) {
  const state = createStore(emptyState());
  const patch = changes => state.set({...state.get(), ...changes});
  let timer;
  let ticket = 0;
  let poll;
  let cursors = {};
  let t0 = null;
  let baseline = 0;
  let last = null;
  let startAnswered = false;

  const get = path => model.call(path, {}, TRACE_TIMEOUT_MS);

  function request(params, {ready = true} = {}) {
    last = {params, ready};
    clearTimeout(timer);
    if (state.get().phase === 'running') return;
    if (state.get().phase !== 'idle') clear();
    if (!ready) { patch({preview: null, error: '先擷取兩軸參考位置，才能預覽規劃曲線。'}); return; }
    timer = setTimeout(async () => {
      const mine = (ticket += 1);
      try {
        const preview = await get(`/api/motion/position/preview?${query(params)}`);
        if (mine !== ticket || state.get().phase !== 'idle') return;
        patch({preview: preview.status === 'ok' ? preview : null, error: preview.status === 'ok' ? null : preview.reason || preview.status});
      } catch (error) {
        if (mine === ticket) patch({preview: null, error: error.message});
      }
    }, PREVIEW_DEBOUNCE_MS);
  }

  async function pollOnce() {
    const current = state.get();
    if (t0 == null) {
      const first = await get(`/api/motion/position/trace?axis=1&after_sequence=${baseline}&limit=1`).catch(() => null);
      if (first?.samples?.[0]) t0 = first.samples[0].monotonic;
      else return;
    }
    const measured = {...current.measured};
    for (const id of AXIS_IDS) {
      const trace = await get(`/api/motion/position/encoder-trace?axis=${id}&after_sequence=${cursors[id] ?? 0}&limit=2048`).catch(() => null);
      if (!trace?.samples?.length) continue;
      cursors[id] = trace.samples[trace.samples.length - 1].sequence;
      const rows = measured[id] ? {t: [...measured[id].raw.t], v: [...measured[id].raw.v]} : {t: [], v: []};
      for (const sample of trace.samples) {
        const t = sample.monotonic - t0;
        if (t < -PRE_START_SLACK_S || sample.encoder_velocity_degrees_per_second == null) continue;
        rows.t.push(t);
        rows.v.push(sample.encoder_velocity_degrees_per_second);
      }
      if (rows.t.length > MAX_SAMPLES) { rows.t.splice(0, rows.t.length - MAX_SAMPLES); rows.v.splice(0, rows.v.length - MAX_SAMPLES); }
      measured[id] = {raw: rows, ...deriveKinematics(rows.t, rows.v)};
    }
    const last = Math.max(0, ...AXIS_IDS.map(id => measured[id]?.t.at(-1) ?? 0));
    patch({measured, cursor: last});
  }

  /** Freeze the plan on screen and start collecting measured curves; false if there is no plan. */
  async function beginRun() {
    const {preview} = state.get();
    if (!preview) return false;
    const trace = await get('/api/motion/position/trace?axis=1&after_sequence=999999999&limit=1').catch(() => null);
    baseline = trace?.latest_sequence ?? 0;
    const encoder = await Promise.all(AXIS_IDS.map(id => get(`/api/motion/position/encoder-trace?axis=${id}&after_sequence=999999999&limit=1`).catch(() => null)));
    cursors = Object.fromEntries(AXIS_IDS.map((id, index) => [id, encoder[index]?.latest_sequence ?? 0]));
    t0 = null;
    startAnswered = false;
    patch({phase: 'running', plan: preview, measured: {}, cursor: 0, note: null});
    poll = setInterval(() => pollOnce().catch(() => {}), TRACE_POLL_MS);
    return true;
  }

  /** The start was accepted and `snapshot` was read after that: from here on the path state is this run's. */
  function started(snapshot) {
    startAnswered = true;
    observe(snapshot);
  }

  function endRun(phase) {
    clearInterval(poll);
    pollOnce().catch(() => {}).finally(() => patch({phase}));
  }

  function abortRun() {
    clearInterval(poll);
    patch({phase: 'idle', plan: null, measured: {}, cursor: null});
  }

  /** Follow the controller's path state: a finished or stopped path ends collection. Until the start is answered it is the previous path's. */
  function observe(snapshot) {
    if (state.get().phase !== 'running' || !startAnswered) return;
    const pathState = snapshot.path?.state;
    const settled = AXIS_IDS.every(id => ['settled', 'ready'].includes(snapshot.motion[id]?.state));
    if (FINISHED.has(pathState) || (pathState == null && settled && t0 != null)) endRun('done');
    else if (['fault', 'failed', 'error', 'power_off'].includes(pathState)) endRun('fault');
  }

  /** Re-plan with the last parameters (used after the limits changed). */
  function refresh() {
    if (last) request(last.params, {ready: last.ready});
  }

  function note(text) {
    patch({note: text});
  }

  function clear() {
    clearInterval(poll);
    ticket += 1;
    state.set(emptyState());
  }

  return {state, request, refresh, note, beginRun, started, abortRun, observe, clear};
}
