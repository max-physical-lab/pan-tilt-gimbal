import {AXIS_IDS} from './snapshot.mjs';
import {gearRatio, sliderToRadS} from './speed-math.mjs';

const HEARTBEAT_MS = 500;
const MIN_INTERVAL_MS = 50;
const COMMAND_TIMEOUT_MS = 2500;
const NOT_OPERATOR = new Set(['not_axis_operator', 'operator_claim_changed']);

const blankState = () => ({
  desired: null, timer: null, inFlight: false, inFlightRequest: null, inFlightValue: null,
  heartbeatTimer: null, leaseGeneration: null, leaseSpeed: null, lastCommandStartedAt: null,
  commandRevision: 0, operatorClaim: null, suppressNextFlush: false, lastCommandAt: 0,
});

/**
 * Mode A: per-axis angular-rate commands under a server lease. A command goes out at most every
 * 50 ms, only the newest value queues behind one in flight, and a 500 ms heartbeat renews the
 * lease; the server expiring or superseding it zeroes the intent here. The first rate claims the
 * axis from whoever the last status page named; losing it drops the intent without a stop, which
 * would halt the operator who took over. Moving the slider again claims it back.
 */
export function createSpeedController({model, isBlocked, onTarget, onReset}) {
  const states = new Map(AXIS_IDS.map(id => [id, blankState()]));
  const ratioOf = id => gearRatio(model.snapshot.get().axes[id], id);

  function stopHeartbeat(id) {
    const state = states.get(id);
    clearInterval(state.heartbeatTimer);
    state.heartbeatTimer = null;
  }

  /** Drop every browser-side intent for the axis (stop, mode change, lost readback). */
  function revoke(id) {
    const state = states.get(id);
    state.desired = 0;
    state.commandRevision += 1;
    state.suppressNextFlush = Boolean(state.inFlight && Number(state.inFlightValue) !== 0);
    clearTimeout(state.timer);
    state.timer = null;
    state.leaseSpeed = null;
    state.leaseGeneration = null;
    state.operatorClaim = null;
    stopHeartbeat(id);
    onReset(id);
    onTarget(id, 0);
  }

  function startHeartbeat(id) {
    const state = states.get(id);
    if (isBlocked(id)) return revoke(id);
    if (state.heartbeatTimer || Number(state.desired) === 0 || !state.leaseGeneration || !Number(state.leaseSpeed)) return undefined;
    state.heartbeatTimer = setInterval(() => (Number(state.desired) === 0 ? stopHeartbeat(id) : flush(id, true)), HEARTBEAT_MS);
    return undefined;
  }

  function scheduleFlush(id, urgent = false) {
    const state = states.get(id);
    if (state.desired == null) return;
    if (isBlocked(id)) return revoke(id);
    clearTimeout(state.timer);
    const elapsed = state.lastCommandStartedAt == null ? MIN_INTERVAL_MS : performance.now() - state.lastCommandStartedAt;
    state.timer = setTimeout(() => { state.timer = null; flush(id); }, urgent ? 0 : Math.max(0, MIN_INTERVAL_MS - elapsed));
    return undefined;
  }

  function dropLease(id, state) {
    state.leaseGeneration = null;
    state.leaseSpeed = null;
    stopHeartbeat(id);
  }

  function applyHeartbeat(id, state, value, result) {
    if (result.status === 'expired' && state.leaseSpeed === value) {
      dropLease(id, state);
      if (state.desired === value) {
        onReset(id);
        command(id, 0);
        model.show('連線逾時，馬達已停止；重新操作速度滑桿可繼續', 'warning');
      }
    } else if (result.status === 'stale' && state.leaseSpeed === value) {
      dropLease(id, state);
      if (state.desired === value) model.show('速度控制已被較新的操作取代；請重新操作滑桿', 'warning');
    } else if (result.status === 'blocked') dropLease(id, state);
    else if (result.lease_generation != null) state.leaseGeneration = result.lease_generation;
  }

  function applyCommand(id, state, value, result) {
    if (result.lease_generation != null) {
      state.leaseGeneration = result.lease_generation;
      state.leaseSpeed = value;
    } else if (value === 0) {
      state.leaseGeneration = null;
      state.leaseSpeed = 0;
    } else dropLease(id, state);
  }

  const post = (path, body) => model.call(path, {method: 'POST', body: JSON.stringify(body)}, COMMAND_TIMEOUT_MS);

  /** Send one rate; a rate that starts motion says who sends it and until when it is worth starting. */
  async function sendRate(id, state, rate) {
    const command = {node_id: id, angular_velocity_rad_s: rate};
    if (rate === 0) return post('/api/motor/speed', command);
    const wait = {wait_seconds: COMMAND_TIMEOUT_MS / 1000};
    if (!state.operatorClaim) {
      const replaces = model.snapshot.get().leases?.[id]?.operator_claim ?? null;
      const {operator_claim: claim} = await post('/api/motor/speed/claim', {node_id: id, replaces, ...wait});
      const zeroed = Number(state.desired) === 0; // while the claim was on its way
      if (!(zeroed && state.suppressNextFlush)) state.operatorClaim = claim; // a stop ends the claim, a released slider keeps it
      if (zeroed) return {};
    }
    return post('/api/motor/speed', {...command, ...wait, operator_claim: state.operatorClaim});
  }

  async function flush(id, heartbeat = false) {
    const state = states.get(id);
    if (isBlocked(id)) return revoke(id);
    if (state.inFlight || state.desired == null) return undefined;
    const value = heartbeat ? state.leaseSpeed : state.desired;
    if (value == null || (heartbeat && (!state.leaseGeneration || !Number(value)))) return undefined;
    state.inFlight = true;
    state.inFlightValue = value;
    if (!heartbeat) state.lastCommandStartedAt = performance.now();
    const revisionAtStart = state.commandRevision;
    const leaseAtStart = state.leaseGeneration;
    try {
      const request = heartbeat
        ? post('/api/motor/speed/heartbeat', {node_id: id, angular_velocity_rad_s: value, lease_generation: state.leaseGeneration})
        : sendRate(id, state, value);
      state.inFlightRequest = request;
      const result = await request;
      const current = heartbeat
        ? state.leaseGeneration === leaseAtStart && state.desired === value
        : state.commandRevision === revisionAtStart && state.desired === value;
      if (current) (heartbeat ? applyHeartbeat : applyCommand)(id, state, value, result);
    } catch (error) {
      if (NOT_OPERATOR.has(error.reason)) {
        revoke(id);
        model.show('此軸已由其他操作者接手或已被停止；重新操作滑桿即可接手', 'warning');
      } else if (!heartbeat) model.show(error.message || '速度控制暫時無回應', 'error');
    } finally {
      state.inFlight = false;
      state.inFlightRequest = null;
      state.inFlightValue = null;
      if (state.desired !== value) {
        if (state.suppressNextFlush) state.suppressNextFlush = false;
        else scheduleFlush(id, Number(state.desired) === 0);
      }
    }
    if (!heartbeat && Number(state.desired) !== 0) startHeartbeat(id);
    return undefined;
  }

  /** Command an angular rate (rad/s) for one axis; false when a stop currently owns the axis. */
  function command(id, rate) {
    if (isBlocked(id)) {
      revoke(id);
      return false;
    }
    const state = states.get(id);
    if (rate !== 0) model.api.clearEmergencyStopKey(id);
    onTarget(id, rate);
    state.desired = rate;
    state.lastCommandAt = Date.now();
    state.commandRevision += 1;
    if (rate === 0) {
      state.leaseGeneration = null;
      stopHeartbeat(id);
    }
    scheduleFlush(id, rate === 0);
    if (rate !== 0) startHeartbeat(id);
    return true;
  }

  return {
    command,
    fromSlider: (id, position) => command(id, sliderToRadS(position, ratioOf(id))),
    revoke,
    inFlight: id => states.get(id).inFlightRequest,
    desired: id => states.get(id).desired,
    lastCommandAt: id => states.get(id).lastCommandAt,
    hasIntent: id => Number(states.get(id).desired) !== 0 || states.get(id).leaseGeneration != null,
    ratioOf,
  };
}
