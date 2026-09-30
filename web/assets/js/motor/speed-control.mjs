import {CONTROL_OWNER_ID_PATTERN} from "../api-client.mjs";
import {finiteNumber, sliderToRpm} from "./model.mjs";

const HEARTBEAT_INTERVAL_MS = 500;
const COMMAND_INTERVAL_MS = 50;

/** Owns browser-side speed leases, throttling, and release-to-stop safety. */
export function createSpeedController({
  documentRef = document,
  windowRef = window,
  call,
  apiClient,
  axisCard,
  commandSpeedLabel,
  updateMotionTiming,
  show,
  fetchImpl = globalThis.fetch?.bind(globalThis),
  monotonicNow = () => performance.now(),
}) {
  const speedState = new Map();
  const emergencyStopKeys = new Map();

  function stateFor(id) { return speedState.get(Number(id)); }

  function stopHeartbeat(id) {
    const state = stateFor(id);
    if (!state || state.heartbeatTimer == null) return;
    clearInterval(state.heartbeatTimer);
    state.heartbeatTimer = null;
  }

  function startHeartbeat(id) {
    const state = stateFor(id);
    if (!state || state.heartbeatTimer != null || Number(state.desired) === 0
      || !state.leaseGeneration || !Number(state.leaseSpeed)) return;
    state.heartbeatTimer = setInterval(() => {
      if (Number(state.desired) === 0) {
        stopHeartbeat(id);
        return;
      }
      void flush(id, true);
    }, HEARTBEAT_INTERVAL_MS);
  }

  function scheduleFlush(id, urgent = false) {
    const state = stateFor(id);
    if (!state || state.desired == null) return;
    clearTimeout(state.timer);
    const elapsed = state.lastCommandStartedAt == null
      ? COMMAND_INTERVAL_MS : monotonicNow() - state.lastCommandStartedAt;
    state.timer = setTimeout(() => {
      state.timer = null;
      void flush(id);
    }, urgent ? 0 : Math.max(0, COMMAND_INTERVAL_MS - elapsed));
  }

  async function flush(id, heartbeat = false) {
    const state = stateFor(id);
    if (!state || state.inFlight || state.desired == null) return;
    const value = heartbeat ? state.leaseSpeed : state.desired;
    if (value == null || (heartbeat && (!state.leaseGeneration || !Number(value)))) return;
    state.inFlight = true;
    if (!heartbeat) state.lastCommandStartedAt = monotonicNow();
    const commandRevisionAtStart = state.commandRevision;
    try {
      const result = await call(heartbeat ? "/api/motor/speed/heartbeat" : "/api/motor/speed", {
        method: "POST",
        body: JSON.stringify({
          node_id: id,
          speed_rpm: value,
          ...(heartbeat ? {lease_generation: state.leaseGeneration} : {}),
        }),
      }, 2500);
      if (heartbeat) {
        if (result.status === "expired" && state.leaseSpeed === value) {
          state.leaseGeneration = null;
          state.leaseSpeed = null;
          stopHeartbeat(id);
          if (state.desired === value) {
            const control = axisCard(id)?.querySelector("[data-speed]");
            if (control) control.value = "0";
            send(id, 0);
            show("連線逾時，馬達已停止；重新操作速度滑桿可繼續");
          }
        } else if (result.status === "stale" && state.leaseSpeed === value) {
          state.leaseGeneration = null;
          state.leaseSpeed = null;
          stopHeartbeat(id);
          if (state.desired === value) show("速度控制已被較新的操作取代；請重新操作滑桿");
        } else if (result.status === "blocked") {
          state.leaseGeneration = null;
          state.leaseSpeed = null;
          stopHeartbeat(id);
        } else if (result.lease_generation != null) {
          state.leaseGeneration = result.lease_generation;
        }
      } else if (result.lease_generation != null) {
        state.leaseGeneration = result.lease_generation;
        state.leaseSpeed = value;
      } else if (value === 0) {
        state.leaseGeneration = null;
        state.leaseSpeed = 0;
      } else {
        state.leaseGeneration = null;
        state.leaseSpeed = null;
        stopHeartbeat(id);
      }
      if (!heartbeat && state.commandRevision === commandRevisionAtStart && state.desired === value) {
        state.lastCommandStatus = typeof result.command_transport === "string"
          && result.command_transport.startsWith("one_way_f6") ? "sent"
          : result.status === "ok" ? "accepted" : "rejected";
        state.commandSequence = finiteNumber(result.command_sequence);
      }
      state.lastClientRttMs = result._client_rtt_ms;
      if (result.command_timing) state.lastCommandTiming = result.command_timing;
      updateMotionTiming(id);
      if ((!heartbeat || result.command_timing) && result.verification && result.verification !== "verified") {
        show("暫時取不到驅動器轉速回報，正在重試");
      }
    } catch (error) {
      console.error(error);
      if (!heartbeat && state.commandRevision === commandRevisionAtStart && state.desired === value) {
        state.lastCommandStatus = "unknown";
      }
      if (!heartbeat) show(error.message || "速度控制暫時無回應");
    } finally {
      state.inFlight = false;
      if (state.desired !== value) scheduleFlush(id, Number(state.desired) === 0);
    }
    if (!heartbeat && Number(state.desired) !== 0) startHeartbeat(id);
  }

  function send(id, sliderValue) {
    const numericId = Number(id);
    const card = axisCard(numericId);
    if (!card) return;
    const rpm = sliderToRpm(sliderValue);
    card.querySelector('[data-field="target"]').textContent = commandSpeedLabel(rpm, numericId);
    const state = stateFor(numericId) || {
      desired: null, timer: null, inFlight: false, heartbeatTimer: null,
      leaseGeneration: null, leaseSpeed: null, lastCommandStartedAt: null,
    };
    speedState.set(numericId, state);
    state.desired = rpm;
    state.lastCommandAt = Date.now();
    state.commandRevision = (state.commandRevision || 0) + 1;
    if (rpm !== 0) emergencyStopKeys.delete(numericId);
    state.lastCommandStatus = "sending";
    if (rpm === 0) {
      state.leaseGeneration = null;
      stopHeartbeat(numericId);
    }
    scheduleFlush(numericId, rpm === 0);
    if (rpm !== 0) startHeartbeat(numericId);
  }

  function bindControl(card, id) {
    const control = card.querySelector("[data-speed]");
    control.addEventListener("input", event => send(id, event.target.value));
    if (!control.hasAttribute("data-hold-to-run")) return;
    let heldInput = null;
    const releaseHeldInput = (kind, event) => {
      if (!heldInput || heldInput.kind !== kind) return;
      if (kind === "pointer" && event?.pointerId !== heldInput.pointerId) return;
      if (kind === "keyboard" && event?.key !== heldInput.key) return;
      heldInput = null;
      control.value = 0;
      send(id, 0);
    };
    const releaseAnyHeldInput = () => {
      if (!heldInput) return;
      heldInput = null;
      control.value = 0;
      send(id, 0);
    };
    control.addEventListener("pointerdown", event => {
      if (event.button === 0) heldInput = {kind: "pointer", pointerId: event.pointerId};
    });
    for (const eventName of ["pointerup", "pointercancel"]) {
      windowRef.addEventListener(eventName, event => releaseHeldInput("pointer", event), true);
    }
    control.addEventListener("lostpointercapture", event => releaseHeldInput("pointer", event));
    control.addEventListener("keydown", event => {
      if (["ArrowLeft", "ArrowRight", "Home", "End"].includes(event.key)) {
        heldInput = {kind: "keyboard", key: event.key};
      }
    });
    windowRef.addEventListener("keyup", event => releaseHeldInput("keyboard", event), true);
    control.addEventListener("blur", releaseAnyHeldInput);
    windowRef.addEventListener("blur", releaseAnyHeldInput);
  }

  function stopAll() {
    for (const id of [1, 2]) {
      const control = axisCard(id)?.querySelector("[data-speed]");
      if (control) control.value = 0;
      const state = stateFor(id);
      if (state) {
        state.desired = 0;
        clearTimeout(state.timer);
        stopHeartbeat(id);
      }
      const owner = apiClient.getControlOwnerState();
      const protectedControl = CONTROL_OWNER_ID_PATTERN.test(owner.instanceId || "") && owner.clockOffsetKnown;
      if (!protectedControl && !owner.legacyApiConfirmed) continue;
      const headers = {"Content-Type": "application/json"};
      if (protectedControl) {
        const previousKey = emergencyStopKeys.get(id);
        const key = apiClient.keyBelongsToOwner(previousKey, owner.instanceId)
          ? previousKey : apiClient.newIdempotencyKey(owner.instanceId);
        emergencyStopKeys.set(id, key);
        headers["Idempotency-Key"] = key;
      }
      fetchImpl?.("/api/motor/speed", {
        method: "POST", headers, body: JSON.stringify({node_id: id, speed_rpm: 0}),
        keepalive: true, credentials: "same-origin",
      }).catch(() => {});
    }
  }

  windowRef.addEventListener("pagehide", stopAll);
  documentRef.addEventListener("visibilitychange", () => {
    if (documentRef.visibilityState === "hidden") stopAll();
  });
  return {send, stateFor, stopHeartbeat, bindControl, stopAll};
}
