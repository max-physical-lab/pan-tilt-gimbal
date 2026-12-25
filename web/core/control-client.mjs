/** Motor-control HTTP: the one place that knows the control owner's identity and makes idempotency keys from it. */
const CONTROL_OWNER_ID_PATTERN = /^[a-f0-9]{32}$/;

function isControlMutationPath(path) {
  const route = String(path).split(/[?#]/, 1)[0];
  return route === '/api/power/motor'
    || route.startsWith('/api/motor/')
    || route.startsWith('/api/motion/');
}

function keyBelongsToOwner(key, ownerInstanceId) {
  return typeof key === 'string' && key.startsWith(`${ownerInstanceId}.`);
}

/** Own browser-to-panel HTTP semantics and control-owner-scoped retry identity. */
export function createGimbalControlApiClient({fetchImpl = (...args) => fetch(...args)} = {}) {
  const pendingMutationKeys = new Map();
  const emergencyStopKeys = new Map();
  let controlOwner = null; // {id, clockOffsetMs}: the control process of the last status page and its clock

  function newIdempotencyKey() {
    let randomId;
    if (globalThis.crypto?.randomUUID) randomId = globalThis.crypto.randomUUID();
    else {
      const random = new Uint8Array(16);
      globalThis.crypto.getRandomValues(random);
      randomId = Array.from(random, byte => byte.toString(16).padStart(2, '0')).join('');
    }
    const timestamp = Math.max(0, Math.round(Date.now() + controlOwner.clockOffsetMs)).toString(36);
    return `${controlOwner.id}.${timestamp}.${randomId}`;
  }

  function observeStatus(data) {
    const id = data?.gimbal?.control_owner_instance_id;
    const serverTime = Number(data?.gimbal?.control_owner_time_unix_ms) + (data?._response_age_ms || 0);
    const roundTripMs = Number(data?._client_rtt_ms);
    controlOwner = CONTROL_OWNER_ID_PATTERN.test(id || '') && Number.isFinite(serverTime) && Number.isFinite(roundTripMs)
      // Use the request midpoint so response latency does not bias keys forward.
      ? {id, clockOffsetMs: serverTime - (Date.now() - Math.max(0, roundTripMs) / 2)}
      : null;
  }

  async function call(path, options = {}, timeoutMs = 10000) {
    const startedAt = performance.now();
    const method = String(options.method || 'GET').toUpperCase();
    const headers = new Headers(options.headers || {});
    if (!headers.has('Content-Type')) headers.set('Content-Type', 'application/json');
    const controlMutation = method === 'POST' && isControlMutationPath(path);
    const fingerprint = `${path}\n${options.body ?? ''}`;
    const ownerAtSubmit = controlOwner?.id;
    let idempotencyKey = null;
    if (controlMutation) {
      if (!controlOwner) throw new Error('控制服務狀態尚未就緒，請等狀態更新後再操作。');
      const pending = pendingMutationKeys.get(fingerprint);
      idempotencyKey = pending?.owner === ownerAtSubmit ? pending.key : newIdempotencyKey();
      headers.set('Idempotency-Key', idempotencyKey);
    }
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), timeoutMs);
    let responseHandled = false;
    try {
      const response = await fetchImpl(path, {
        ...options,
        headers,
        signal: controller.signal,
      });
      const data = await response.json();
      responseHandled = true;
      data._client_rtt_ms = Math.round((performance.now() - startedAt) * 10) / 10;
      data._response_age_ms = 1000 * (Number(response.headers.get('X-Response-Age-Seconds')) || 0);
      if (!response.ok) {
        const outcomeUnknown = data.outcome_unknown === true || data.status === 'pending';
        if (controlMutation) {
          if (data.retry_requires_new_key === true) {
            pendingMutationKeys.delete(fingerprint);
            if (controlOwner && data.error === 'stale_control_owner'
              && CONTROL_OWNER_ID_PATTERN.test(data.control_owner_instance_id || '')) {
              controlOwner = {...controlOwner, id: data.control_owner_instance_id};
            }
          } else if (outcomeUnknown) {
            pendingMutationKeys.set(fingerprint, {key: idempotencyKey, owner: ownerAtSubmit});
          } else pendingMutationKeys.delete(fingerprint);
        }
        const requestId = response.headers.get('X-Request-ID') || idempotencyKey;
        const explanation = controlMutation && data.retry_requires_new_key === true
          ? `；原操作結果未確認，先讀取目前狀態；再次操作會建立新識別碼。識別碼 ${requestId}。`
          : controlMutation && outcomeUnknown
            ? `；結果未確認，先讀取目前狀態。識別碼 ${requestId}；重做相同操作會沿用此識別碼。`
            : outcomeUnknown ? '；操作結果未確認，請先讀取目前狀態，再決定是否重試。' : '';
        throw Object.assign(new Error(`${data.message || data.error || data.reason || `HTTP ${response.status}`}${explanation}`), {reason: data.reason});
      }
      if (controlMutation) pendingMutationKeys.delete(fingerprint);
      return data;
    } catch (error) {
      if (controlMutation && !responseHandled) {
        pendingMutationKeys.set(fingerprint, {key: idempotencyKey, owner: ownerAtSubmit});
        throw new Error(`操作連線中斷或回應格式錯誤，結果未確認；先讀取狀態。重做相同操作會沿用識別碼 ${idempotencyKey}。`);
      }
      if (method === 'POST' && !responseHandled) {
        throw new Error('連線中斷，操作結果未確認；先讀取目前狀態，再決定是否重試。');
      }
      if (error.name === 'AbortError') {
        throw new Error('讀取逾時，請稍候再查。');
      }
      throw error;
    } finally {
      clearTimeout(timer);
    }
  }

  function emergencyStopAll() {
    if (!controlOwner) return;
    for (const nodeId of [1, 2]) {
      const previousKey = emergencyStopKeys.get(nodeId);
      const key = keyBelongsToOwner(previousKey, controlOwner.id) ? previousKey : newIdempotencyKey();
      emergencyStopKeys.set(nodeId, key);
      fetchImpl('/api/motor/stop', {
        method: 'POST',
        headers: {'Content-Type': 'application/json', 'Idempotency-Key': key},
        body: JSON.stringify({node_id: nodeId}),
        keepalive: true,
        credentials: 'same-origin',
      }).catch(() => {});
    }
  }

  function clearEmergencyStopKey(nodeId) {
    emergencyStopKeys.delete(nodeId);
  }

  return {call, clearEmergencyStopKey, emergencyStopAll, observeStatus};
}
