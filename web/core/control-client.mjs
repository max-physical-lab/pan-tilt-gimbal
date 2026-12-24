const CONTROL_OWNER_ID_PATTERN = /^[a-f0-9]{32}$/;

function isControlMutationPath(path) {
  const route = String(path).split(/[?#]/, 1)[0];
  return route === '/api/power/motor'
    || route.startsWith('/api/motor/')
    || route.startsWith('/api/motion/')
    || route.startsWith('/api/experiment/');
}

function keyBelongsToOwner(key, ownerInstanceId) {
  return typeof key === 'string' && key.startsWith(`${ownerInstanceId}.`);
}

function newIndependentIdempotencyKey(scope) {
  let randomId;
  if (globalThis.crypto?.randomUUID) randomId = globalThis.crypto.randomUUID();
  else {
    const random = new Uint8Array(16);
    globalThis.crypto.getRandomValues(random);
    randomId = Array.from(random, byte => byte.toString(16).padStart(2, '0')).join('');
  }
  return `${scope}.${Date.now().toString(36)}.${randomId}`;
}

/** Own browser-to-panel HTTP semantics and control-owner-scoped retry identity. */
export function createGimbalControlApiClient({fetchImpl = (...args) => fetch(...args)} = {}) {
  const pendingMutationKeys = new Map();
  const emergencyStopKeys = new Map();
  let controlOwnerInstanceId = null;
  let controlOwnerServerClockOffsetMs = null;
  let legacyControlApiConfirmed = false;

  function newIdempotencyKey(ownerInstanceId = controlOwnerInstanceId) {
    if (!CONTROL_OWNER_ID_PATTERN.test(ownerInstanceId || '')) {
      throw new Error('控制服務尚未提供有效執行識別；請稍候讀取狀態後再操作。');
    }
    if (!Number.isFinite(controlOwnerServerClockOffsetMs)) {
      throw new Error('尚未取得控制服務時間；請等狀態更新後再操作。');
    }
    let randomId;
    if (globalThis.crypto?.randomUUID) randomId = globalThis.crypto.randomUUID();
    else {
      const random = new Uint8Array(16);
      globalThis.crypto.getRandomValues(random);
      randomId = Array.from(random, byte => byte.toString(16).padStart(2, '0')).join('');
    }
    const timestamp = Math.max(0, Math.round(Date.now() + controlOwnerServerClockOffsetMs)).toString(36);
    return `${ownerInstanceId}.${timestamp}.${randomId}`;
  }

  function observeStatus(data) {
    const gimbal = data?.gimbal;
    const hasOwnerIdentity = gimbal && (
      Object.prototype.hasOwnProperty.call(gimbal, 'control_owner_instance_id')
      || Object.prototype.hasOwnProperty.call(gimbal, 'control_owner_time_unix_ms')
    );
    legacyControlApiConfirmed = data?.status === 'ok' && Boolean(gimbal) && !hasOwnerIdentity;
    const owner = gimbal?.control_owner_instance_id;
    controlOwnerInstanceId = CONTROL_OWNER_ID_PATTERN.test(owner || '') ? owner : null;
    const serverTime = Number(data?.gimbal?.control_owner_time_unix_ms) + (data?._response_age_ms || 0);
    const roundTripMs = Number(data?._client_rtt_ms);
    if (controlOwnerInstanceId && Number.isFinite(serverTime) && Number.isFinite(roundTripMs)) {
      // Use the request midpoint so response latency does not bias keys forward.
      controlOwnerServerClockOffsetMs = serverTime - (Date.now() - Math.max(0, roundTripMs) / 2);
    } else {
      controlOwnerServerClockOffsetMs = null;
    }
  }

  async function call(path, options = {}, timeoutMs = 10000) {
    const startedAt = performance.now();
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), timeoutMs);
    const requestOptions = {...options};
    const method = String(requestOptions.method || 'GET').toUpperCase();
    const headers = new Headers(requestOptions.headers || {});
    if (!headers.has('Content-Type')) headers.set('Content-Type', 'application/json');
    const bodyText = typeof requestOptions.body === 'string'
      ? requestOptions.body
      : requestOptions.body == null ? '' : JSON.stringify(requestOptions.body);
    const fingerprint = `${method}\n${path}\n${bodyText}`;
    let idempotencyKey = null;
    const ownerAtSubmit = controlOwnerInstanceId;
    const controlMutation = method === 'POST' && isControlMutationPath(path);
    const legacyControlMutation = controlMutation && legacyControlApiConfirmed;
    const independentFacadeMutation = method === 'POST'
      && String(path).split(/[?#]/, 1)[0] === '/api/camera/power';
    let protectedControlMutation = false;
    if (independentFacadeMutation && !headers.has('Idempotency-Key')) {
      // Camera power belongs to the HTTP facade, independent of CAN owner availability.
      headers.set('Idempotency-Key', newIndependentIdempotencyKey('camera'));
    }
    if (controlMutation) {
      if (!CONTROL_OWNER_ID_PATTERN.test(ownerAtSubmit || '') && !legacyControlApiConfirmed) {
        clearTimeout(timer);
        throw new Error('控制服務狀態尚未就緒，請等狀態更新後再操作。');
      }
      if (!Number.isFinite(controlOwnerServerClockOffsetMs) && !legacyControlApiConfirmed) {
        clearTimeout(timer);
        throw new Error('尚未取得控制服務時間，請等狀態更新後再操作。');
      }
      if (CONTROL_OWNER_ID_PATTERN.test(ownerAtSubmit || '')
        && Number.isFinite(controlOwnerServerClockOffsetMs)) {
        protectedControlMutation = true;
        const pending = pendingMutationKeys.get(fingerprint);
        const providedKey = headers.get('Idempotency-Key');
        if (providedKey && !keyBelongsToOwner(providedKey, ownerAtSubmit)) {
          clearTimeout(timer);
          throw new Error('控制服務已重新啟動；先確認目前狀態，再重新操作。');
        }
        idempotencyKey = providedKey
          || (pending?.owner === ownerAtSubmit ? pending.key : newIdempotencyKey(ownerAtSubmit));
        headers.set('Idempotency-Key', idempotencyKey);
      }
    }
    let responseHandled = false;
    try {
      const response = await fetchImpl(path, {
        ...requestOptions,
        headers,
        signal: controller.signal,
      });
      const data = await response.json();
      responseHandled = true;
      data._client_rtt_ms = Math.round((performance.now() - startedAt) * 10) / 10;
      data._response_age_ms = 1000 * (Number(response.headers.get('X-Response-Age-Seconds')) || 0);
      if (!response.ok) {
        const outcomeUnknown = data.outcome_unknown === true || data.status === 'pending';
        if (protectedControlMutation) {
          if (data.retry_requires_new_key === true) {
            pendingMutationKeys.delete(fingerprint);
            if (data.error === 'stale_control_owner'
              && CONTROL_OWNER_ID_PATTERN.test(data.control_owner_instance_id || '')) {
              controlOwnerInstanceId = data.control_owner_instance_id;
            }
          } else if (outcomeUnknown) {
            pendingMutationKeys.set(fingerprint, {key: idempotencyKey, owner: ownerAtSubmit});
          } else pendingMutationKeys.delete(fingerprint);
        }
        const requestId = data.request_id || response.headers.get('X-Request-ID') || idempotencyKey;
        const explanation = protectedControlMutation && data.retry_requires_new_key === true
          ? `；原操作結果未確認，先讀取目前狀態；再次操作會建立新識別碼。識別碼 ${requestId}。`
          : protectedControlMutation && outcomeUnknown
            ? `；結果未確認，先讀取目前狀態。識別碼 ${requestId}；重做相同操作會沿用此識別碼。`
            : legacyControlMutation && outcomeUnknown
              ? '；舊版控制服務沒有防重送保護，請先讀取現況，不要盲目重送。'
              : outcomeUnknown ? '；操作結果未確認，請先讀取目前狀態，再決定是否重試。' : '';
        throw Object.assign(new Error(`${data.message || data.error || `HTTP ${response.status}`}${explanation}`), {reason: data.reason});
      }
      if (protectedControlMutation) pendingMutationKeys.delete(fingerprint);
      return data;
    } catch (error) {
      if (protectedControlMutation && !responseHandled) {
        pendingMutationKeys.set(fingerprint, {key: idempotencyKey, owner: ownerAtSubmit});
        throw new Error(`操作連線中斷或回應格式錯誤，結果未確認；先讀取狀態。重做相同操作會沿用識別碼 ${idempotencyKey}。`);
      }
      if (method === 'POST' && !responseHandled) {
        if (legacyControlMutation) {
          throw new Error('馬達命令回應未確認；舊版控制服務沒有防重送保護，請先讀取現況，不要盲目重送。');
        }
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
    for (const nodeId of [1, 2]) {
      const protectedControl = CONTROL_OWNER_ID_PATTERN.test(controlOwnerInstanceId || '')
        && Number.isFinite(controlOwnerServerClockOffsetMs);
      if (!protectedControl && !legacyControlApiConfirmed) continue;
      const headers = {'Content-Type': 'application/json'};
      if (protectedControl) {
        const previousKey = emergencyStopKeys.get(nodeId);
        const key = keyBelongsToOwner(previousKey, controlOwnerInstanceId)
          ? previousKey : newIdempotencyKey(controlOwnerInstanceId);
        emergencyStopKeys.set(nodeId, key);
        headers['Idempotency-Key'] = key;
      }
      fetchImpl('/api/motor/stop', {
        method: 'POST',
        headers,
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
