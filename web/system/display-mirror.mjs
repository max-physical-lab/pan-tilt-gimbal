// Shows the TFT renderer's latest output (the pixels written to the framebuffer),
// not an optical capture of the LCD. Read-only; no DOM globals beyond the injected document.

export const MIRROR_ACTIVE_INTERVAL_MS = 100;
export const MIRROR_HIDDEN_INTERVAL_MS = 1000;
export const MIRROR_REQUEST_TIMEOUT_MS = 4000;
export const MIRROR_STALE_AFTER_MS = 5000;
export const MIRROR_MAX_RETRY_INTERVAL_MS = 1000;

const FAILURE_LABELS = Object.freeze({
  stale: '畫面已過期',
  invalid: '畫面資料異常',
  syncing: '畫面同步中',
  not_ready: '畫面暫不可用',
});

export function mountDisplayMirror(documentRef = document, {
  fetchImpl = globalThis.fetch?.bind(globalThis),
  createObjectURL = value => URL.createObjectURL(value),
  revokeObjectURL = value => URL.revokeObjectURL(value),
  createImage = () => new Image(),
  schedule = (callback, delay) => setTimeout(callback, delay),
  cancel = handle => clearTimeout(handle),
  monotonicNow = () => performance.now(),
  warn = (...args) => console.warn(...args),
} = {}) {
  const image = documentRef.querySelector('#tft-mirror-image');
  const state = documentRef.querySelector('#tft-mirror-state');
  const empty = documentRef.querySelector('#tft-mirror-empty');
  const updated = documentRef.querySelector('#tft-mirror-updated');
  let timer = null;
  let lastSuccess = null;
  let inFlight = false;
  let etag = null;
  let failures = 0;
  let disposed = false;

  function setState(value, text) {
    state.dataset.state = value;
    state.textContent = text;
  }

  function offscreen() {
    // The control tab can be hidden while the browser tab is visible. Start at the
    // parent: the image itself carries `hidden` until its first frame arrives.
    return Boolean(image.parentElement?.closest?.('[hidden]'));
  }

  function updateTimes(response) {
    const renderedAt = response.headers.get('X-Display-Rendered-At');
    const heartbeatAt = response.headers.get('X-Display-Heartbeat-At');
    if (!renderedAt || !heartbeatAt
      || Number.isNaN(Date.parse(renderedAt)) || Number.isNaN(Date.parse(heartbeatAt))) {
      throw new Error('display mirror timestamps are unavailable or invalid');
    }
    updated.textContent = `畫面 ${new Date(renderedAt).toLocaleTimeString()} · 程式在線 ${new Date(heartbeatAt).toLocaleTimeString()}`;
  }

  async function failureReason(response) {
    try {
      const payload = await response.json();
      return typeof payload?.reason === 'string' ? payload.reason : 'not_ready';
    } catch (_) {
      return 'not_ready';
    }
  }

  function nextDelay() {
    if (failures === 0) return MIRROR_ACTIVE_INTERVAL_MS;
    return Math.min(MIRROR_MAX_RETRY_INTERVAL_MS, MIRROR_ACTIVE_INTERVAL_MS * 2 ** Math.min(failures, 4));
  }

  async function refresh() {
    if (inFlight || disposed) return;
    if (documentRef.hidden || offscreen()) {
      cancel(timer);
      timer = schedule(refresh, MIRROR_HIDDEN_INTERVAL_MS);
      return;
    }
    inFlight = true;
    const controller = new AbortController();
    const timeout = schedule(() => controller.abort(), MIRROR_REQUEST_TIMEOUT_MS);
    let reason = 'not_ready';
    try {
      const headers = {Accept: 'image/png'};
      if (etag) headers['If-None-Match'] = etag;
      const response = await fetchImpl('/api/display/frame', {
        cache: 'no-store', headers, signal: controller.signal,
      });
      if (response.status === 503) {
        reason = await failureReason(response);
        throw new Error(`display mirror unavailable: ${reason}`);
      }
      if (response.headers.get('X-Display-Source') !== 'renderer-output') {
        throw new Error('display mirror source is not the renderer output');
      }
      if (response.status === 304) {
        updateTimes(response);
      } else {
        if (!response.ok) throw new Error(`display mirror HTTP ${response.status}`);
        const nextUrl = createObjectURL(await response.blob());
        const decoded = createImage();
        decoded.src = nextUrl;
        try {
          await decoded.decode();
        } catch (error) {
          revokeObjectURL(nextUrl);
          throw error;
        }
        const previousUrl = image.src;
        image.src = nextUrl;
        image.hidden = false;
        empty.hidden = true;
        if (previousUrl.startsWith('blob:')) revokeObjectURL(previousUrl);
        etag = response.headers.get('ETag');
        updateTimes(response);
      }
      lastSuccess = monotonicNow();
      failures = 0;
      setState('live', '即時預覽');
    } catch (error) {
      failures += 1;
      warn('TFT screen mirror unavailable:', error);
      if (lastSuccess !== null && monotonicNow() - lastSuccess <= MIRROR_STALE_AFTER_MS) {
        setState('stale', '暫時中斷');
      } else {
        const label = FAILURE_LABELS[reason] ?? FAILURE_LABELS.not_ready;
        setState(reason === 'stale' ? 'stale' : 'error', image.hidden ? label : '畫面未更新');
        if (image.hidden) empty.textContent = '螢幕尚未更新，網頁會自動重試';
      }
    } finally {
      cancel(timeout);
      inFlight = false;
      if (!disposed) timer = schedule(refresh, nextDelay());
    }
  }

  const onVisibilityChange = () => {
    if (!documentRef.hidden) {
      cancel(timer);
      void refresh();
    }
  };
  documentRef.addEventListener('visibilitychange', onVisibilityChange);
  void refresh();
  return {
    refresh,
    dispose() {
      disposed = true;
      cancel(timer);
      documentRef.removeEventListener('visibilitychange', onVisibilityChange);
      if (image.src.startsWith('blob:')) revokeObjectURL(image.src);
    },
  };
}
