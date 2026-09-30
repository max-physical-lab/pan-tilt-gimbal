/** Displays the TFT renderer's latest output; this is not an optical capture. */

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
  let lastUpdate = 0;
  let inFlight = false;
  let etag = null;

  function setState(value, text) {
    state.dataset.state = value;
    state.textContent = text;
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

  async function refresh() {
    if (inFlight) return;
    if (documentRef.hidden) {
      timer = schedule(refresh, 1000);
      return;
    }
    inFlight = true;
    const controller = new AbortController();
    const timeout = schedule(() => controller.abort(), 4000);
    try {
      const headers = {Accept: 'image/png'};
      if (etag) headers['If-None-Match'] = etag;
      const response = await fetchImpl('/api/display/frame', {
        cache: 'no-store', headers, signal: controller.signal,
      });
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
      lastUpdate = monotonicNow();
      setState('live', '即時預覽');
    } catch (error) {
      warn('TFT screen mirror unavailable:', error);
      if (lastUpdate && monotonicNow() - lastUpdate <= 5000) {
        setState('stale', '暫時中斷');
      } else {
        setState('error', image.hidden ? '畫面暫不可用' : '畫面未更新');
        if (image.hidden) empty.textContent = '螢幕尚未更新，網頁會自動重試';
      }
    } finally {
      cancel(timeout);
      inFlight = false;
      timer = schedule(refresh, 100);
    }
  }

  const onVisibilityChange = () => {
    if (!documentRef.hidden) {
      cancel(timer);
      void refresh();
    }
  };
  documentRef.addEventListener('visibilitychange', onVisibilityChange);
  return {
    refresh,
    dispose() {
      cancel(timer);
      documentRef.removeEventListener('visibilitychange', onVisibilityChange);
      if (image.src.startsWith('blob:')) revokeObjectURL(image.src);
    },
  };
}
