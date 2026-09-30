const CAMERA_UNAVAILABLE_LABELS = {
  service_not_installed: '尚未部署',
  config_missing: '缺少設定',
  supervisor_missing: '就緒探針不存在',
  mediamtx_missing: '串流程式不存在',
  mediamtx_version_unsupported: '串流版本不相容',
  tailnet_address_mismatch: 'Tailnet 位址不符',
  configuration_invalid: '設定不完整',
  service_not_loaded: '服務未載入',
  service_state_unknown: '狀態無法確認',
};

export function mountCameraPanel({documentRef = document, call, refresh, show}) {
  const frame = documentRef.querySelector('#camera-frame');
  const view = documentRef.querySelector('#camera-view');
  const state = documentRef.querySelector('#camera-state');
  const toggle = documentRef.querySelector('#camera-toggle');
  let enabled = false;
  let available = false;
  let reason = 'service_not_installed';
  let busy = false;
  let frameVersion = 0;
  let retryTimer = null;

  function clearRetry() {
    if (retryTimer !== null) clearTimeout(retryTimer);
    retryTimer = null;
  }

  function retryFrame() {
    clearRetry();
    if (!enabled || frame.dataset.live !== 'true') return;
    retryTimer = setTimeout(() => {
      retryTimer = null;
      frame.src = `/cam/?v=${++frameVersion}`;
    }, 1500);
  }

  function inspectFrame() {
    if (!enabled) return;
    try {
      const body = frame.contentDocument?.body;
      const text = body?.innerText?.trim() || '';
      const proxyError = body?.dataset?.cameraProxyError === 'true';
      if (proxyError || text.includes('"status": "error"')
        || text.includes('無法透過 Tailscale') || text.includes('無法連線')) {
        view.classList.add('has-error');
        retryFrame();
        return;
      }
      clearRetry();
      view.classList.remove('has-error');
    } catch (_) {
      // A browser security boundary should not break the live-view retry loop.
      clearRetry();
      view.classList.remove('has-error');
    }
  }

  frame.addEventListener('load', inspectFrame);
  frame.addEventListener('error', () => {
    view.classList.add('has-error');
    retryFrame();
  });

  function render(camera) {
    available = camera?.available !== false;
    reason = typeof camera?.reason === 'string'
      ? camera.reason
      : camera?.enabled ? 'camera_running' : 'camera_stopped';
    enabled = Boolean(camera && camera.enabled);
    state.textContent = enabled ? '開啟' : !available
      ? CAMERA_UNAVAILABLE_LABELS[reason] || '目前無法使用'
      : camera?.state === 'failed' ? '啟動失敗' : '關閉';
    state.className = `camera-status ${enabled ? '' : 'off'}`;
    toggle.textContent = enabled ? '關閉鏡頭' : available ? '開啟鏡頭' : '嘗試關閉鏡頭';
    toggle.className = enabled || !available ? 'stop' : 'primary';
    toggle.disabled = busy;
    view.classList.toggle('is-on', enabled);

    if (enabled && frame.dataset.live !== 'true') {
      clearRetry();
      view.classList.remove('has-error');
      frame.src = `/cam/?v=${++frameVersion}`;
      frame.dataset.live = 'true';
    } else if (!enabled && frame.dataset.live === 'true') {
      clearRetry();
      view.classList.remove('has-error');
      frame.src = 'about:blank';
      delete frame.dataset.live;
    }
  }

  function renderUnavailable() {
    state.textContent = '無法連線';
    state.className = 'camera-status off';
    toggle.disabled = true;
  }

  async function togglePower() {
    if (busy) return;
    const desiredEnabled = available && !enabled;
    busy = true;
    render({enabled, available, reason, state: desiredEnabled ? 'starting' : 'stopping'});
    state.textContent = desiredEnabled ? '正在開啟…' : '正在關閉…';
    try {
      await call('/api/camera/power', {
        method: 'POST', body: JSON.stringify({enabled: desiredEnabled}),
      }, 30000);
      await refresh();
    } catch (error) {
      console.error(error);
      show(error instanceof Error && error.message
        ? error.message : '鏡頭操作失敗，請查看診斷與歷史。');
    } finally {
      busy = false;
      await refresh();
    }
  }

  toggle.addEventListener('click', togglePower);
  return {render, renderUnavailable, destroy: clearRetry};
}
