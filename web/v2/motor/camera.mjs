import {h} from '../ui/dom.mjs';
import {button} from '../ui/controls.mjs';

const UNAVAILABLE = {
  service_not_installed: '尚未部署', config_missing: '缺少設定', supervisor_missing: '就緒探針不存在',
  mediamtx_missing: '串流程式不存在', mediamtx_version_unsupported: '串流版本不相容',
  tailnet_address_mismatch: 'Tailnet 位址不符', configuration_invalid: '設定不完整',
  service_not_loaded: '服務未載入', service_state_unknown: '狀態無法確認',
};
const RETRY_MS = 1500;

/** Live view (the panel's /cam proxy) with an on/off switch; the frame loads only while the camera is on. */
export function mountCamera(root, {model}) {
  const frame = h('iframe', {class: 'camera-frame', title: '鏡頭即時影像', hidden: true});
  const placeholder = h('div', {class: 'camera-off l'}, '鏡頭關閉');
  const pill = h('span', {class: 'pill'});
  const toggle = button('', () => model.run(
    () => model.call('/api/camera/power', {method: 'POST', body: JSON.stringify({enabled: !enabled})}),
    enabled ? '鏡頭已關閉' : '鏡頭已開啟',
  ));
  root.append(h('div', {class: 'row spread'}, pill, toggle), h('div', {class: 'camera-view'}, frame, placeholder));
  let enabled = false;
  let live = false;
  let version = 0;
  let retry = null;

  function load() {
    clearTimeout(retry);
    version += 1;
    frame.src = `/cam/?v=${version}`;
  }

  frame.addEventListener('load', () => {
    try {
      const text = frame.contentDocument?.body?.innerText || '';
      if (frame.contentDocument?.body?.dataset?.cameraProxyError === 'true' || text.includes('"status": "error"') || text.includes('無法連線')) {
        if (live) retry = setTimeout(load, RETRY_MS);
      }
    } catch {
      // a cross-origin frame cannot be inspected; treat it as playing
    }
  });

  model.snapshot.subscribe(snapshot => {
    const camera = snapshot.camera || {};
    const available = camera.available !== false;
    const reason = typeof camera.reason === 'string' ? camera.reason : camera.enabled ? 'camera_running' : 'camera_stopped';
    enabled = available && camera.enabled === true;
    pill.textContent = enabled ? '開啟' : !available ? UNAVAILABLE[reason] || '目前無法使用' : camera.state === 'failed' ? '啟動失敗' : '關閉';
    pill.dataset.state = enabled ? 'open' : 'stale';
    toggle.textContent = enabled ? '關閉鏡頭' : '開啟鏡頭';
    toggle.disabled = model.busy.get() || !available;
    frame.hidden = !enabled;
    placeholder.hidden = enabled;
    if (enabled && !live) {
      live = true;
      load();
    } else if (!enabled && live) {
      live = false;
      clearTimeout(retry);
      frame.src = 'about:blank';
    }
  });
}
