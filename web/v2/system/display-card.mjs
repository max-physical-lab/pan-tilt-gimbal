import {mountDisplayMirror} from '/gimbal_display_mirror.mjs';
import {h} from '../ui/dom.mjs';

/**
 * Pi TFT preview. The reviewed v1 mirror module drives the frame loop (ETag, backoff, staleness) and
 * expects fixed element ids, so the card provides exactly those and reports its state to the model.
 */
export function mountDisplayCard(root, {model}) {
  const state = h('span', {id: 'tft-mirror-state', class: 'pill', 'data-state': 'waiting'}, '等待畫面…');
  root.append(
    h('div', {class: 'row spread'}, h('h3', {}, 'Pi 螢幕輸出'), state),
    h('div', {class: 'screen'},
      h('img', {id: 'tft-mirror-image', alt: 'Pi TFT 顯示程式輸出的畫面預覽', width: 240, height: 320, hidden: true}),
      h('div', {id: 'tft-mirror-empty', class: 'l'}, '等待 Lyra 螢幕更新')),
    h('p', {id: 'tft-mirror-updated', class: 'l'}, '尚未收到畫面'),
    h('p', {class: 'l'}, '這是顯示程式寫入 framebuffer 的畫面，不是對實體螢幕的光學拍攝。'),
  );
  new MutationObserver(() => model.display.set(state.dataset.state)).observe(state, {attributes: true, attributeFilter: ['data-state']});
  return mountDisplayMirror(document);
}
