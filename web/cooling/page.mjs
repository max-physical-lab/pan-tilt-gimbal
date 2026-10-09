import {h} from '../ui/dom.mjs';
import {createCoolingModel} from './model.mjs';
import {mountControl} from './control.mjs';
import {mountCurve} from './curve.mjs';
import {mountLive} from './live.mjs';
import {mountReadouts} from './readouts.mjs';

/** The only thing that differs between the two cooling pages; everything else comes from the API view. */
export const PAGES = {
  motor: {title: '馬達散熱', sliderStep: 0.1},
  host: {title: '主機散熱器', sliderStep: 1},
};

const LINK_TEXT = {open: '已連線', connecting: '連線中…', stale: '資料停止更新'};

export function mountCoolingPage(root, kind, {base = ''} = {}) {
  const page = PAGES[kind];
  const model = createCoolingModel(kind, {base});
  const link = h('span', {class: 'pill'});
  const error = h('div', {class: 'notice', hidden: true});
  const readouts = h('section', {class: 'tiles'});
  const control = h('section', {class: 'card'});
  const live = h('section', {class: 'card'});
  const curve = h('section', {class: 'card'});

  root.append(
    h('header', {class: 'bar'}, h('h1', {}, page.title), link),
    error,
    readouts,
    h('h2', {}, '調控'), control,
    h('h2', {}, '即時'), live,
    h('h2', {}, '自動曲線'), curve,
  );
  mountReadouts(readouts, model);
  mountControl(control, model, page);
  mountLive(live, model);
  mountCurve(curve, model);

  model.link.subscribe(state => {
    link.textContent = LINK_TEXT[state] || state;
    link.dataset.state = state;
  });
  model.error.subscribe(message => {
    error.hidden = !message;
    error.textContent = message || '';
  });
  model.start();
  return model;
}
