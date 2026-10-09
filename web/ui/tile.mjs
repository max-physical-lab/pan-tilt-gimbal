import {h} from './dom.mjs';

/** Label / big value / small note; `set(value, note)` replaces both texts. */
export function tile(label) {
  const value = h('div', {class: 'v'}, '—');
  const note = h('div', {class: 'l'});
  return {
    el: h('div', {class: 'tile'}, h('div', {class: 'l'}, label), value, note),
    set(text, sub = '') { value.textContent = text; note.textContent = sub; },
  };
}
