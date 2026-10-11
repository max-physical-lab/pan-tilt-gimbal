import {h} from './dom.mjs';

/** Label / big value / small note; `set(value, note)` replaces both texts, `label(text)` the title. */
export function tile(label) {
  const title = h('div', {class: 'l'}, label);
  const value = h('div', {class: 'v'}, '—');
  const note = h('div', {class: 'l'});
  return {
    el: h('div', {class: 'tile'}, title, value, note),
    set(text, sub = '') { value.textContent = text; note.textContent = sub; },
    label(text) { title.textContent = text; },
  };
}
