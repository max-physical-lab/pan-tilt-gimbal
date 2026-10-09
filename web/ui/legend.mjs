import {h} from './dom.mjs';

/**
 * Row of checkboxes that show or hide series. `items`: [{id, label, color, dash?}]. `onChange`
 * receives the set of visible ids; `get()` returns it. All items start visible.
 */
export function legend(items, onChange) {
  const visible = new Set(items.map(item => item.id));
  const boxes = items.map(item => {
    const input = h('input', {type: 'checkbox', checked: true, 'aria-label': item.label});
    input.addEventListener('change', () => {
      if (input.checked) visible.add(item.id);
      else visible.delete(item.id);
      onChange(new Set(visible));
    });
    const swatch = h('i', {class: 'swatch', style: `background:${item.dash ? 'transparent' : item.color};border:2px ${item.dash ? 'dashed' : 'solid'} ${item.color}`});
    return h('label', {class: 'legend-item'}, input, swatch, item.label);
  });
  return {el: h('div', {class: 'legend'}, ...boxes), get: () => new Set(visible)};
}
