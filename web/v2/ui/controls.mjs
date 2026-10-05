import {h} from './dom.mjs';

const HOLD_MS = 1200;

/** Button group; `set(value)` highlights without firing `onSelect`. */
export function segmented(options, onSelect) {
  const buttons = new Map(options.map(({value, label}) => [value, h('button', {type: 'button', onclick: () => onSelect(value)}, label)]));
  const el = h('div', {class: 'seg'}, ...buttons.values());
  return {
    el,
    set(value) {
      for (const [key, button] of buttons) button.classList.toggle('on', key === value);
    },
    setDisabled(disabled) {
      for (const button of buttons.values()) button.disabled = disabled;
    },
  };
}

/**
 * Range input that owns the drag: while the user holds it (and briefly after) server updates
 * are ignored, so the thumb never fights the stream; afterwards `sync` reconciles it.
 */
export function slider({min = 0, max = 100, step = 1, onChange}) {
  const input = h('input', {type: 'range', min, max, step});
  let holdUntil = 0;
  const hold = () => { holdUntil = performance.now() + HOLD_MS; };
  input.addEventListener('input', () => { hold(); onChange(Number(input.value)); });
  input.addEventListener('pointerup', hold);
  return {
    el: input,
    sync(value) {
      if (value != null && performance.now() > holdUntil) input.value = value;
    },
  };
}

export function button(label, onClick, props = {}) {
  return h('button', {type: 'button', onclick: onClick, ...props}, label);
}
