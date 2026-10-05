import {h} from '../ui/dom.mjs';
import {eventLabel, eventTone, reasonLabel} from './labels.mjs';

const MAX_EVENTS = 25;

/** Recent controller events, newest first; the raw record stays one click away. */
export function mountEventsCard(root, {model}) {
  const last = h('div', {class: 'l'});
  const list = h('div', {class: 'stack'});
  root.append(h('h3', {}, '近期事件'), last, list);
  let sequence = null;

  model.status.subscribe(({value}) => {
    const observability = value?.gimbal?.observability;
    if (!observability || observability.event_sequence === sequence) return;
    sequence = observability.event_sequence;
    const power = observability.last_power_transition;
    last.textContent = power ? `最近電源事件：${eventLabel(power.event)}（${new Date(power.timestamp).toLocaleString()}）` : '尚無電源事件';
    const events = [...(observability.recent_events || [])].reverse().slice(0, MAX_EVENTS);
    list.replaceChildren(...events.map(event => h('div', {class: `event ${eventTone(event.event)}`},
      h('span', {class: 'l'}, new Date(event.timestamp).toLocaleTimeString()),
      h('strong', {}, eventLabel(event.event)),
      h('span', {class: 'l'}, reasonLabel(event.reason)),
      h('details', {}, h('summary', {class: 'l'}, '原始資料'), h('pre', {class: 'raw'}, JSON.stringify(event, null, 2))))));
    if (!events.length) list.textContent = '尚無事件';
  });
}
