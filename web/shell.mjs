import {h} from './ui/dom.mjs';

const NAV = [
  {href: 'system.html', label: '系統總覽'},
  {href: 'motor.html', label: '馬達控制'},
  {href: 'sensors.html', label: '感測器'},
  {href: 'motor-cooling.html', label: '馬達散熱'},
  {href: 'host-cooling.html', label: '主機散熱器'},
];

/** Shared page chrome: the navigation bar and the content root. */
export function mountShell(current) {
  const nav = h('nav', {class: 'nav'}, NAV.map(({href, label}) => h('a', {href, 'aria-current': href === current ? 'page' : false}, label)));
  const main = h('main');
  document.body.append(nav, main);
  return main;
}
