import {h} from '../ui/dom.mjs';
import {mountDisplayCard} from './display-card.mjs';
import {mountEventsCard} from './events-card.mjs';
import {mountHealthCard} from './health-card.mjs';
import {mountLinkCard} from './link-card.mjs';
import {createSystemModel} from './model.mjs';
import {mountPowerCard} from './power-card.mjs';
import {mountReleasesCard} from './releases-card.mjs';

const DOT = {ok: 'open', warn: 'stale', bad: 'bad', idle: 'idle'};

/** Global view: one verdict on top, the checks behind it, then the evidence cards. */
export function mountSystemPage(root) {
  const model = createSystemModel();
  const pill = h('span', {class: 'pill'});
  const reasons = h('ul', {class: 'reasons'});
  const checks = h('section', {class: 'tiles checks'});
  const cards = Object.fromEntries(['display', 'link', 'health', 'releases', 'power', 'events'].map(name => [name, h('section', {class: 'card'})]));

  root.append(
    h('header', {class: 'bar'}, h('h1', {}, '系統總覽'), pill), reasons, checks,
    h('div', {class: 'card-grid'}, cards.display, cards.link),
    h('div', {class: 'card-grid'}, cards.health, cards.releases),
    cards.power,
    cards.events,
  );
  mountDisplayCard(cards.display, {model});
  mountLinkCard(cards.link, {model});
  mountHealthCard(cards.health, {model});
  mountReleasesCard(cards.releases, {model});
  mountPowerCard(cards.power, {model});
  mountEventsCard(cards.events, {model});

  model.verdict.subscribe(verdict => {
    if (!verdict) return;
    pill.textContent = verdict.headline;
    pill.dataset.state = DOT[verdict.level];
    reasons.replaceChildren(...verdict.reasons.map(text => h('li', {}, text)));
    checks.replaceChildren(...verdict.checks.map(item => h('div', {class: `tile check ${item.level}`},
      h('div', {class: 'l'}, item.label), h('div', {class: 'v small'}, item.detail))));
  });
  model.start();
  return model;
}
