import {h} from '../ui/dom.mjs';
import {fixed, hertz} from '../ui/format.mjs';
import {tile} from '../ui/tile.mjs';
import {assessCan, createCounterWindow, extractCounters, WINDOW_SECONDS} from './can-health.mjs';

const SOURCE = {poll: '輪詢回覆', auto_return: '馬達主動回傳', late_poll_response: '逾時後晚到回覆', unsolicited: '未配對回覆'};
const LEVEL_TONE = {ok: 'open', warn: 'stale', bad: 'bad', idle: 'idle'};
const ms = value => (value == null ? '—' : `${fixed(value, value < 10 ? 2 : 1)} ms`);
const count = value => (value == null ? '—' : String(value));
const windowed = value => (value == null ? `統計中（需 5 秒）` : String(value));

/** Min / mean / max sample spacing as a bar: the wider the filled span, the less regular the stream. */
function jitterBar(period) {
  const {min, mean, max} = period;
  if (min == null || mean == null || max == null) return h('div', {class: 'jitter off'});
  const scale = max * 1.15 * 1000;
  const at = value => `${Math.min(100, (value * 1000 / scale) * 100)}%`;
  return h('div', {class: 'jitter', title: `最短 ${ms(min * 1000)} · 均值 ${ms(mean * 1000)} · 最長 ${ms(max * 1000)}`},
    h('i', {class: 'span', style: `left:${at(min)};width:${Math.max(1, (max - min) * 1000 / scale * 100)}%`}),
    h('i', {class: 'mean', style: `left:${at(mean)}`}));
}

function axisBlock(axis) {
  if (!axis.present) return h('div', {class: 'tile'}, h('div', {class: 'l'}, axis.name), h('div', {class: 'l'}, '沒有排程讀回'));
  const period = axis.periodMs;
  const loss = axis.lossPercent == null ? windowed(null) : `${axis.timeouts}／${axis.requests}（${fixed(axis.lossPercent, 2)} %）`;
  const auto = axis.autoReturn ? `馬達主動回傳 ${axis.autoReturn.ms} ms${axis.autoReturn.uncertain ? '（設定狀態不確定）' : ' 已確認'}` : '主動回傳未確認';
  return h('div', {class: 'tile'},
    h('div', {class: 'l'}, axis.name),
    h('div', {class: 'v'}, hertz(axis.rateHz)),
    h('div', {class: 'l'}, `最新樣本 ${axis.ageMs == null ? '—' : `${fixed(axis.ageMs, 0)} ms 前`} · 來源 ${SOURCE[axis.source] || '未確認'}`),
    jitterBar({min: period.min, mean: period.mean, max: period.max}),
    h('div', {class: 'l'}, `間隔 ${ms(period.min == null ? null : period.min * 1000)} / ${ms(period.mean == null ? null : period.mean * 1000)} / ${ms(period.max == null ? null : period.max * 1000)}`),
    h('div', {class: 'l'}, `近 ${WINDOW_SECONDS}s 輪詢逾時 ${loss}`),
    h('div', {class: 'l'}, auto));
}

function txTile(tx) {
  const part = tile(tx.label);
  if (!tx.present) part.set('—', '沒有排程讀回');
  else part.set(hertz(tx.rateHz), `寫入 ${ms(tx.writeMs)} · 排隊 ${ms(tx.queueMs)}\n近 ${WINDOW_SECONDS}s 錯誤 ${count(tx.errors)} · 延遲／略過 ${count(tx.late)}`);
  return part.el;
}

function busTile(bus) {
  const part = tile('匯流排接收');
  part.set(bus.framesPerS == null ? '—' : `${fixed(bus.framesPerS, 0)} 幀/s`, `近 ${WINDOW_SECONDS}s 錯誤幀 ${count(bus.errors)}\ninbox 覆寫 ${count(bus.overwrites)}`);
  return part.el;
}

/** CAN + encoder scheduling, reduced to a verdict, per-axis measurement quality and command health. */
export function mountCanPanel(root, {model}) {
  const window = createCounterWindow();
  const pill = h('span', {class: 'pill'});
  const reasons = h('ul', {class: 'reasons'});
  const body = h('div', {class: 'stack'});
  const raw = h('pre', {class: 'raw'});
  root.append(h('div', {class: 'row spread'}, h('h3', {}, 'CAN 與 Encoder 排程'), pill), reasons, body, h('details', {}, h('summary', {class: 'l'}, '原始累計計數（自服務啟動）'), raw));
  let lastReceived = null;

  model.snapshot.subscribe(snapshot => {
    if (snapshot.available && snapshot.receivedAtMs !== lastReceived) {
      lastReceived = snapshot.receivedAtMs;
      if (snapshot.encoder) window.push(snapshot.receivedAtMs / 1000, extractCounters(snapshot.encoder));
    }
    const view = assessCan({feedback: snapshot.encoder, window, snapshot});
    pill.textContent = view.headline;
    pill.dataset.state = LEVEL_TONE[view.level];
    reasons.replaceChildren(...view.reasons.map(text => h('li', {}, text)));
    body.replaceChildren(
      ...(view.axes.length ? [h('div', {class: 'tiles'}, view.axes.map(axisBlock))] : []),
      ...(view.bus ? [h('div', {class: 'tiles three'}, ...view.tx.map(txTile), busTile(view.bus))] : []),
    );
    raw.textContent = snapshot.encoder ? Object.entries(extractCounters(snapshot.encoder)).map(([key, value]) => `${key.padEnd(16)} ${value}`).join('\n') : '無資料';
  });
}
