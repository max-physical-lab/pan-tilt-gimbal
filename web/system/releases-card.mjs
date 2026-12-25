import {h} from '../ui/dom.mjs';
import {duration} from '../ui/format.mjs';

/** Which commit each service is actually running, its pid and how long it is up. */
export function mountReleasesCard(root, {model}) {
  const rows = h('div', {class: 'stack'});
  root.append(h('h3', {}, '服務與版本'), rows);
  const render = () => {
    const status = model.status.get().value?.gimbal;
    const {panel, fan} = model.releases.get().value || {};
    const list = [['控制服務', status?.runtime_release], ['IMU 觀測', status?.imu?.runtime_release], ['操作面板', panel], ['風扇控制', fan]].filter(([, release]) => release);
    rows.replaceChildren(...list.map(([name, release]) => {
      const started = Date.parse(release.process_started_at);
      return h('div', {class: 'release'},
        h('strong', {}, name),
        h('code', {title: release.commit}, (release.commit ?? '未知').slice(0, 10)),
        h('span', {class: 'l'}, `PID ${release.process_id}${Number.isNaN(started) ? '' : ` · 已運行 ${duration((Date.now() - started) / 1000)}`}`));
    }));
    if (!list.length) rows.textContent = '尚無版本資料';
  };
  model.status.subscribe(render);
  model.releases.subscribe(render);
}
