import {h} from '../ui/dom.mjs';
import {duration} from '../ui/format.mjs';

const NAMES = {'gimbal-control-runtime': '控制服務', 'imu-observer': 'IMU 觀測', 'tailnet-panel': '操作面板', 'fan-control': '風扇控制'};

/** Which build each service is actually running (id of the loaded release, pid, how long up). */
export function mountReleasesCard(root, {model}) {
  const rows = h('div', {class: 'stack'});
  root.append(h('h3', {}, '服務與版本'), rows);
  const render = () => {
    const status = model.status.get().value?.gimbal;
    const {panel, fan} = model.releases.get().value || {};
    const list = [status?.runtime_release, status?.imu?.runtime_release, panel, fan].filter(Boolean);
    rows.replaceChildren(...list.map(release => {
      const started = Date.parse(release.process_started_at);
      return h('div', {class: 'release'},
        h('strong', {}, NAMES[release.component] || release.component),
        h('code', {title: release.release_id}, release.release_id.slice(0, 10)),
        h('span', {class: 'l'}, `PID ${release.process_id}${Number.isNaN(started) ? '' : ` · 已運行 ${duration((Date.now() - started) / 1000)}`}`));
    }));
    if (!list.length) rows.textContent = '尚無版本資料';
  };
  model.status.subscribe(render);
  model.releases.subscribe(render);
}
