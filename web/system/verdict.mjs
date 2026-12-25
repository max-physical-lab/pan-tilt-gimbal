/**
 * One verdict for the whole system, built from independent checks. Each check reads one fact, says
 * how bad it is (ok / warn / bad / idle = "not expected to be running") and why, in operator words.
 */
export const TEMP_WARN_C = 70;
export const TEMP_BAD_C = 80;
export const RTT_WARN_MS = 300;
export const CONTROL_STALE_SECONDS = 2.5;
const LOAD_WARN = 3;

const check = (id, label, level, detail) => ({id, label, level, detail});
const PATHS = {cable: '有線', tailnet: 'Tailscale', local: '本機', unknown: '未知路徑'};

function linkCheck(link) {
  if (!link.ok) return check('link', '連線', 'bad', link.error || '連線中斷');
  const label = PATHS[link.path] || PATHS.unknown;
  const detail = link.medianMs == null ? label : `${label} · ${Math.round(link.medianMs)} ms`;
  return check('link', '連線', link.medianMs > RTT_WARN_MS ? 'warn' : 'ok', detail);
}

function controlChecks(gimbal) {
  if (!gimbal) return [check('control', '控制服務', 'bad', '沒有回應')];
  const age = gimbal.status_age_seconds;
  const stale = !(age <= CONTROL_STALE_SECONDS);
  const transport = gimbal.can_transport || {};
  const power = gimbal.motor_power?.enabled === true;
  return [
    check('control', '控制讀回', stale ? 'bad' : 'ok', stale ? `讀回過期 ${Math.round(age)} 秒` : '新鮮'),
    check('power', '馬達電源', power ? 'ok' : 'idle', power ? '開啟' : '關閉'),
    check('can', 'CAN 通道', transport.state === 'degraded' ? 'bad' : transport.state === 'ready' ? 'ok' : 'idle',
      transport.state === 'degraded' ? transport.last_error || '連線異常' : transport.state === 'ready' ? '正常' : '待機'),
  ];
}

function healthChecks(health, tailscale) {
  const age = health?.age_seconds;
  if (!health || !(age <= 10)) return [check('health', 'Pi 健康', 'warn', '資料延遲或無資料')];
  const now = [health.undervoltage_now && '欠壓', health.throttled_now && '降頻'].filter(Boolean);
  const temp = health.temperature_c;
  const level = now.length || temp >= TEMP_BAD_C ? 'bad' : temp >= TEMP_WARN_C || health.load_1m > LOAD_WARN ? 'warn' : 'ok';
  const detail = [`${temp} °C`, `負載 ${health.load_1m}`, ...now].join(' · ');
  return [
    check('health', 'Pi 健康', level, detail),
    check('tailscale', 'Tailscale', tailscale === 'Running' ? 'ok' : 'warn', tailscale || '未知'),
  ];
}

function peripheralChecks(gimbal, display, cooling) {
  const imu = gimbal?.imu;
  const camera = gimbal?.camera || {};
  const fan = name => cooling?.[name];
  const fans = ['motor', 'host'].map(name => [name, fan(name)]);
  const fanLevel = fans.some(([, value]) => value?.failsafe) ? 'warn' : fans.every(([, value]) => value) ? 'ok' : 'warn';
  return [
    check('display', 'Pi 螢幕', display === 'live' ? 'ok' : display === 'waiting' ? 'idle' : 'warn', {live: '即時', stale: '暫時中斷', error: '無畫面', waiting: '等待中'}[display] || '未知'),
    check('imu', 'IMU', imu?.fresh === true ? 'ok' : 'warn', imu?.fresh === true ? '即時' : '資料延遲'),
    check('camera', '鏡頭', camera.enabled ? 'ok' : 'idle', camera.enabled ? '開啟' : ['inactive', 'failed'].includes(camera.state) ? '關閉' : '無法使用'),
    check('fans', '散熱風扇', fanLevel, fans.map(([name, value]) => `${name === 'motor' ? '馬達' : '主機'} ${value ? (value.failsafe ? '保護中' : `${Math.round(value.duty_percent ?? 0)} %`) : '—'}`).join(' · ')),
  ];
}

export function assessSystem({status, link, cooling, display}) {
  const gimbal = status?.gimbal;
  const checks = [
    linkCheck(link),
    ...controlChecks(gimbal),
    ...healthChecks(gimbal?.system_health, gimbal?.system_health?.tailscale_backend),
    ...peripheralChecks(gimbal, display, cooling),
  ];
  const bad = checks.filter(item => item.level === 'bad');
  const warn = checks.filter(item => item.level === 'warn');
  const level = bad.length ? 'bad' : warn.length ? 'warn' : 'ok';
  return {level, headline: {bad: '異常', warn: '注意', ok: '正常'}[level], checks, reasons: [...bad, ...warn].map(item => `${item.label}：${item.detail}`)};
}
