/** One place for every number the pages print; a missing value is always an em dash. */
const missing = value => value == null || Number.isNaN(value);
export const fixed = (value, digits = 1, unit = '') => (missing(value) ? '—' : `${Number(value).toFixed(digits)}${unit}`);
export const celsius = value => fixed(value, 1, ' °C');
export const percent = (value, digits = 1) => fixed(value, digits, ' %');
export const hertz = value => (missing(value) ? '—' : value >= 1000 ? fixed(value / 1000, 1, ' kHz') : fixed(value, value < 100 ? 1 : 0, ' Hz'));
export const rpm = value => (missing(value) ? '—' : `${Math.round(value).toLocaleString('en-US')} rpm`);
export const MODE_LABEL = {auto: '自動', manual: '手動', full: '全速', stop: '停止'};
export const duration = seconds => {
  if (missing(seconds)) return '—';
  const total = Math.max(0, Math.round(Number(seconds)));
  const days = Math.floor(total / 86400);
  const hours = Math.floor((total % 86400) / 3600);
  const minutes = Math.floor((total % 3600) / 60);
  return days ? `${days} 天 ${hours} 小時` : hours ? `${hours} 小時 ${minutes} 分` : `${minutes} 分 ${total % 60} 秒`;
};
export const ago = seconds => (missing(seconds) ? '—' : Number(seconds) < 2 ? '剛剛' : `${Math.round(Number(seconds))} 秒前`);
export const probeLabel = id => `探針 ${String(id).slice(-4)}`;
