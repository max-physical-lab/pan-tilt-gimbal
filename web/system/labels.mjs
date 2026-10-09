/** Operator wording for controller events; unknown names stay generic instead of leaking raw ids. */
const EVENTS = {
  service_started: '控制服務啟動', can_transport_ready: '馬達連線恢復', can_transport_degraded: '馬達連線異常',
  can_transport_not_required: '等待馬達電源', speed_command_unverified: '驅動器轉速未回報',
  speed_command_recovered: '驅動器轉速回報恢復', speed_command_blocked: '速度命令已阻擋',
  motion_safety_stop_confirmed: '驅動器回報 0 RPM', motion_safety_stop_unconfirmed: '停止後轉速未回報',
  speed_lease_expired: '速度命令逾時', status_watchdog_deferred: '狀態檢查延後',
  startup_motion_state_unconfirmed: '啟動狀態未確認', motor_power_observation_failed: '電源狀態讀取失敗',
  motor_power_on: '馬達電源已開啟', motor_power_off: '馬達電源已關閉', motor_power_cut: '馬達電源已關閉',
  motor_power_change_failed: '馬達電源切換失敗', motor_power_cut_failed: '馬達電源關閉失敗',
  motor_power_off_rejected: '電源關閉要求已拒絕', can_disable_outcome_unknown: '馬達鎖定狀態未確認',
  encoder_auto_return_reconcile_unconfirmed: 'Encoder 自動回傳設定未確認',
};
const REASONS = {
  api_process_started: '服務開始提供控制', axis_response_observed: '收到馬達回應',
  no_confirmed_axis_response: '沒有收到可確認的馬達回應', motor_power_off: '馬達電源目前關閉',
  explicit_motor_power_command: '使用者操作', explicit_manual_power_cut: '使用者操作',
  manual_confirmation_required_power_unchanged: '缺少關閉確認，電源未改變', speed_readback_restored: '轉速回報恢復',
  browser_or_api_heartbeat_missing: '瀏覽器或控制服務沒有續租',
  status_missed_but_motion_readback_not_stale: '運動回讀仍然新鮮', can_status_unknown_after_sync_readback: '馬達狀態無法確認',
  polling_remains_inhibited_until_disable_ack: '收到停用回覆前不輪詢 Encoder', speed_command_write_failed: '速度命令寫入失敗',
};
const BAD_EVENTS = new Set(['can_transport_degraded', 'motion_safety_stop_unconfirmed', 'motor_power_change_failed', 'motor_power_cut_failed', 'can_disable_outcome_unknown', 'speed_command_unverified']);

export const eventLabel = name => EVENTS[name] || '系統事件';
export const eventTone = name => (BAD_EVENTS.has(name) ? 'bad' : name === 'motor_power_on' ? 'on' : name?.startsWith('motor_power') ? 'cut' : 'plain');
export function reasonLabel(reason) {
  if (REASONS[reason]) return REASONS[reason];
  if (String(reason || '').startsWith('speed_')) return '速度命令回讀失敗';
  if (String(reason || '').endsWith('_stop_verified')) return '驅動器回報 0 RPM';
  return '詳細原因見原始資料';
}
