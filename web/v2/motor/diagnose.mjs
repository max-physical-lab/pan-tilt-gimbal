/**
 * Plain-language findings for "why can't I control the motors", ordered by what to fix first.
 * Each rule reads one fact from the snapshot; none of them guesses beyond what the backend said.
 */
const READINESS_REASON = {
  waiting_for_servo42d_boot_and_can_response: '等待驅動器開機並回應 CAN',
  motor_power_gpio17_is_off: '馬達電源關閉',
};
const POWER_MEANING = {
  gpio_high_can_silent: '馬達電源已通（GPIO17 為高），但沒有任何驅動器回應 CAN：先量 LR7843 的 +/LOAD 輸出與 CAN 接線，再確認驅動器已開機。',
};
const WEDGED = /service is closing/;

export function readinessReason(snapshot) {
  const reason = snapshot.readiness?.reason;
  return READINESS_REASON[reason] || reason || '';
}

export function diagnose(snapshot) {
  if (!snapshot.available) return ['控制服務沒有回應；檢查 Lyra 上的 pan-tilt-gimbal-api。'];
  const findings = [];
  const evidence = snapshot.readiness?.power_evidence;
  if (!snapshot.fresh) {
    findings.push(`讀回已過期 ${snapshot.ageSeconds == null ? '' : `${Math.round(snapshot.ageSeconds)} 秒`}：後端的狀態更新沒有完成，頁面不顯示過期的數值。`);
  }
  if (snapshot.powerOn && POWER_MEANING[evidence?.state]) findings.push(POWER_MEANING[evidence.state]);
  if (WEDGED.test(snapshot.transport?.last_error || '')) {
    findings.push('Encoder 回饋服務卡在關閉狀態（通電後第一次 CAN 逾時留下的），這不會自己恢復：先關閉馬達電源，再重啟 pan-tilt-gimbal-api，之後等驅動器開機完成再通電。');
  } else if (snapshot.transport?.state === 'degraded') {
    findings.push(`CAN 通道異常：${snapshot.transport.last_error || '原因未回報'}`);
  }
  return findings;
}
