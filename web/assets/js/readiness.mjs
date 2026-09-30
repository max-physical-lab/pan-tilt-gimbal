const FRESH_SECONDS = 2.5;

/** Derive a compact, read-only operator state from the latest gimbal snapshot. */
export function evaluateReadiness(payload) {
  const gimbal = payload?.gimbal;
  if (payload?.status !== "ok" || !gimbal) return {state: "not-ready", label: "未就緒", reason: "雲台狀態無法讀取"};
  const age = gimbal.status_age_seconds;
  if (!Number.isFinite(age) || age > FRESH_SECONDS) return {state: "limited", label: "受限", reason: "狀態資料延遲"};
  const control = gimbal.readiness?.state;
  const can = gimbal.can_transport?.state;
  if (!["ready", "partial"].includes(control) || !["ready", "not_required"].includes(can)) {
    return {state: "not-ready", label: "未就緒", reason: can === "recovering" ? "馬達連線恢復中" : "馬達控制尚未就緒"};
  }
  if (gimbal.motor_power?.enabled !== true) return {state: "limited", label: "受限", reason: "馬達電源關閉"};
  const axes = Array.isArray(gimbal.axes) ? gimbal.axes : [];
  if (!axes.length) return {state: "not-ready", label: "未就緒", reason: "尚未收到馬達狀態"};
  const offline = axes.filter(axis => axis.online !== true);
  if (offline.length === axes.length) return {state: "not-ready", label: "未就緒", reason: "水平與垂直馬達皆離線"};
  if (offline.length) return {state: "limited", label: "受限", reason: offline.map(axis => axis.node_id === 1 ? "水平馬達離線" : "垂直馬達離線").join("、")};
  return {state: "ready", label: "可控", reason: "水平與垂直馬達皆在線"};
}

export function renderReadiness(documentRef, payload) {
  const result = evaluateReadiness(payload);
  const state = documentRef.querySelector("#operation-state");
  const reason = documentRef.querySelector("#operation-reason");
  if (state) {
    state.textContent = result.label;
    state.dataset.state = result.state;
  }
  if (reason) reason.textContent = result.reason;
  return result;
}
