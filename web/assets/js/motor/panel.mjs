import {createSpeedController} from "./speed-control.mjs";
import {
  axisGearReductionRatio, commandSpeedLabel as formatCommandSpeedLabel,
  commandTransmissionLabel, encoderMotionLabel, finiteNumber,
  motorDegreesToPlatformDegrees, observeEncoderMotion, rpmToSlider, verificationLabel,
} from "./model.mjs";

const MOTION_STATE_LABELS = Object.freeze({
  speed: "速度控制模式",
  ready: "參考點已建立，可規劃移動",
  moving: "平滑路徑執行中",
  stopping: "正在平滑減速",
  settling: "等待 Encoder 到位回讀",
  settled: "已到位並由 Encoder 確認",
});

const NO_CONNECTION_FIELDS = Object.freeze([
  "can", "speed", "angular", "absolute", "carry", "cumulative", "raw", "zero",
  "angle-error", "motion-health", "motion-evidence",
]);

/** Owns the gimbal axes' presentation and browser control bindings. */
export function mountMotorPanel({
  documentRef = document,
  windowRef = window,
  call,
  apiClient,
  runAction,
  isBusy = () => false,
  show = () => {},
}) {
  const encoderMotionHistory = new Map();
  const latestAxisStatus = new Map();
  const latestMotionStatus = new Map();
  const positionUiMode = new Map();
  const fmt = (value, digits = 3) => value == null ? "—" : Number(value).toFixed(digits);
  const axisCard = id => documentRef.querySelector(`.axis[data-axis="${id}"]`);
  const commandSpeedLabel = (command, axisOrId) =>
    formatCommandSpeedLabel(command, axisOrId, latestAxisStatus, value => fmt(value, 0));

  function updateMotionEvidence(id, axis, motorPowerOn, motionHealth, lease, statusAgeSeconds) {
    const field = axisCard(id)?.querySelector('[data-field="motion-evidence"]');
    if (!field) return;
    const commandActive = lease?.active === true;
    const localState = speedController.stateFor(id);
    const localCommandRecent = Boolean(localState?.lastCommandAt
      && Date.now() - localState.lastCommandAt <= 5000
      && (localState.commandSequence == null || motionHealth.command_sequence == null
        || Number(motionHealth.command_sequence) <= Number(localState.commandSequence)));
    const requestedRpm = localCommandRecent
      ? finiteNumber(localState.desired)
      : commandActive ? finiteNumber(motionHealth.last_requested_speed_rpm) : 0;
    const observation = observeEncoderMotion(
      axis, motorPowerOn, statusAgeSeconds,
      commandActive && finiteNumber(motionHealth.last_requested_speed_rpm) !== 0,
      encoderMotionHistory,
    );
    const command = requestedRpm == null ? "—" : `${requestedRpm} RPM`;
    const driverSpeed = axis.online && finiteNumber(axis.speed_rpm) != null
      ? `${axis.speed_rpm} RPM` : "無讀值";
    field.textContent = `最近命令 ${command}／CAN ${commandTransmissionLabel(motionHealth, commandActive, localState, localCommandRecent)}／驅動器 ${driverSpeed}／Encoder ${encoderMotionLabel(observation)}`;
  }

  function updateMotionTiming(id, motionHealth = {}) {
    const field = axisCard(id)?.querySelector('[data-field="motion-timing"]');
    if (!field) return;
    const state = speedController.stateFor(id);
    const summary = motionHealth.command_timing || {};
    const latest = state?.lastCommandTiming || {};
    const ms = value => value == null ? "—" : `${Math.round(Number(value))}ms`;
    if (!state?.lastCommandTiming && !summary.recent_sample_count) {
      field.textContent = "控制延遲：等待速度命令";
      return;
    }
    const queue = latest.bus_lock_wait_ms ?? summary.last_bus_lock_wait_ms;
    const write = latest.can_write_ms ?? summary.last_can_write_ms;
    const readback = latest.speed_readback_ms ?? summary.last_speed_readback_ms;
    const worst = summary.recent_max_total_ms ?? latest.total_ms;
    field.textContent = `網頁往返 ${ms(state?.lastClientRttMs)}／Pi等CAN ${ms(queue)}／CAN送令 ${ms(write)}／轉速讀取 ${ms(readback)}／最近最慢 ${ms(worst)}`;
  }

  const speedController = createSpeedController({
    documentRef, windowRef, call, apiClient, axisCard, commandSpeedLabel,
    updateMotionTiming, show,
  });

  function renderAxis(axis, motorPowerOn, motionHealth = {}, lease = {}, statusAgeSeconds = null, motionAxis = {}) {
    const id = Number(axis.node_id);
    const card = axisCard(id);
    if (!card) return;
    latestAxisStatus.set(id, axis);
    const hasPositionReference = motionAxis.reference_captured === true;
    latestMotionStatus.set(id, motionAxis);
    const positionState = String(motionAxis.state || (hasPositionReference ? "ready" : "speed"));
    const positionMode = hasPositionReference || positionUiMode.get(id) === "position";
    if (hasPositionReference) positionUiMode.set(id, "position");
    const modeSelect = card.querySelector("[data-control-mode]");
    modeSelect.value = positionMode ? "position" : "speed";
    card.querySelector(".speed-control").hidden = positionMode;
    card.querySelector("[data-position-controls]").hidden = !positionMode;
    const configuredRange = motionAxis.position_range_degrees || {};
    const rangeMin = card.querySelector("[data-range-min]");
    const rangeMax = card.querySelector("[data-range-max]");
    if (hasPositionReference) {
      if (Number.isFinite(Number(configuredRange.minimum)) && documentRef.activeElement !== rangeMin) rangeMin.value = configuredRange.minimum;
      if (Number.isFinite(Number(configuredRange.maximum)) && documentRef.activeElement !== rangeMax) rangeMax.value = configuredRange.maximum;
    }
    const positionTarget = card.querySelector("[data-position-target]");
    const minimum = Number(rangeMin.value);
    const maximum = Number(rangeMax.value);
    if (Number.isFinite(minimum) && Number.isFinite(maximum) && minimum < maximum) {
      positionTarget.min = String(minimum);
      positionTarget.max = String(maximum);
      const selectedTarget = Math.max(minimum, Math.min(maximum, Number(positionTarget.value)));
      if (documentRef.activeElement !== positionTarget) positionTarget.value = String(selectedTarget);
      card.querySelector("[data-position-target-label]").textContent = `${Number(positionTarget.value).toFixed(1)}°`;
    }
    const trackingError = finiteNumber(motionAxis.tracking_error_degrees);
    const measuredRate = finiteNumber(motionAxis.measured_update_rate_hz);
    const stateDescription = positionState === "fault"
      ? `控制故障：${motionAxis.write_error || "請檢查 CAN 與馬達狀態"}`
      : MOTION_STATE_LABELS[positionState] || positionState;
    card.querySelector("[data-position-status]").textContent = hasPositionReference
      ? `${stateDescription}${trackingError == null ? "" : `／位置誤差 ${fmt(trackingError, 3)}°`}${measuredRate == null ? "" : `／F5 ${fmt(measuredRate, 1)} Hz`}`
      : "範圍以擷取當下 Encoder 位置為 0°；尚未歸零或尋找原點。";

    const gearRatio = axisGearReductionRatio(axis);
    card.querySelector('[data-field="target-label"]').textContent = gearRatio == null
      ? "馬達目標轉速" : "平台目標角速度";
    updateMotionEvidence(id, axis, motorPowerOn, motionHealth, lease, statusAgeSeconds);
    const pendingSpeed = speedController.stateFor(id);
    if (pendingSpeed && (!motorPowerOn || !axis.can_enabled)) {
      pendingSpeed.desired = 0;
      speedController.stopHeartbeat(id);
    }

    const state = card.querySelector(".state");
    if (!axis.online) {
      const loading = axis.error === "status refresh in progress";
      state.innerHTML = loading ? "<span>讀取中…</span>" : '<span class="bad">離線</span>';
      card.querySelector('[data-field="can"]').textContent = axis.can_enabled == null ? "—" : (axis.can_enabled ? "鎖定" : "放鬆");
      const healthField = card.querySelector('[data-field="motion-health"]');
      const failureStreak = Number(motionHealth.verification_failure_streak || 0);
      healthField.textContent = `驅動器轉速回報：${loading ? "更新中" : "軸離線"}${failureStreak ? `／連續讀取失敗 ${failureStreak} 次` : ""}`;
      healthField.classList.toggle("degraded", motionHealth.verification_state === "unverified");
      updateMotionTiming(id, motionHealth);
      for (const field of ["speed", "absolute", "carry", "raw", "angle-error"]) {
        card.querySelector(`[data-field="${field}"]`).textContent = "—";
      }
      for (const field of ["angular", "cumulative", "zero"]) {
        card.querySelector(`[data-field="${field}"]`).textContent = gearRatio == null ? "未校正" : "—";
      }
      card.querySelector('[data-field="target"]').textContent = commandSpeedLabel(0, axis);
      card.querySelector("[data-speed]").value = 0;
      for (const selector of ["[data-speed]", "[data-enable]", "[data-disable]", "[data-stop]", "[data-zero]",
        "[data-control-mode]", "[data-position-capture]", "[data-position-target]", "[data-position-move]", "[data-position-release]"]) {
        card.querySelector(selector).disabled = true;
      }
      return;
    }

    state.innerHTML = '<span class="ok">在線</span>';
    card.querySelector('[data-field="can"]').textContent = axis.can_enabled ? "鎖定" : "放鬆";
    const healthField = card.querySelector('[data-field="motion-health"]');
    const verification = motionHealth.verification_state || "idle";
    const verificationAge = motionHealth.last_verified_age_seconds == null ? "—" : `${motionHealth.last_verified_age_seconds}s前`;
    const verificationFailures = Number(motionHealth.verification_failure_streak || 0);
    healthField.textContent = `驅動器轉速回報：${verificationLabel(verification)}／最近 ${motionHealth.last_verified_speed_rpm ?? "—"} RPM／${verificationAge}${verificationFailures ? `／連續失敗 ${verificationFailures} 次` : ""}`;
    healthField.classList.toggle("degraded", verification === "unverified");
    updateMotionTiming(id, motionHealth);

    const driverSpeedRpm = finiteNumber(axis.speed_rpm);
    card.querySelector('[data-field="speed"]').textContent = driverSpeedRpm == null ? "—" : `${driverSpeedRpm} RPM`;
    const browserObservation = observeEncoderMotion(axis, motorPowerOn, statusAgeSeconds, false, encoderMotionHistory);
    const serverAngular = axis.encoder_velocity_state === "valid"
      ? finiteNumber(axis.encoder_platform_angular_velocity_degrees_per_second) : null;
    const encoderAngular = serverAngular ?? (browserObservation.spanMs >= 1000 ? browserObservation.rate : null);
    card.querySelector('[data-field="angular"]').textContent = gearRatio == null
      ? "未校正" : encoderAngular == null
        ? (browserObservation.state === "warming" ? "觀測中…" : "—")
        : `${fmt(encoderAngular)}°/s`;
    card.querySelector('[data-field="absolute"]').textContent = `${axis.encoder_absolute_value} / ${axis.encoder_absolute_max}`;
    card.querySelector('[data-field="carry"]').textContent = `${axis.encoder_turn_carry}`;
    const motorAngle = finiteNumber(axis.encoder_cumulative_degrees);
    const platformAngle = finiteNumber(axis.platform_angle_degrees) ?? motorDegreesToPlatformDegrees(axis, motorAngle);
    card.querySelector('[data-field="cumulative"]').textContent = gearRatio == null ? "未校正" : `${fmt(platformAngle)}°`;
    card.querySelector('[data-field="raw"]').textContent = `${axis.raw_encoder_counts} counts`;
    const motorZero = finiteNumber(axis.zero_relative_degrees);
    const platformZero = finiteNumber(axis.platform_zero_relative_degrees) ?? motorDegreesToPlatformDegrees(axis, motorZero);
    card.querySelector('[data-field="zero"]').textContent = gearRatio == null ? "未校正" : `${fmt(platformZero)}°`;
    card.querySelector('[data-field="angle-error"]').textContent = `${fmt(axis.angle_error_degrees)}°`;

    const speed = card.querySelector("[data-speed]");
    const localState = speedController.stateFor(id);
    const localCommandRecent = Boolean(localState?.lastCommandAt
      && Date.now() - localState.lastCommandAt <= 5000
      && (localState.commandSequence == null || motionHealth.command_sequence == null
        || Number(motionHealth.command_sequence) <= Number(localState.commandSequence)));
    const commandRpm = localCommandRecent
      ? finiteNumber(localState.desired) ?? 0
      : lease.active === true ? finiteNumber(motionHealth.last_requested_speed_rpm) ?? 0 : 0;
    if (documentRef.activeElement !== speed) speed.value = rpmToSlider(commandRpm);
    card.querySelector('[data-field="target"]').textContent = commandSpeedLabel(commandRpm, axis);
    const busy = isBusy();
    speed.disabled = positionMode || busy || !motorPowerOn || !axis.can_enabled;
    for (const selector of ["[data-enable]", "[data-disable]", "[data-stop]"]) {
      card.querySelector(selector).disabled = busy || !motorPowerOn;
    }
    card.querySelector('[data-zero]').disabled = busy || !motorPowerOn || hasPositionReference;
    modeSelect.disabled = busy;
    rangeMin.disabled = busy || hasPositionReference;
    rangeMax.disabled = busy || hasPositionReference;
    const positionReady = ["ready", "settled"].includes(positionState);
    card.querySelector('[data-position-capture]').disabled = busy || !motorPowerOn || !axis.can_enabled || hasPositionReference;
    positionTarget.disabled = busy || !motorPowerOn || !axis.can_enabled || !hasPositionReference || !positionReady;
    card.querySelector('[data-position-move]').disabled = positionTarget.disabled;
    card.querySelector('[data-position-release]').disabled = busy || !hasPositionReference || !positionReady;
    card.querySelector('[data-enable]').disabled ||= hasPositionReference;
    card.querySelector('[data-disable]').disabled ||= hasPositionReference;
  }

  function renderUnavailable() {
    latestAxisStatus.clear();
    latestMotionStatus.clear();
    encoderMotionHistory.clear();
    documentRef.querySelectorAll(".axis").forEach(card => {
      card.querySelector(".state").innerHTML = '<span class="bad">無法連線</span>';
      for (const field of NO_CONNECTION_FIELDS) card.querySelector(`[data-field="${field}"]`).textContent = "—";
      card.querySelector('[data-field="target-label"]').textContent = "目標速度";
      card.querySelector('[data-field="target"]').textContent = "—";
      for (const selector of ["[data-speed]", "[data-enable]", "[data-disable]", "[data-stop]", "[data-zero]",
        "[data-control-mode]", "[data-position-capture]", "[data-position-target]", "[data-position-move]", "[data-position-release]"]) {
        card.querySelector(selector).disabled = true;
      }
    });
    documentRef.querySelectorAll("[data-motor-power]").forEach(button => { button.disabled = true; });
  }

  function render(gimbal) {
    const motorPowerOn = Boolean(gimbal.motor_power && gimbal.motor_power.enabled);
    const motionHealth = gimbal.safety?.motion_health || {};
    const leases = gimbal.safety?.axes || {};
    const motionAxes = gimbal.motion_control?.axes || {};
    (gimbal.axes || []).forEach(axis => renderAxis(
      axis, motorPowerOn, motionHealth[String(axis.node_id)] || {},
      leases[String(axis.node_id)] || {}, gimbal.status_age_seconds,
      motionAxes[String(axis.node_id)] || {},
    ));
    documentRef.querySelectorAll("[data-motor-power]").forEach(button => { button.disabled = isBusy(); });
  }

  function bindAxis(card) {
    const id = Number(card.dataset.axis);
    const speedControl = card.querySelector("[data-speed]");
    const modeSelect = card.querySelector("[data-control-mode]");
    const positionControls = card.querySelector("[data-position-controls]");
    const positionTarget = card.querySelector("[data-position-target]");
    const fullF5Range = card.querySelector("[data-full-f5-range]");
    const rangeMin = card.querySelector("[data-range-min]");
    const rangeMax = card.querySelector("[data-range-max]");
    if (fullF5Range) {
      rangeMin.disabled = fullF5Range.checked;
      rangeMax.disabled = fullF5Range.checked;
      fullF5Range.addEventListener("change", () => {
        rangeMin.disabled = fullF5Range.checked;
        rangeMax.disabled = fullF5Range.checked;
      });
    }
    modeSelect.addEventListener("change", () => {
      const hasReference = latestMotionStatus.get(id)?.reference_captured === true;
      if (modeSelect.value === "speed" && hasReference) {
        modeSelect.value = "position";
        show("完成目前路徑並按「回到速度控制」後，才能切換控制模式。");
        return;
      }
      positionUiMode.set(id, modeSelect.value);
      card.querySelector(".speed-control").hidden = modeSelect.value === "position";
      positionControls.hidden = modeSelect.value !== "position";
    });
    for (const input of [rangeMin, rangeMax]) {
      input.addEventListener("input", () => {
        if (fullF5Range?.checked) return;
        const minimum = Number(rangeMin.value);
        const maximum = Number(rangeMax.value);
        if (!Number.isFinite(minimum) || !Number.isFinite(maximum) || minimum >= maximum) return;
        positionTarget.min = String(minimum);
        positionTarget.max = String(maximum);
        const value = Math.max(minimum, Math.min(maximum, Number(positionTarget.value)));
        positionTarget.value = String(value);
        card.querySelector("[data-position-target-label]").textContent = `${value.toFixed(1)}°`;
      });
    }
    positionTarget.addEventListener("input", () => {
      const value = Number(positionTarget.value);
      if (Number.isFinite(value)) card.querySelector("[data-position-target-label]").textContent = `${value.toFixed(1)}°`;
    });
    card.querySelector("[data-position-capture]").addEventListener("click", () => runAction(async () => {
      const minimum = Number(rangeMin.value);
      const maximum = Number(rangeMax.value);
      const useFullF5Range = fullF5Range?.checked === true;
      if (!useFullF5Range && (!Number.isFinite(minimum) || !Number.isFinite(maximum) || minimum >= maximum)) {
        throw new Error("請設定有效的最小與最大角度。");
      }
      await call("/api/motion/position/reference", {
        method: "POST",
        body: JSON.stringify({node_id: id, minimum_angle_deg: useFullF5Range ? null : minimum,
          maximum_angle_deg: useFullF5Range ? null : maximum}),
      });
      positionUiMode.set(id, "position");
      const localSpeed = speedController.stateFor(id);
      if (localSpeed) {
        localSpeed.desired = 0;
        localSpeed.leaseGeneration = null;
        speedController.stopHeartbeat(id);
      }
    }, "已擷取位置參考點"));
    card.querySelector("[data-position-move]").addEventListener("click", () => runAction(() => call(
      "/api/motion/position/target",
      {method: "POST", body: JSON.stringify({node_id: id, target_degrees: Number(positionTarget.value)})},
    ), "平滑路徑已送至 Pi 執行"));
    card.querySelector("[data-position-release]").addEventListener("click", () => runAction(async () => {
      await call("/api/motion/position/release", {method: "POST", body: JSON.stringify({node_id: id})});
      positionUiMode.set(id, "speed");
    }, "已回到速度控制模式"));
    speedController.bindControl(card, id);
    card.querySelector("[data-stop]").addEventListener("click", () => {
      if (latestMotionStatus.get(id)?.reference_captured === true) {
        runAction(() => call("/api/motion/position/stop", {
          method: "POST", body: JSON.stringify({node_id: id}),
        }), "已要求平滑停止");
        return;
      }
      speedControl.value = 0;
      speedController.send(id, 0);
    });
    card.querySelector("[data-zero]").addEventListener("click", () => runAction(() => call(
      "/api/motor/zero", {method: "POST", body: JSON.stringify({node_id: id})},
    ), "已歸零"));
    card.querySelector("[data-enable]").addEventListener("click", () => runAction(() => call(
      "/api/motor/enable", {method: "POST", body: JSON.stringify({node_id: id, enabled: true})},
    ), "已鎖定"));
    card.querySelector("[data-disable]").addEventListener("click", () => runAction(() => call(
      "/api/motor/enable", {method: "POST", body: JSON.stringify({node_id: id, enabled: false})},
    ), "已放鬆"));
  }

  documentRef.querySelectorAll(".axis").forEach(bindAxis);
  documentRef.querySelectorAll("[data-motor-power]").forEach(button => button.addEventListener("click", () => {
    const enabled = button.dataset.motorPower === "true";
    if (!enabled && !windowRef.confirm("確定要關閉馬達電源嗎？")) return;
    const body = {enabled};
    if (!enabled) body.manual_confirmation = true;
    runAction(() => call("/api/power/motor", {method: "POST", body: JSON.stringify(body)}),
      enabled ? "電源已開啟" : "電源已關閉");
  }));

  return {render, renderUnavailable, speedController};
}
