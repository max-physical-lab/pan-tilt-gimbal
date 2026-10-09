from pathlib import Path
import re


PANEL = Path(__file__).parents[1] / "web" / "gimbal_panel.html"


def _panel() -> str:
    return PANEL.read_text(encoding="utf-8")


def _operator_shell(html: str) -> str:
    return html.split('<main id="diagnostics-page"', 1)[0]


def test_panel_loads_presentation_from_a_separate_stylesheet() -> None:
    html = _panel()

    assert '<link rel="stylesheet" href="/gimbal_panel.css">' in html
    assert "<style>" not in html


def test_panel_delegates_http_transport_and_retry_identity_to_api_client() -> None:
    html = _panel()

    assert "import {createGimbalControlApiClient} from '/gimbal_control_api_client.mjs';" in html
    assert "const apiClient = createGimbalControlApiClient();" in html
    assert "const call = (...args) => apiClient.call(...args);" in html
    assert "const setControlOwnerFromStatus = data => apiClient.observeStatus(data);" in html
    assert "fetch(" not in html
    client = (PANEL.parent / "gimbal_control_api_client.mjs").read_text(encoding="utf-8")
    assert "pendingMutationKeys" in client
    assert "retry_requires_new_key" in client
    assert "Idempotency-Key" in client


def test_panel_delegates_telemetry_state_and_persistence_to_data_module() -> None:
    html = _panel()

    assert "import {TelemetryHistoryStore} from '/gimbal_telemetry_history.mjs';" in html
    assert "const telemetryHistoryStore = new TelemetryHistoryStore();" in html
    assert "telemetryHistoryStore.appendSystemSample(health)" in html
    assert "telemetryHistoryStore.ingestImu(payload)" in html
    assert "function renderTelemetryPanel(panel, samples, referenceTime)" in html
    assert "function renderTelemetryHistory()" in html
    assert "indexedDB.open(" not in html
    assert "localStorage.setItem('pan-tilt-gimbal.telemetry-history.v1'" not in html
    module = (PANEL.parent / "gimbal_telemetry_history.mjs").read_text(encoding="utf-8")
    assert "document." not in module
    assert "indexedDB.open(IMU_HISTORY_DATABASE, IMU_HISTORY_DATABASE_VERSION)" in module


def test_operator_shell_answers_the_core_questions_without_backend_jargon() -> None:
    html = _panel()
    shell = _operator_shell(html)

    for label in (
        "馬達",
        "連線",
        "控制",
        "資料",
        "平台角速度",
        "平台累計角度",
        "驅動器轉速",
        "目標角速度",
        "累計角度",
        "單圈 Encoder",
        "馬達位置誤差",
        "鏡頭",
    ):
        assert label in shell

    assert "診斷與歷史" in html
    assert 'id="operations-page"' in html
    assert 'id="diagnostics-page"' in html
    assert len(re.findall(r'<button[^>]*role="tab"', html)) == 2

    for leaked_term in (
        "GPIO17",
        "LR7843",
        "CAN 傳輸",
        "readiness",
        "最後手段",
        "物理斷電",
        "非電壓量測",
        "速度命令值",
    ):
        assert leaked_term not in shell


def test_sticky_status_bar_reports_mode_and_both_axis_states() -> None:
    html = _panel()
    css = (PANEL.parent / "gimbal_panel.css").read_text(encoding="utf-8")
    shell = _operator_shell(html)

    assert re.search(
        r'<div class="operator-status-stack">\s*<aside id="control-status-bar"[\s\S]*?</aside>\s*<p id="log"[^>]*hidden></p>\s*<section class="power-panel"[\s\S]*?</section>\s*</div>',
        shell,
    ), "status and power rows must share one sticky stack so wrapping cannot make them overlap"
    assert 'id="control-status-bar"' in shell
    assert ".operator-status-stack { position: sticky; top: 0;" in css
    assert ".power-panel { position: static;" in css
    assert ".control-status-bar { display: flex;" in css
    assert ".camera-panel { margin: 0; }" in css
    assert ".camera-panel { position: sticky;" not in css
    assert 'id="log" class="operator-message" role="status" aria-live="polite" hidden' in html
    assert "log.hidden = false;" in html
    assert "outcomeMessage = error.message || '操作失敗';" in html
    assert "show(outcomeMessage, outcomeTone);" in html
    assert "createAxisStopRequestQueue" in html
    assert "isActionPending: () => actionCyclePending" in html
    assert "waitForAction: waitForActionCycle" in html
    assert "if (queued) show('停止已排入佇列，將在目前操作完成後送出。', 'warning');" in html
    assert "const request = axisStopRequests.request(id);" in html
    assert "request.promise.catch(error => {" in html
    assert "show(error.message || '停止請求失敗，結果未確認。', 'error');" in html
    assert 'id="active-control-mode"' in shell
    assert 'id="pan-control-state"' in shell
    assert 'id="tilt-control-state"' in shell
    assert "function renderControlStatusBar()" in html
    assert "buildAxisControlStatus(latestAxisStatus.get(id), currentStatusAgeSeconds)" in html
    assert "buildControlModeStatus({" in html
    pose = (PANEL.parent / "gimbal_pose_controls.mjs").read_text(encoding="utf-8")
    assert "axis?.error === 'status refresh in progress'" in pose
    assert "return {label: '資料過期', tone: 'off'}" in pose
    assert "transition: modeTransition" in pose
    assert "停止已確認，待擷取參考" in pose
    assert "目標姿態（後端已確認）" in pose
    assert "const controlStatusRefresh = createControlStatusRefreshCoordinator({" in html
    assert html.count("controlStatusRefresh.invalidate();") == 2
    assert "await controlStatusRefresh.refresh();" in html


def test_diagnostics_render_only_owner_reported_can_and_encoder_metrics() -> None:
    html = _panel()
    diagnostics = html.split('<main id="diagnostics-page"', 1)[1]

    for field in (
        'id="can-rx-schedule"',
        'id="can-position-tx-schedule"',
        'id="can-encoder-poll-tx-schedule"',
        'id="can-encoder-axis-1-schedule"',
        'id="can-encoder-axis-2-schedule"',
        "data.gimbal.encoder_feedback",
        "received_frames",
        "transaction_errors",
        "skipped_deadline",
        "measured_rate_hz",
        "mean_period_seconds",
        "minimum_period_seconds",
        "maximum_period_seconds",
        "poll_responses",
        "auto_return_period_ms",
        "latest?.age_seconds",
        "硬體狀態未確認",
        "收到 ${number(metrics.auto_return_period_ms)} ms 設定確認",
    ):
        assert field in html
    assert "? '設定狀態不確定' : '未設定'" not in html
    assert "沒有本服務的設定紀錄不代表已讀回硬體設定" in diagnostics
    assert "定時 500 Hz" not in diagnostics
    assert "Encoder 頻率設定值" not in diagnostics


def test_experiment_research_controls_are_not_exposed_in_the_panel() -> None:
    html = _panel()

    for removed_control in (
        "雙軸連續姿態路徑",
        "平滑運動研究",
        "開始連續路徑",
        "開始速度階梯研究",
        "/api/experiment/motion-speed-ladder",
        "研究分頁",
    ):
        assert removed_control not in html


def test_hardware_controls_start_locked_until_a_fresh_status_arrives() -> None:
    html = _panel()
    selectors = (
        r'<button[^>]*data-motor-power="(?:true|false)"[^>]*disabled',
        r'<button[^>]*data-enable[^>]*disabled',
        r'<button[^>]*data-disable[^>]*disabled',
        r'<input[^>]*data-speed[^>]*disabled',
        r'<button[^>]*data-stop[^>]*disabled',
        r'<button[^>]*data-zero[^>]*disabled',
        r'<button[^>]*id="camera-toggle"[^>]*disabled',
        r'<select[^>]*id="control-mode"[^>]*disabled',
        r'<input[^>]*id="pose-pan-target"[^>]*disabled',
        r'<input[^>]*id="pose-tilt-target"[^>]*disabled',
        r'<input[^>]*id="pose-t-ref"[^>]*disabled',
    )
    for selector in selectors:
        assert re.search(selector, html), selector

    assert "function renderUnavailable()" in html
    assert "renderUnavailable();" in html
    assert "狀態暫時無法更新" in html


def test_rate_controls_latch_where_released_and_share_the_live_slider() -> None:
    html = _panel()
    interlocks = (PANEL.parent / "gimbal_control_interlocks.mjs").read_text(encoding="utf-8")

    assert "data-hold-to-run" not in html
    assert "放開、滑鼠離開或切到背景時會送出停止命令" not in html
    assert html.count("拖動即時生效並停在放開的位置") == 2
    # one implementation serves the fan slider and both axis sliders
    assert "export function createLiveSlider" in interlocks
    assert html.count("createLiveSlider(") == 2  # fan slider and the shared axis loop
    assert "speedLiveSliders.get(axis.node_id)" in html
    assert "document.activeElement !== speed" not in html
    # stop / pagehide / background still zero the slider and the lease
    assert "window.addEventListener('pagehide', emergencyStopAll)" in html
    assert "zeroSpeedSlider(id)" in html


def test_speed_slider_uses_latest_value_throttle_instead_of_trailing_debounce() -> None:
    html = _panel()

    assert "const SPEED_COMMAND_MIN_INTERVAL_MS = 50;" in html
    assert "function scheduleSpeedFlush(id, urgent = false)" in html
    assert "performance.now() - state.lastCommandStartedAt" in html
    assert "scheduleSpeedFlush(id, rate === 0);" in html
    assert "setTimeout(() => flushSpeed(id), 55)" not in html

    # Keep lease renewal tied to the last accepted target, not a slider value
    # that may still be waiting for its next CAN command.
    assert "const value = heartbeat ? state.leaseSpeed : state.desired;" in html
    assert "state.leaseSpeed = value;" in html


def test_command_latency_details_separate_browser_pi_and_can_stages() -> None:
    html = _panel()

    assert html.count('<div class="motion-observation" data-field="motion-timing">') == 2
    assert "performance.now()" in html
    assert "網頁往返" in html
    assert "Pi等CAN" in html
    assert "CAN送令" in html
    assert "轉速讀取" in html


def test_speed_command_readback_and_encoder_motion_are_distinct_evidence() -> None:
    html = _panel()

    assert html.count('<div class="motion-observation" data-field="motion-evidence">') == 2
    assert "function observeEncoderMotion(" in html
    assert "statusAgeSeconds" in html
    assert "最近命令 ${command}／CAN ${commandTransmissionLabel" in html
    assert "驅動器 ${driverSpeed}／Encoder ${encoderMotionLabel" in html
    assert "verified: '已收到轉速回報'" in html
    assert "verified: '已確認'" not in html
    assert "command_without_motion" in html
    assert "位置穩定 ≥" in html
    assert "motionHealth.last_requested_angular_velocity_rad_s" in html
    assert "commandSpeedLabel(commandRate, axis)" in html
    assert "state.lastCommandStatus = 'unknown'" in html
    assert "ENCODER_MOTION_STALE_SECONDS = 2.5" in html
    assert "ENCODER_SETTLED_WINDOW_MS = 2400" in html


def test_diagnostics_are_a_separate_tab_and_raw_events_have_a_separate_layer() -> None:
    html = _panel()

    assert '<main id="diagnostics-page" class="tab-page" role="tabpanel" aria-labelledby="diagnostics-tab" hidden>' in html
    assert '<details class="diagnostics">' not in html
    assert 'const EVENT_LABELS' in html
    assert 'class="event-raw"' in html
    assert "原始資料" in html
    assert "show(await" not in html


def test_motion_trace_is_lazy_time_bounded_and_gear_corrected() -> None:
    html = _panel()

    assert '<details id="motion-trace-details" class="diagnostic-block">' in html
    assert "收合時不取資料" in html
    assert "最近 10 秒" in html and "最近 30 秒" in html and "最近 60 秒" in html
    assert "api/motion-trace?axis=" in html
    assert "function axisGearReductionRatio(axis)" in html
    assert "axisGearReductionRatio(trace)" in html
    assert "gear_reduction_ratio_motor_rev_per_platform_rev" in html
    assert "馬達 RPM" in html
    assert "MOTOR_TO_PLATFORM_GEAR_RATIO" not in html
    assert "平台傳動比未校正" in html
    assert html.count('<span data-field="target-label">') == 2
    assert "ENCODER_COUNTS_PER_MOTOR_REV = 16384" in html
    assert "platform_angle_degrees" in html
    assert "platform_degrees_per_second" in html
    assert "所選時間窗內 Encoder 位移" in html
    assert "取樣間隔最大" in html
    assert "request_monotonic" not in _operator_shell(html)


def test_control_modes_are_global_and_pose_intent_is_one_coupled_request() -> None:
    html = _panel()
    pose = (PANEL.parent / "gimbal_pose_controls.mjs").read_text(encoding="utf-8")

    assert html.count('id="control-mode"') == 1
    assert html.count('<input data-speed type="range"') == 2
    assert 'id="pose-pan-target"' in html
    assert 'id="pose-tilt-target"' in html
    assert 'id="pose-t-ref"' in html
    assert 'id="pose-update-rate"' in html
    assert "t_ref_seconds: tRefSeconds" in pose
    assert "update_rate_hz: updateRateHz" in pose
    assert "waypoints: [{pan_degrees: panDegrees, tilt_degrees: tiltDegrees}]" in pose
    assert "t_ref_path_scaling === true" in pose
    assert "!tRefPathScalingSupported" in pose


def test_pose_fault_status_is_outside_the_optional_pose_controls() -> None:
    html = _panel()

    assert re.search(
        r'<div id="pose-controls"[^>]*>[\s\S]*?</div>\s*<p id="pose-status"',
        html,
    ), "fault/recovery status must remain visible when pose controls are hidden"
    assert "診斷頁確認控制器狀態" in (PANEL.parent / "gimbal_pose_controls.mjs").read_text(encoding="utf-8")
    assert "兩軸恢復 ready／settled" in (PANEL.parent / "gimbal_pose_controls.mjs").read_text(encoding="utf-8")


def test_motor_actions_use_freshness_interlocks_and_keep_stop_manual_cut_available() -> None:
    html = _panel()

    assert "axisReadbackPresentation," in html
    assert "axisStopControlState," in html
    assert "bestEffortStopOutcome," in html
    assert "holdButton.disabled = torqueControls.holdDisabled" in html
    assert "releaseButton.disabled = torqueControls.releaseDisabled" in html
    assert "powerOnDisabled" in html
    assert "manualCutDisabled" in html
    assert "card.querySelector('[data-stop]').disabled = axisStopControlState().disabled" in html
    assert "const axisStopRequests = createAxisStopRequestQueue({" in html
    assert "isActionPending: () => actionCyclePending" in html
    assert "waitForAction: waitForActionCycle" in html
    assert "submit: submitAxisStop" in html
    assert "const succeeded = await action(async () => {" in html
    assert "return await requestBestEffortAxisStop(id)" in html
    assert "const hasFreshPostStopReadback = await confirmFreshReadback({" in html
    assert "return renderedStatusRevision > revisionBeforeStop && latest" in html
    assert "axisStopRequests.isBlocked(id)" in html
    assert "card.querySelector('[data-stop]').addEventListener('click', () => {\n        requestAxisStop(id);" in html
    assert "requestAxisStop(id);" in html
    assert "const result = await call('/api/motor/stop'" in html
    assert "資料過期；本軸數值已隱藏（最後狀態更新 ${ageLabel}）" in html
    assert "readback.kind !== 'current'" in html
    assert "revokeBrowserSpeedIntent(axis.node_id)" in html
    assert "revokeBrowserSpeedIntent(id);\n        hideUnavailableAxisReadback(card, 'unavailable');" in html
