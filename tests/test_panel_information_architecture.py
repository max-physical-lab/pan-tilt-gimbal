from pathlib import Path
import re


PANEL = Path(__file__).parents[1] / "web" / "gimbal_panel.html"


def _panel() -> str:
    return PANEL.read_text(encoding="utf-8")


def _operator_shell(html: str) -> str:
    return html.split('<details class="diagnostics">', 1)[0]


def test_operator_shell_answers_core_questions_without_backend_jargon() -> None:
    html = _panel()
    shell = _operator_shell(html)

    for label in (
        "馬達", "連線", "控制", "資料", "平台角速度", "平台累計角度",
        "驅動器轉速", "目標角速度", "累計圈數", "單圈 Encoder",
        "馬達位置誤差", "鏡頭", "Pi 風扇", "操作狀態",
    ):
        assert label in shell

    assert "診斷與歷史" in html
    for leaked_term in (
        "GPIO17", "LR7843", "CAN 傳輸", "readiness", "最後手段",
        "物理斷電", "非電壓量測", "速度命令值",
    ):
        assert leaked_term not in shell


def test_markup_starts_hardware_controls_locked_and_uses_module_entrypoint() -> None:
    html = _panel()
    selectors = (
        r'<button[^>]*data-motor-power="(?:true|false)"[^>]*disabled',
        r'<button[^>]*data-enable[^>]*disabled',
        r'<button[^>]*data-disable[^>]*disabled',
        r'<input[^>]*data-speed[^>]*disabled',
        r'<button[^>]*data-stop[^>]*disabled',
        r'<button[^>]*data-zero[^>]*disabled',
        r'<button[^>]*id="camera-toggle"[^>]*disabled',
    )
    for selector in selectors:
        assert re.search(selector, html), selector

    assert '<script type="module" src="/assets/js/app.js"></script>' in html
    assert "<script>" not in html


def test_each_axis_exposes_separate_readouts_controls_and_diagnostic_evidence() -> None:
    html = _panel()
    assert html.count('class="axis" data-axis=') == 2
    assert html.count('data-hold-to-run') == 2
    assert html.count('data-field="motion-evidence"') == 2
    assert html.count('data-field="motion-health"') == 2
    assert html.count('data-field="motion-timing"') == 2
    assert html.count("放開後減速停下") == 2
    assert html.count('data-control-mode') == 2
    assert html.count('data-position-controls hidden') == 2


def test_diagnostics_are_collapsed_and_one_chart_owns_the_shared_timeline_controls() -> None:
    html = _panel()
    assert '<details class="diagnostics">' in html
    assert '<details class="diagnostics" open>' not in html
    assert html.count("data-telemetry-timeline") == 1
    assert html.count("data-timeline-follow") == 1
    assert html.count("data-timeline-host") == 1
    assert html.count("data-timeline-window=") == 6
    assert "IMU 約 52 Hz" in html
    assert "共用一條歷史時間軸" in html


def test_fan_markup_has_only_supported_modes_and_auto_temperature_inputs_are_grouped() -> None:
    html = _panel()
    assert all(f'data-fan-mode="{mode}"' in html for mode in ("auto", "on", "off"))
    assert 'id="fan-start-temperature"' in html
    assert 'id="fan-hysteresis"' in html
    # Capability-specific PWM inputs remain in the template for compatible drivers;
    # the component hides them when the active driver only supports on/off.
    assert 'id="fan-minimum-duty"' in html
    assert 'id="fan-setting-target"' in html
