from pathlib import Path


MOTOR_PAGE = Path(__file__).parents[2] / "web" / "motor.html"


def _motor_page() -> str:
    return MOTOR_PAGE.read_text(encoding="utf-8")


def test_panel_loads_presentation_from_a_separate_stylesheet() -> None:
    html = _motor_page()

    assert '<link rel="stylesheet" href="shell.css">' in html
    assert '<link rel="stylesheet" href="motor/motor.css">' in html
    assert "<style>" not in html


def test_experiment_research_controls_are_not_exposed_in_the_panel() -> None:
    html = _motor_page()

    for removed_control in (
        "雙軸連續姿態路徑",
        "平滑運動研究",
        "開始連續路徑",
        "開始速度階梯研究",
        "/api/experiment/motion-speed-ladder",
        "研究分頁",
    ):
        assert removed_control not in html


def test_rate_controls_latch_where_released_and_share_the_live_slider() -> None:
    interlocks = (MOTOR_PAGE.parent / "motor" / "interlocks.mjs").read_text(encoding="utf-8")

    assert "export function createLiveSlider" in interlocks
    assert "isActive: () => active" in interlocks
    assert "shouldSync: () => !active" in interlocks
    assert "LIVE_SLIDER_HOLD_MS" in interlocks


def test_control_modes_are_global_and_pose_intent_is_one_coupled_request() -> None:
    pose_controls = (MOTOR_PAGE.parent / "motor" / "pose-controls.mjs").read_text(encoding="utf-8")
    pose_gates = (MOTOR_PAGE.parent / "motor" / "pose-gates.mjs").read_text(encoding="utf-8")

    assert "t_ref_seconds: tRefSeconds" in pose_controls
    assert "update_rate_hz: updateRateHz" in pose_controls
    assert "waypoints: [{pan_degrees: panDegrees, tilt_degrees: tiltDegrees}]" in pose_controls
    assert "t_ref_path_scaling === true" in pose_gates
    assert "t_ref_path_scaling !== true" in pose_gates
