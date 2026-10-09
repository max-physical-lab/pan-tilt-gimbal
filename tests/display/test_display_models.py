from __future__ import annotations

import math

import pytest

from gimbalctl.display.canvas import FONT_5X7, Canvas, Rect
from gimbalctl.display.history import HistoryBuffer, HistoryBucket
from gimbalctl.display.layout import DEFAULT_LAYOUT
from gimbalctl.display.model import DataQuality, Metric, finite_number
from gimbalctl.display.runtime import DisplayCompositor, RegionUpdateTracker, default_snapshot
from gimbalctl.display.widgets import _compact_load, _compact_metric, draw_dashboard, draw_horizon, draw_sparkline


def test_metric_never_treats_missing_or_non_finite_data_as_zero() -> None:
    assert Metric.unavailable(unit="C").usable is False
    assert Metric(0.0, "C", DataQuality.FRESH, 1.0, "thermal").usable is True
    assert Metric(float("nan"), "C", DataQuality.FRESH, 1.0, "thermal").usable is False
    assert finite_number(True) is None
    assert finite_number(float("inf")) is None
    assert finite_number(12) == 12.0


def test_history_is_bounded_by_time_and_preserves_missing_samples_as_gaps() -> None:
    history = HistoryBuffer(window_seconds=4, max_points=6)
    for second, value in ((0, 1), (1, 2), (2, None), (3, 3), (4, 4), (5, 5)):
        history.append(float(second), value)

    assert len(history) == 5
    buckets = history.buckets(4, end_monotonic=5.0)
    assert buckets[1].gap is True
    assert buckets[1].minimum is None
    assert buckets[-1].minimum == 4.0
    assert buckets[-1].maximum == 5.0


def test_history_replaces_same_tick_but_rejects_clock_reversal() -> None:
    history = HistoryBuffer()
    history.append(10.0, 1)
    history.append(10.0, 2)
    assert len(history) == 1
    assert history.points[0].value == 2.0
    with pytest.raises(ValueError, match="monotonic"):
        history.append(9.9, 3)


def test_history_turns_nan_into_a_gap_and_downsamples_spikes_with_minmax() -> None:
    history = HistoryBuffer(window_seconds=3, max_points=8)
    history.append(1.0, 1.0)
    history.append(1.2, 8.0)
    history.append(1.5, math.nan)
    buckets = history.buckets(3, end_monotonic=3.0)
    populated = [bucket for bucket in buckets if bucket.minimum is not None]
    assert populated[0].minimum == 1.0
    assert populated[0].maximum == 8.0
    assert any(bucket.gap for bucket in buckets)


def test_rect_clips_and_unions_without_creating_negative_area() -> None:
    assert Rect(-2, 4, 5, 4).clipped(10, 10) == Rect(0, 4, 3, 4)
    assert Rect(-5, -5, 1, 1).clipped(10, 10) is None
    assert Rect(1, 2, 4, 5).union(Rect(3, 4, 2, 3)) == Rect(1, 2, 4, 5)


def test_canvas_clips_primitives_and_records_damage() -> None:
    canvas = Canvas(12, 12)
    canvas.rectangle(-2, 2, 5, 3, (255, 0, 0))
    canvas.line(-10, 7, 10, 7, (0, 255, 0))
    canvas.circle(11, 11, 4, (0, 0, 255))

    assert len(canvas.rgb) == 12 * 12 * 3
    assert canvas.rgb[(2 * 12) * 3 : (2 * 12) * 3 + 3] == bytes((255, 0, 0))
    assert canvas.rgb[(7 * 12 + 5) * 3 : (7 * 12 + 5) * 3 + 3] == bytes((0, 255, 0))
    assert canvas.damage
    assert all(rect.clipped(12, 12) == rect for rect in canvas.damage)


def test_canvas_rejects_invalid_sizes_and_scale() -> None:
    with pytest.raises(ValueError, match="dimensions"):
        Canvas(0, 10)
    with pytest.raises(ValueError, match="scale"):
        Canvas(20, 20).text(0, 0, "A", (1, 2, 3), 0)


def test_default_portrait_layout_fits_screen_and_preserves_safe_margin() -> None:
    layout = DEFAULT_LAYOUT
    assert (layout.width, layout.height) == (240, 320)
    regions = (layout.header, layout.motors, layout.attitude, layout.fan, layout.system, layout.footer)
    assert all(region.clipped(layout.width, layout.height) == region for region in regions)
    assert all(chart.clipped(layout.width, layout.height) == chart for chart in layout.charts)
    assert layout.system.x == layout.margin
    assert layout.system.right == layout.width - layout.margin
    assert layout.motors.height > 40
    assert layout.charts[0].x == layout.margin
    assert layout.charts[1].x > layout.charts[0].x
    assert layout.charts[0].y == layout.charts[1].y
    assert layout.charts[2].y == layout.charts[3].y
    assert layout.charts[0].width == layout.charts[1].width
    assert layout.charts[2].y == layout.charts[0].y + layout.charts[0].height + 5
    assert layout.charts[-1].bottom < layout.footer.y


def test_compositor_redraws_changed_regions_only_and_keeps_refresh_rates_separate() -> None:
    compositor = DisplayCompositor()
    snapshot = default_snapshot()

    initial = compositor.update(snapshot, now_monotonic=10.0)
    idle = compositor.update(snapshot, now_monotonic=10.1)
    system = compositor.update(snapshot, now_monotonic=11.01)
    snapshot["imu"] = {"attitude": {
        "quality": "fresh", "roll_degrees": 1.2, "pitch_degrees": -0.3, "sample_rate_hz": 52.0
    }}
    attitude = compositor.update(snapshot, now_monotonic=11.12)

    assert set(initial.drawn_regions) == {"header", "motors", "attitude", "fan", "system", "footer"}
    assert idle.drawn_regions == ()
    assert idle.damage == ()
    assert idle.system_refresh is False
    assert idle.attitude_refresh is False
    assert system.drawn_regions == ("system",)
    assert all(rect.clipped(DEFAULT_LAYOUT.width, DEFAULT_LAYOUT.height) == rect for rect in system.damage)
    assert system.damage_area_pixels <= DEFAULT_LAYOUT.system.area
    assert set(attitude.drawn_regions) == {"attitude", "footer"}
    assert attitude.damage_area_pixels <= DEFAULT_LAYOUT.attitude.area + DEFAULT_LAYOUT.footer.area
    assert attitude.attitude_refresh is True
    assert attitude.system_refresh is False

    snapshot["axes"] = {"1": {
        "online": True, "encoder_cumulative_degrees": 7.5, "can_enabled": True
    }}
    motor = compositor.update(snapshot, now_monotonic=11.23)
    assert motor.drawn_regions == ("motors",)
    assert motor.control_refresh is True
    assert motor.system_refresh is False


def test_clock_seconds_do_not_force_a_visible_header_redraw() -> None:
    compositor = DisplayCompositor()
    snapshot = default_snapshot()
    snapshot["clock"] = "12:34:00"
    compositor.update(snapshot, now_monotonic=10.0)

    snapshot["clock"] = "12:34:01"
    result = compositor.update(snapshot, now_monotonic=10.1)

    assert result.drawn_regions == ()
    assert result.damage == ()


def test_region_update_tracker_persists_last_update_and_uses_monotonic_ages() -> None:
    tracker = RegionUpdateTracker()
    first = tracker.record(
        ("header", "attitude", "system"), wall_time="12:00:00", monotonic_ns=1_000_000_000
    )
    later = tracker.record(("fan",), wall_time="12:00:01", monotonic_ns=1_400_000_000)

    assert first["regions_updated_at"] == {
        "control": "12:00:00", "attitude": "12:00:00", "system": "12:00:00"
    }
    assert later["regions_updated_at"] == {
        "control": "12:00:01", "attitude": "12:00:00", "system": "12:00:00"
    }
    assert later["region_ages_ms"] == {"control": 0.0, "attitude": 400.0, "system": 400.0}


def test_widgets_render_bounded_values_and_break_sparkline_across_gaps() -> None:
    canvas = Canvas(40, 24)
    buckets = (
        HistoryBucket(0.0, 0.0, False),
        HistoryBucket(None, None, True),
        HistoryBucket(10.0, 10.0, False),
    )
    draw_sparkline(canvas, Rect(0, 0, 30, 10), buckets, minimum=0, maximum=10, color=(1, 255, 1))
    before_horizon = bytes(canvas.rgb)
    draw_horizon(canvas, Rect(0, 10, 30, 14), None, None, color=(255, 255, 255))
    assert bytes(canvas.rgb) != before_horizon
    with pytest.raises(ValueError, match="greater"):
        draw_sparkline(canvas, Rect(0, 0, 10, 10), buckets, minimum=1, maximum=1, color=(1, 2, 3))


def test_dashboard_text_hierarchy_fits_worst_case_values_and_labels() -> None:
    class TextBoundsCanvas(Canvas):
        def __init__(self, width: int, height: int) -> None:
            super().__init__(width, height)
            self.text_bounds: list[tuple[int, int, int, int, str]] = []

        def text(self, x: int, y: int, value: str, color: tuple[int, int, int], scale: int = 1) -> None:
            self.text_bounds.append((x, y, x + len(value) * 6 * scale, y + 7 * scale, value))
            super().text(x, y, value, color, scale)

    layout = DEFAULT_LAYOUT
    canvas = TextBoundsCanvas(layout.width, layout.height)
    snapshot = default_snapshot()
    snapshot.update({"clock": "23:59:59", "motor_power": False, "can_state": "error"})
    snapshot["axes"] = {
        "1": {"online": True, "encoder_cumulative_degrees": 123456.0, "can_enabled": True},
        "2": {"online": True, "encoder_cumulative_degrees": -999.9, "can_enabled": False},
    }
    snapshot["imu"] = {"attitude": {
        "quality": "fresh", "roll_degrees": 123.4, "pitch_degrees": -123.4, "sample_rate_hz": 52.0
    }}
    snapshot.update({
        "fan_mode": "on", "fan_driver": "linux_pwm_sysfs", "fan_duty_percent": 100,
        "host": {"cpu_percent": 1e12, "temperature_c": 1e308, "memory_percent": -1e308, "load_1m": 1e12},
    })

    draw_dashboard(canvas, snapshot, layout=layout)

    assert "°" in FONT_5X7
    assert "ENCODER / ANGLE" in [text[4] for text in canvas.text_bounds]
    assert "BASE TILT" in [text[4] for text in canvas.text_bounds]
    assert "FAN ON PWM 100%" in [text[4] for text in canvas.text_bounds]
    assert "999M+°C" in [text[4] for text in canvas.text_bounds]
    assert "999M+%" in [text[4] for text in canvas.text_bounds]
    assert "999M+" in [text[4] for text in canvas.text_bounds]
    assert all(
        x >= 0 and y >= 0 and right <= layout.width and bottom <= layout.height
        for x, y, right, bottom, _ in canvas.text_bounds
    )
    metric_values = ("999M+%", "999M+°C", "-999M+%", "999M+")
    labels = ("CPU", "TEMP", "RAM", "LOAD1")
    for tile, expected, label_text in zip(layout.charts, metric_values, labels, strict=True):
        value_bounds = next(bounds for bounds in canvas.text_bounds if bounds[4] == expected)
        label = next(bounds for bounds in canvas.text_bounds if bounds[4] == label_text and bounds[0] == tile.x)
        extrema = next(
            bounds
            for bounds in canvas.text_bounds
            if bounds[1] == tile.y and tile.x <= bounds[0] < tile.right and bounds[4] != label_text
        )
        graph = Rect(tile.x, tile.y + 28, tile.width, 20)
        assert value_bounds[0] == tile.x
        assert value_bounds[2] <= tile.right
        # Three separate bands: label + range, then the value, then the trend.
        assert extrema[2] <= tile.right
        assert label[2] < extrema[0], "label and range share a row without touching"
        assert extrema[3] < value_bounds[1] and label[3] < value_bounds[1]
        assert value_bounds[3] < graph.y
        assert graph.bottom <= tile.bottom


@pytest.mark.parametrize(
    ("value", "expected"),
    ((None, "--"), (16.0, "16.0"), (123.4, "123"), (1234.0, "1.2K"), (1_234_567.0, "1.2M"), (1e12, "999M+")),
)
def test_load_average_format_stays_compact(value: float | None, expected: str) -> None:
    assert _compact_load(value) == expected


@pytest.mark.parametrize(
    ("value", "unit", "expected"),
    (
        (None, "%", "--"),
        (27.1, "%", "27%"),
        (45.2, "°C", "45°C"),
        (1_234.0, "°C", "1.2K°C"),
        (999_999.9, "°C", "1.0M°C"),
        (-999_999.9, "°C", "-1.0M°C"),
        (999_999_999.9, "°C", "999M+°C"),
        (-1e12, "°C", "-999M+°C"),
        (1e12, "%", "999M+%"),
    ),
)
def test_host_metric_format_stays_inside_a_half_width_tile(value: float | None, unit: str, expected: str) -> None:
    actual = _compact_metric(value, unit, max_chars=DEFAULT_LAYOUT.charts[0].width // 12)
    assert actual == expected
    assert len(actual) <= DEFAULT_LAYOUT.charts[0].width // 12
