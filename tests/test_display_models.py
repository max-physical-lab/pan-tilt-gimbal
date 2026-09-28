from __future__ import annotations

import math

import pytest

from gimbalctl.display.canvas import Canvas, Rect
from gimbalctl.display.history import HistoryBuffer, HistoryBucket
from gimbalctl.display.layout import DEFAULT_LAYOUT
from gimbalctl.display.model import DataQuality, Metric, finite_number
from gimbalctl.display.widgets import draw_horizon, draw_sparkline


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
