"""The renderer's fast paths must be pixel-for-pixel what the plain per-pixel versions produce."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import random
import sys

import pytest

from gimbalctl.display.canvas import FONT_5X7, Canvas, Rect

_PATH = Path(__file__).parents[2] / "tools" / "gimbal_tft_display.py"
_SPEC = importlib.util.spec_from_file_location("gimbal_tft_display", _PATH)
assert _SPEC is not None and _SPEC.loader is not None
display = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = display
_SPEC.loader.exec_module(display)

WHITE = (250, 250, 250)


def _naive_changed(previous, current, width, regions):
    """Per-pixel comparison of the scanned regions: the set of changed (x, y)."""
    scanned = set()
    for x, y, w, h in regions:
        scanned.update((px, py) for py in range(y, y + h) for px in range(x, x + w))
    return {
        (px, py)
        for px, py in scanned
        if previous[(py * width + px) * 3 : (py * width + px) * 3 + 3]
        != current[(py * width + px) * 3 : (py * width + px) * 3 + 3]
    }


@pytest.mark.parametrize("seed", range(8))
def test_changed_rectangles_cover_exactly_the_changed_pixels(seed: int) -> None:
    rng = random.Random(seed)
    width, height = 37, 23
    previous = bytearray(rng.choice((0, 255)) for _ in range(width * height * 3))
    current = bytearray(previous)
    for _ in range(40):
        offset = rng.randrange(width * height * 3)
        current[offset] = rng.randrange(256)
    regions = [(rng.randrange(width), rng.randrange(height), rng.randrange(1, 20), rng.randrange(1, 12)) for _ in range(4)]

    rectangles, changed, compared = display.changed_rectangles(previous, current, width, height, regions)

    covered = {(x, y) for rx, ry, rw, rh in rectangles for y in range(ry, ry + rh) for x in range(rx, rx + rw)}
    expected = _naive_changed(previous, current, width, [
        (max(0, x), max(0, y), min(width, x + w) - max(0, x), min(height, y + h) - max(0, y)) for x, y, w, h in regions
    ])
    assert expected <= covered
    assert changed == len(expected)
    assert compared <= width * height * len(regions)


def test_changed_rectangles_report_a_single_changed_channel_byte() -> None:
    width, height = 8, 4
    previous = bytearray(width * height * 3)
    current = bytearray(previous)
    current[(2 * width + 5) * 3 + 2] = 1  # only the blue byte of pixel (5, 2)

    rectangles, changed, _ = display.changed_rectangles(previous, current, width, height)

    assert rectangles == ((5, 2, 1, 1),)
    assert changed == 1


def _reference_text(canvas: Canvas, x: int, y: int, value: str, color, scale: int) -> None:
    cursor = x
    for char in value.upper():
        glyph = FONT_5X7.get(char)
        if glyph is not None:
            for row_index, row in enumerate(glyph):
                for column_index, on in enumerate(row):
                    if on == "1":
                        canvas.rectangle(cursor + column_index * scale, y + row_index * scale, scale, scale, color)
        cursor += 6 * scale


@pytest.mark.parametrize("scale", (1, 2, 3))
def test_text_runs_paint_the_same_pixels_and_damage_as_one_pixel_rectangles(scale: int) -> None:
    fast, reference = Canvas(120, 40), Canvas(120, 40)
    fast.text(5, 3, "Roll -12.5 °/S ?", WHITE, scale)
    _reference_text(reference, 5, 3, "Roll -12.5 °/S ?", WHITE, scale)

    assert fast.rgb == reference.rgb
    assert sorted(map(tuple_of, fast.damage)) == sorted(map(tuple_of, reference.damage))


def tuple_of(rect: Rect) -> tuple[int, int, int, int]:
    return rect.x, rect.y, rect.width, rect.height


def _reference_line(canvas: Canvas, x1: int, y1: int, x2: int, y2: int, color) -> None:
    clipped = canvas._clip_line(x1, y1, x2, y2)
    if clipped is None:
        return
    x1, y1, x2, y2 = clipped
    dx, sx = abs(x2 - x1), 1 if x1 < x2 else -1
    dy, sy = -abs(y2 - y1), 1 if y1 < y2 else -1
    error = dx + dy
    while True:
        canvas.rectangle(x1, y1, 1, 1, color)
        if x1 == x2 and y1 == y2:
            break
        doubled = 2 * error
        if doubled >= dy:
            error += dy
            x1 += sx
        if doubled <= dx:
            error += dx
            y1 += sy


@pytest.mark.parametrize("seed", range(12))
def test_lines_paint_the_same_pixels_and_damage_as_per_pixel_rectangles(seed: int) -> None:
    rng = random.Random(seed)
    fast, reference = Canvas(60, 50), Canvas(60, 50)
    for _ in range(5):
        points = [rng.randrange(-20, 80) for _ in range(2)] + [rng.randrange(-20, 70) for _ in range(2)]
        fast.line(points[0], points[2], points[1], points[3], WHITE)
        _reference_line(reference, points[0], points[2], points[1], points[3], WHITE)

    assert fast.rgb == reference.rgb
    assert sorted(map(tuple_of, fast.damage)) == sorted(map(tuple_of, reference.damage))


@pytest.mark.parametrize("centre,radius", [((30, 25), 9), ((30, 25), 0), ((3, 3), 8), ((58, 48), 6)])
def test_circles_paint_the_same_pixels_as_per_pixel_rectangles_and_damage_covers_them(centre, radius) -> None:
    fast, reference = Canvas(60, 50), Canvas(60, 50)
    fast.circle(*centre, radius, WHITE)
    x, y, error = radius, 0, 1 - radius
    while x >= y:
        for px, py in (
            (centre[0] + x, centre[1] + y), (centre[0] + y, centre[1] + x), (centre[0] - y, centre[1] + x),
            (centre[0] - x, centre[1] + y), (centre[0] - x, centre[1] - y), (centre[0] - y, centre[1] - x),
            (centre[0] + y, centre[1] - x), (centre[0] + x, centre[1] - y),
        ):
            reference.rectangle(px, py, 1, 1, WHITE)
        y += 1
        if error < 0:
            error += 2 * y + 1
        else:
            x -= 1
            error += 2 * (y - x) + 1

    assert fast.rgb == reference.rgb
    painted = {(px, py) for py in range(50) for px in range(60) if fast.rgb[(py * 60 + px) * 3] != 7}
    damaged = {(r.x + dx, r.y + dy) for r in fast.damage for dy in range(r.height) for dx in range(r.width)}
    assert painted <= damaged


class _ExplodingHistory(dict):
    def items(self):
        raise AssertionError("chart history was frozen outside a system refresh")


def test_chart_history_is_only_frozen_when_the_system_charts_are_due() -> None:
    from gimbalctl.display.runtime import DisplayCompositor, default_snapshot

    compositor = DisplayCompositor(system_refresh_seconds=1.0)
    snapshot = default_snapshot()
    compositor.update(snapshot, now_monotonic=0.0)
    snapshot["history"] = _ExplodingHistory(cpu_percent=[1.0, 2.0])

    compositor.update(snapshot, now_monotonic=0.5)  # not due: must not look at the history

    with pytest.raises(AssertionError, match="frozen"):
        compositor.update(snapshot, now_monotonic=1.5)
