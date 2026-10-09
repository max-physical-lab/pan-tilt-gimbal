"""Small display widgets that consume the shared canvas and typed history."""

from __future__ import annotations

import math

from gimbalctl.display.canvas import Canvas, Rect
from gimbalctl.display.history import HistoryBucket
from gimbalctl.display.layout import DEFAULT_LAYOUT, ScreenLayout
from gimbalctl.display.scaling import DisplayRange, robust_display_range


BACKGROUND = (7, 11, 20)
PANEL = (16, 24, 39)
FOREGROUND = (224, 233, 248)
SECONDARY = (139, 154, 180)
ACCENT = (105, 225, 194)
WARNING = (255, 190, 86)
ERROR = (255, 111, 124)
RULE = (41, 54, 76)
GLYPH_ADVANCE = 6  # 5x7 font advance at scale 1


def draw_sparkline(
    canvas: Canvas,
    rect: Rect,
    buckets: tuple[HistoryBucket, ...],
    *,
    minimum: float,
    maximum: float,
    color: tuple[int, int, int],
    missing_color: tuple[int, int, int] = (76, 89, 112),
) -> None:
    """Draw min/max envelopes without joining across any sampled data gap."""
    if rect.width < 2 or rect.height < 2 or not math.isfinite(minimum) or not math.isfinite(maximum):
        return
    if maximum <= minimum:
        raise ValueError("sparkline maximum must be greater than minimum")
    if not buckets:
        return
    canvas.line(rect.x, rect.bottom - 1, rect.right - 1, rect.bottom - 1, missing_color)
    previous: tuple[int, int] | None = None
    for x_offset in range(rect.width):
        index = min(len(buckets) - 1, x_offset * len(buckets) // rect.width)
        bucket = buckets[index]
        if bucket.gap or bucket.minimum is None or bucket.maximum is None:
            previous = None
            continue
        low = min(maximum, max(minimum, bucket.minimum))
        high = min(maximum, max(minimum, bucket.maximum))
        y_low = rect.bottom - 1 - round((low - minimum) * (rect.height - 1) / (maximum - minimum))
        y_high = rect.bottom - 1 - round((high - minimum) * (rect.height - 1) / (maximum - minimum))
        x = rect.x + x_offset
        canvas.line(x, y_low, x, y_high, color)
        middle = (y_low + y_high) // 2
        if previous is not None:
            canvas.line(previous[0], previous[1], x, middle, color)
        previous = (x, middle)


def draw_horizon(
    canvas: Canvas,
    rect: Rect,
    roll_degrees: float | None,
    pitch_degrees: float | None,
    *,
    color: tuple[int, int, int],
    unavailable_color: tuple[int, int, int] = (139, 154, 180),
) -> None:
    """Draw a bounded relative-level indicator, not an absolute heading display."""
    center_x = rect.x + rect.width // 2
    center_y = rect.y + rect.height // 2
    radius = max(2, min(rect.width // 3, rect.height // 2) - 2)
    canvas.circle(center_x, center_y, radius, unavailable_color)
    if roll_degrees is None or pitch_degrees is None or not math.isfinite(roll_degrees + pitch_degrees):
        canvas.text(rect.x + 5, center_y - 3, "CAL --", unavailable_color)
        return
    roll = math.radians(max(-45.0, min(45.0, roll_degrees)))
    pitch = max(-30.0, min(30.0, pitch_degrees))
    half_span = radius - 2
    pitch_shift = round(pitch * (radius - 2) / 30.0)
    dx = round(math.cos(roll) * half_span)
    dy = round(math.sin(roll) * half_span)
    canvas.line(
        center_x - dx,
        center_y + pitch_shift - dy,
        center_x + dx,
        center_y + pitch_shift + dy,
        color,
    )
    canvas.circle(center_x, center_y, 2, color)


def draw_dashboard(
    canvas: Canvas,
    snapshot: dict[str, object],
    *,
    layout: ScreenLayout = DEFAULT_LAYOUT,
    include_attitude: bool = True,
) -> None:
    """Draw the information hierarchy: power/axes, relative motion, fan, host."""
    canvas.rectangle(0, 0, layout.width, layout.height, BACKGROUND)
    draw_header(canvas, snapshot, layout)
    draw_motors(canvas, snapshot, layout)
    if include_attitude:
        draw_attitude(canvas, snapshot, layout)
    draw_fan(canvas, snapshot, layout)
    draw_system_charts(canvas, snapshot, layout)
    draw_footer(canvas, snapshot, layout)


def draw_attitude(
    canvas: Canvas,
    snapshot: dict[str, object],
    layout: ScreenLayout = DEFAULT_LAYOUT,
    *,
    incremental: bool = False,
) -> None:
    region = layout.attitude
    value_x = region.x + 82
    if incremental:
        # Keep the section label fixed; refresh only the indicator and values.
        canvas.rectangle(region.x, region.y + 13, 68, region.height - 13, BACKGROUND)
        canvas.rectangle(value_x, region.y + 13, region.right - value_x, 18, BACKGROUND)
        canvas.rectangle(value_x, region.y + 33, region.right - value_x, 18, BACKGROUND)
        canvas.rectangle(value_x, region.y + 55, region.right - value_x, 8, BACKGROUND)
    else:
        canvas.rectangle(region.x, region.y, region.width, region.height, BACKGROUND)
        canvas.text(region.x, region.y, "BASE TILT", ACCENT)
    imu = _mapping(snapshot.get("imu"))
    attitude = _mapping(imu.get("attitude"))
    quality = attitude.get("quality")
    roll = _number(attitude.get("roll_degrees"))
    pitch = _number(attitude.get("pitch_degrees"))
    quality_label, quality_color = {
        "fresh": ("LIVE", ACCENT),
        "degraded": ("DEG", WARNING),
        "stale": ("STALE", ERROR),
        "uncalibrated": ("CAL", WARNING),
        "unavailable": ("N/A", SECONDARY),
    }.get(quality, ("N/A", SECONDARY))
    horizon_color = ACCENT if quality == "fresh" else WARNING if quality == "degraded" else SECONDARY
    draw_horizon(canvas, Rect(region.x, region.y + 13, 68, region.height - 14), roll, pitch,
                 color=horizon_color, unavailable_color=SECONDARY)
    canvas.text(value_x, region.y + 14, f"R {_fmt(roll, 1)}°", FOREGROUND, scale=2)
    canvas.text(value_x, region.y + 34, f"P {_fmt(pitch, 1)}°", FOREGROUND, scale=2)
    rate = _number(attitude.get("sample_rate_hz"))
    canvas.text(value_x, region.y + 56, f"{quality_label} {_fmt(rate, 0)}HZ", quality_color)


def draw_header(canvas: Canvas, snapshot: dict[str, object], layout: ScreenLayout = DEFAULT_LAYOUT) -> None:
    region = layout.header
    canvas.rectangle(region.x, region.y, region.width, region.height, PANEL)
    clock = str(snapshot.get("clock", "--:--"))[:5]
    power = snapshot.get("motor_power")
    can_state = snapshot.get("can_state")
    power_label = "MOT EN ON" if power is True else "MOT EN OFF" if power is False else "MOT EN ?"
    can_label = "CAN OK" if can_state == "ready" else "CAN --" if can_state == "not_required" else "CAN ERR" if can_state else "CAN ?"
    canvas.text(8, 5, clock, FOREGROUND, scale=2)
    canvas.text(79, 9, power_label, ERROR if power is False else ACCENT if power is True else SECONDARY)
    canvas.text(145, 9, can_label, ACCENT if can_state == "ready" else WARNING if can_state and can_state != "not_required" else SECONDARY)
    canvas.rule(region.bottom - 1, RULE)


def draw_motors(canvas: Canvas, snapshot: dict[str, object], layout: ScreenLayout = DEFAULT_LAYOUT) -> None:
    region = layout.motors
    canvas.rectangle(region.x, region.y, region.width, region.height, BACKGROUND)
    axes = _mapping(snapshot.get("axes"))
    canvas.text(region.x, region.y, "ENCODER / ANGLE", ACCENT)
    for y, node_id, label in ((region.y + 11, "1", "PAN"), (region.y + 29, "2", "TILT")):
        axis = _mapping(axes.get(node_id))
        online = axis.get("online") is True
        angle = _number(axis.get("encoder_cumulative_degrees")) if online else None
        hold = "HLD" if axis.get("can_enabled") is True else "FREE" if axis.get("can_enabled") is False else "--"
        color = ACCENT if online else SECONDARY
        canvas.text(region.x, y + 3, label, color)
        value = f"{_compact_angle(angle)}°" if angle is not None else "--"
        canvas.text(region.x + 42, y, value, FOREGROUND if online else SECONDARY, scale=2)
        canvas.text(region.right - 28, y + 3, hold if online else "--", color)
    canvas.rule(region.bottom, RULE)


def draw_fan(canvas: Canvas, snapshot: dict[str, object], layout: ScreenLayout = DEFAULT_LAYOUT) -> None:
    region = layout.fan
    canvas.rectangle(region.x, region.y, region.width, region.height, BACKGROUND)
    mode = snapshot.get("fan_mode")
    driver = snapshot.get("fan_driver")
    duty = _number(snapshot.get("fan_duty_percent"))
    failsafe = snapshot.get("fan_failsafe") is True
    error = snapshot.get("fan_output_error") is True
    over_target = snapshot.get("fan_over_target") is True
    if error:
        label = "FAN ERR"
    elif mode == "gpio":
        label = "FAN GPIO ON" if duty == 100 else "FAN GPIO OFF" if duty == 0 else "FAN GPIO --"
    elif mode in {"auto", "on", "off"}:
        output_known = driver in {"gpio_on_off", "linux_pwm_sysfs"}
        output = "ON" if output_known and duty is not None and duty > 0 else "OFF" if output_known and duty == 0 else "--"
        if driver == "linux_pwm_sysfs" and duty is not None:
            label = f"FAN AUTO PWM {duty:.0f}%" if mode == "auto" else f"FAN ON PWM {duty:.0f}%" if mode == "on" else f"FAN OFF PWM {duty:.0f}%"
        else:
            label = "FAN ON" if mode == "on" else "FAN OFF" if mode == "off" else f"FAN AUTO {output}"
    else:
        label = "FAN --"
    if failsafe:
        label += "!"
    color = ERROR if error or failsafe else WARNING if over_target else ACCENT
    canvas.text(region.x, region.y + 3, label, color, scale=2)
    canvas.rule(region.bottom, RULE)


def draw_system_charts(canvas: Canvas, snapshot: dict[str, object], layout: ScreenLayout = DEFAULT_LAYOUT) -> None:
    region = layout.system
    canvas.rectangle(region.x, region.y, region.width, region.height, BACKGROUND)
    canvas.text(region.x, region.y, "HOST / 120S", ACCENT)
    host = _mapping(snapshot.get("host"))
    histories = _mapping(snapshot.get("history"))
    specs = (
        ("CPU", "cpu_percent", "%", 2.0, _number(host.get("cpu_percent"))),
        ("TEMP", "temperature_c", "°C", 0.5, _number(host.get("temperature_c"))),
        ("RAM", "memory_percent", "%", 2.0, _number(host.get("memory_percent"))),
        ("LOAD1", "load_1m", "", 0.2, _number(host.get("load_1m"))),
    )
    for rect, (label, key, unit, minimum_span, current) in zip(layout.charts, specs, strict=True):
        value = (
            _compact_load(current)
            if key == "load_1m"
            else _compact_metric(current, unit, max_chars=rect.width // 12)
        )
        raw = histories.get(key)
        buckets = tuple(
            HistoryBucket(
                _number(_mapping(item).get("minimum")),
                _number(_mapping(item).get("maximum")),
                _mapping(item).get("gap") is True,
            )
            for item in raw
        ) if isinstance(raw, list) else ()
        values = [value for bucket in buckets for value in (bucket.minimum, bucket.maximum) if value is not None]
        if current is not None:
            values.append(current)
        display_range = robust_display_range(values, minimum_span=minimum_span)
        low_high = _extrema_label(display_range, decimals=2 if key == "load_1m" else 1)
        room = rect.width - (len(label) + 1) * GLYPH_ADVANCE
        if len(low_high) * GLYPH_ADVANCE > room:
            low_high = _extrema_label(display_range, decimals=0)
        if len(low_high) * GLYPH_ADVANCE > room:
            low_high = low_high.split(" ", 1)[1]  # keep the high mark when both cannot fit
        # Three separate bands: label + range on one line, value, then the trend.
        canvas.text(rect.x, rect.y, label, SECONDARY)
        canvas.text(rect.right - len(low_high) * GLYPH_ADVANCE, rect.y, low_high, SECONDARY)
        canvas.text(rect.x, rect.y + 10, value, FOREGROUND, scale=2)
        graph = Rect(rect.x, rect.y + 28, rect.width, 20)
        draw_sparkline(canvas, graph, buckets, minimum=display_range.minimum,
                       maximum=display_range.maximum, color=ACCENT)
        _draw_clipped_extrema(canvas, graph, display_range)
    left, right, lower_left, _ = layout.charts
    canvas.line(right.x - 4, left.y, right.x - 4, lower_left.bottom, RULE)
    canvas.line(region.x, lower_left.y - 4, region.right - 1, lower_left.y - 4, RULE)


def draw_footer(canvas: Canvas, snapshot: dict[str, object], layout: ScreenLayout = DEFAULT_LAYOUT) -> None:
    region = layout.footer
    canvas.rectangle(region.x, region.y, region.width, region.height, BACKGROUND)
    imu = _mapping(snapshot.get("imu"))
    attitude = _mapping(imu.get("attitude"))
    quality = attitude.get("quality")
    warnings = []
    if snapshot.get("undervoltage") is True:
        warnings.append("UV")
    if snapshot.get("fan_failsafe") is True or snapshot.get("fan_output_error") is True:
        warnings.append("FAN!")
    if quality in {"stale", "uncalibrated", "unavailable"}:
        warnings.append(str(quality).upper())
    if quality == "degraded":
        warnings.append("IMU DEG")
    if warnings:
        color = ERROR if "UV" in warnings or "FAN!" in warnings else WARNING
        canvas.text(region.x, region.y + 3, " ".join(warnings), color)


def _mapping(value: object) -> dict[str, object]:
    return value if isinstance(value, dict) else {}


def _extrema_label(display_range: DisplayRange, *, decimals: int) -> str:
    if display_range.actual_minimum is None or display_range.actual_maximum is None:
        return "L-- H--"
    return f"L{_compact_extreme(display_range.actual_minimum, decimals)} H{_compact_extreme(display_range.actual_maximum, decimals)}"


def _compact_extreme(value: float, decimals: int) -> str:
    if abs(value) >= 100_000:
        return _compact_load(value)
    return f"{value:.{decimals}f}"


def _draw_clipped_extrema(canvas: Canvas, rect: Rect, display_range: DisplayRange) -> None:
    """Show small edge chevrons when real extrema sit beyond the robust scale."""
    marker_x = rect.right - 3
    if display_range.clipped_high:
        canvas.line(marker_x - 2, rect.y + 3, marker_x, rect.y, WARNING)
        canvas.line(marker_x, rect.y, marker_x + 2, rect.y + 3, WARNING)
    if display_range.clipped_low:
        canvas.line(marker_x - 2, rect.bottom - 4, marker_x, rect.bottom - 1, WARNING)
        canvas.line(marker_x, rect.bottom - 1, marker_x + 2, rect.bottom - 4, WARNING)


def _number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return float(value)


def _fmt(value: float | None, digits: int, *, signed: bool = False) -> str:
    if value is None:
        return "--"
    return f"{value:+.{digits}f}" if signed else f"{value:.{digits}f}"


def _compact_angle(value: float | None) -> str:
    if value is None:
        return "--"
    magnitude = abs(value)
    if magnitude < 1000:
        return f"{value:+.1f}"
    if magnitude < 100_000:
        return f"{value:+.0f}"
    if magnitude < 1_000_000:
        return f"{value / 1000:+.1f}K"
    return f"{value / 1_000_000:+.1f}M"


def _compact_load(value: float | None) -> str:
    """Keep a load-average reading legible inside a half-width metric tile."""
    if value is None:
        return "--"
    sign = "-" if value < 0 else ""
    magnitude = abs(value)
    if magnitude < 100:
        return f"{value:.1f}"
    if magnitude < 1_000:
        return f"{value:.0f}"
    if magnitude < 1_000_000:
        return f"{sign}{magnitude / 1000:.1f}K"
    if magnitude < 1_000_000_000:
        return f"{sign}{magnitude / 1_000_000:.1f}M"
    return f"{sign}999M+"


def _compact_metric(value: float | None, unit: str, *, max_chars: int = 9) -> str:
    """Bound abnormal host values to a metric tile without hiding saturation."""
    if value is None:
        return "--"
    magnitude = abs(value)
    if magnitude < 1_000:
        return f"{value:.0f}{unit}"
    sign = "-" if value < 0 else ""
    for divisor, suffix in ((1_000, "K"), (1_000_000, "M")):
        scaled = magnitude / divisor
        # Advance the unit when rounding would display 1000.0 of the old unit.
        if scaled < 1_000 and round(scaled, 1) < 1_000:
            compact = f"{sign}{scaled:.1f}{suffix}{unit}"
            if len(compact) <= max_chars:
                return compact
    saturated = f"{sign}999M+{unit}"
    return saturated if len(saturated) <= max_chars else "!"
