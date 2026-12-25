"""Small clipped RGB canvas and primitives for the 240x320 TFT renderer."""

from __future__ import annotations

from dataclasses import dataclass


Color = tuple[int, int, int]
BACKGROUND: Color = (7, 11, 20)
RULE: Color = (41, 54, 76)


@dataclass(frozen=True, slots=True)
class Rect:
    x: int
    y: int
    width: int
    height: int

    @property
    def right(self) -> int:
        return self.x + self.width

    @property
    def bottom(self) -> int:
        return self.y + self.height

    @property
    def area(self) -> int:
        return max(0, self.width) * max(0, self.height)

    def clipped(self, width: int, height: int) -> Rect | None:
        x1, y1 = max(0, self.x), max(0, self.y)
        x2, y2 = min(width, self.right), min(height, self.bottom)
        return Rect(x1, y1, x2 - x1, y2 - y1) if x1 < x2 and y1 < y2 else None

    def union(self, other: Rect) -> Rect:
        x1, y1 = min(self.x, other.x), min(self.y, other.y)
        x2, y2 = max(self.right, other.right), max(self.bottom, other.bottom)
        return Rect(x1, y1, x2 - x1, y2 - y1)


FONT_5X7: dict[str, tuple[str, ...]] = {
    "A": ("01110", "10001", "10001", "11111", "10001", "10001", "10001"),
    "B": ("11110", "10001", "10001", "11110", "10001", "10001", "11110"),
    "C": ("01111", "10000", "10000", "10000", "10000", "10000", "01111"),
    "D": ("11110", "10001", "10001", "10001", "10001", "10001", "11110"),
    "E": ("11111", "10000", "10000", "11110", "10000", "10000", "11111"),
    "F": ("11111", "10000", "10000", "11110", "10000", "10000", "10000"),
    "G": ("01111", "10000", "10000", "10111", "10001", "10001", "01111"),
    "H": ("10001", "10001", "10001", "11111", "10001", "10001", "10001"),
    "I": ("01110", "00100", "00100", "00100", "00100", "00100", "01110"),
    "J": ("00111", "00010", "00010", "00010", "10010", "10010", "01100"),
    "K": ("10001", "10010", "10100", "11000", "10100", "10010", "10001"),
    "L": ("10000", "10000", "10000", "10000", "10000", "10000", "11111"),
    "M": ("10001", "11011", "10101", "10101", "10001", "10001", "10001"),
    "N": ("10001", "11001", "10101", "10011", "10001", "10001", "10001"),
    "O": ("01110", "10001", "10001", "10001", "10001", "10001", "01110"),
    "P": ("11110", "10001", "10001", "11110", "10000", "10000", "10000"),
    "Q": ("01110", "10001", "10001", "10001", "10101", "10010", "01101"),
    "R": ("11110", "10001", "10001", "11110", "10100", "10010", "10001"),
    "S": ("01111", "10000", "10000", "01110", "00001", "00001", "11110"),
    "T": ("11111", "00100", "00100", "00100", "00100", "00100", "00100"),
    "U": ("10001", "10001", "10001", "10001", "10001", "10001", "01110"),
    "V": ("10001", "10001", "10001", "10001", "10001", "01010", "00100"),
    "W": ("10001", "10001", "10001", "10101", "10101", "10101", "01010"),
    "X": ("10001", "10001", "01010", "00100", "01010", "10001", "10001"),
    "Y": ("10001", "10001", "01010", "00100", "00100", "00100", "00100"),
    "Z": ("11111", "00001", "00010", "00100", "01000", "10000", "11111"),
    "0": ("01110", "10001", "10011", "10101", "11001", "10001", "01110"),
    "1": ("00100", "01100", "00100", "00100", "00100", "00100", "01110"),
    "2": ("01110", "10001", "00001", "00010", "00100", "01000", "11111"),
    "3": ("11110", "00001", "00001", "01110", "00001", "00001", "11110"),
    "4": ("00010", "00110", "01010", "10010", "11111", "00010", "00010"),
    "5": ("11111", "10000", "10000", "11110", "00001", "00001", "11110"),
    "6": ("01110", "10000", "10000", "11110", "10001", "10001", "01110"),
    "7": ("11111", "00001", "00010", "00100", "01000", "01000", "01000"),
    "8": ("01110", "10001", "10001", "01110", "10001", "10001", "01110"),
    "9": ("01110", "10001", "10001", "01111", "00001", "00001", "01110"),
    "-": ("00000", "00000", "00000", "11111", "00000", "00000", "00000"),
    "+": ("00000", "00100", "00100", "11111", "00100", "00100", "00000"),
    ".": ("00000", "00000", "00000", "00000", "00000", "00110", "00110"),
    ":": ("00000", "00110", "00110", "00000", "00110", "00110", "00000"),
    "/": ("00001", "00010", "00010", "00100", "01000", "01000", "10000"),
    "%": ("11001", "11010", "00100", "01000", "10110", "00110", "00000"),
    "°": ("00110", "01001", "01001", "00110", "00000", "00000", "00000"),
    "?": ("01110", "10001", "00001", "00010", "00100", "00000", "00100"),
    "!": ("00100", "00100", "00100", "00100", "00100", "00000", "00100"),
}


def _glyph_runs(glyph: tuple[str, ...]) -> tuple[tuple[int, int, int], ...]:
    """Horizontal runs of lit pixels as (row, first column, length)."""
    runs = []
    for row_index, row in enumerate(glyph):
        column = 0
        while column < len(row):
            if row[column] != "1":
                column += 1
                continue
            start = column
            while column < len(row) and row[column] == "1":
                column += 1
            runs.append((row_index, start, column - start))
    return tuple(runs)


_GLYPH_RUNS = {char: _glyph_runs(glyph) for char, glyph in FONT_5X7.items()}


class Canvas:
    def __init__(self, width: int, height: int, background: Color = BACKGROUND) -> None:
        if width <= 0 or height <= 0:
            raise ValueError("canvas dimensions must be positive")
        self.width = width
        self.height = height
        self.rgb = bytearray(background * (width * height))
        self.damage: list[Rect] = []

    def _record(self, rect: Rect | None) -> None:
        if rect is None:
            return
        merged = rect
        retained = self.damage
        for existing in retained:
            if (
                existing.x <= rect.x
                and existing.y <= rect.y
                and rect.right <= existing.right
                and rect.bottom <= existing.bottom
            ):
                return
        while True:
            remaining: list[Rect] = []
            overlaps = False
            for existing in retained:
                if (
                    merged.x <= existing.right
                    and existing.x <= merged.right
                    and merged.y <= existing.bottom
                    and existing.y <= merged.bottom
                ):
                    merged = merged.union(existing)
                    overlaps = True
                else:
                    remaining.append(existing)
            retained = remaining
            if not overlaps:
                break
        self.damage = [*retained, merged]

    def _fill(self, x: int, y: int, width: int, height: int, color: Color) -> Rect | None:
        """Paint the clipped rectangle without recording damage; returns what was painted."""
        x1, y1 = max(0, x), max(0, y)
        x2, y2 = min(self.width, x + width), min(self.height, y + height)
        if x1 >= x2 or y1 >= y2:
            return None
        row = bytes(color) * (x2 - x1)
        rgb, stride = self.rgb, self.width * 3
        start = y1 * stride + x1 * 3
        for _ in range(y1, y2):
            rgb[start : start + len(row)] = row
            start += stride
        return Rect(x1, y1, x2 - x1, y2 - y1)

    def rectangle(self, x: int, y: int, width: int, height: int, color: Color) -> None:
        self._record(self._fill(x, y, width, height, color))

    def text(self, x: int, y: int, value: str, color: Color, scale: int = 1) -> None:
        if scale < 1:
            raise ValueError("text scale must be positive")
        cursor = x
        for char in value.upper():
            for row_index, column, length in _GLYPH_RUNS.get(char, ()):
                self.rectangle(
                    cursor + column * scale, y + row_index * scale, length * scale, scale, color
                )
            cursor += 6 * scale

    def line(self, x1: int, y1: int, x2: int, y2: int, color: Color) -> None:
        clipped = self._clip_line(x1, y1, x2, y2)
        if clipped is None:
            return
        x1, y1, x2, y2 = clipped
        self._record(
            Rect(min(x1, x2), min(y1, y2), abs(x2 - x1) + 1, abs(y2 - y1) + 1).clipped(self.width, self.height)
        )
        pixel = bytes(color)
        rgb, width = self.rgb, self.width
        dx, sx = abs(x2 - x1), 1 if x1 < x2 else -1
        dy, sy = -abs(y2 - y1), 1 if y1 < y2 else -1
        error = dx + dy
        while True:
            offset = (y1 * width + x1) * 3
            rgb[offset : offset + 3] = pixel
            if x1 == x2 and y1 == y2:
                break
            doubled = 2 * error
            if doubled >= dy:
                error += dy
                x1 += sx
            if doubled <= dx:
                error += dx
                y1 += sy

    def _clip_line(self, x1: int, y1: int, x2: int, y2: int) -> tuple[int, int, int, int] | None:
        def code(x: int, y: int) -> int:
            return (1 if x < 0 else 2 if x >= self.width else 0) | (
                4 if y < 0 else 8 if y >= self.height else 0
            )

        first, second = code(x1, y1), code(x2, y2)
        while True:
            if not (first | second):
                return x1, y1, x2, y2
            if first & second:
                return None
            outside = first or second
            if outside & 8:
                x, y = x1 + (x2 - x1) * (self.height - 1 - y1) // (y2 - y1), self.height - 1
            elif outside & 4:
                x, y = x1 + (x2 - x1) * -y1 // (y2 - y1), 0
            elif outside & 2:
                x, y = self.width - 1, y1 + (y2 - y1) * (self.width - 1 - x1) // (x2 - x1)
            else:
                x, y = 0, y1 + (y2 - y1) * -x1 // (x2 - x1)
            if outside == first:
                x1, y1, first = x, y, code(x, y)
            else:
                x2, y2, second = x, y, code(x, y)

    def circle(self, cx: int, cy: int, radius: int, color: Color) -> None:
        if radius < 0:
            raise ValueError("circle radius cannot be negative")
        pixel = bytes(color)
        rgb, width, height = self.rgb, self.width, self.height
        x, y, error = radius, 0, 1 - radius
        while x >= y:
            for px, py in (
                (cx + x, cy + y), (cx + y, cy + x), (cx - y, cy + x), (cx - x, cy + y),
                (cx - x, cy - y), (cx - y, cy - x), (cx + y, cy - x), (cx + x, cy - y),
            ):
                if 0 <= px < width and 0 <= py < height:
                    offset = (py * width + px) * 3
                    rgb[offset : offset + 3] = pixel
            y += 1
            if error < 0:
                error += 2 * y + 1
            else:
                x -= 1
                error += 2 * (y - x) + 1
        # The outline is one connected ring, so its per-pixel damage always merged to this box.
        self._record(Rect(cx - radius, cy - radius, 2 * radius + 1, 2 * radius + 1).clipped(width, height))

    def rule(self, y: int, color: Color = RULE) -> None:
        self.rectangle(8, y, self.width - 16, 1, color)

    def take_damage(self) -> tuple[Rect, ...]:
        damage = tuple(self.damage)
        self.damage.clear()
        return damage
