"""Single source of truth for the portrait ST7789 layout."""

from dataclasses import dataclass

from .canvas import Rect


@dataclass(frozen=True, slots=True)
class ScreenLayout:
    width: int = 240
    height: int = 320
    margin: int = 8

    @property
    def header(self) -> Rect:
        return Rect(0, 0, self.width, 24)

    @property
    def motors(self) -> Rect:
        return Rect(self.margin, 27, self.width - 2 * self.margin, 48)

    @property
    def attitude(self) -> Rect:
        return Rect(self.margin, 79, self.width - 2 * self.margin, 71)

    @property
    def fan(self) -> Rect:
        return Rect(self.margin, 154, self.width - 2 * self.margin, 21)

    @property
    def system(self) -> Rect:
        return Rect(self.margin, 181, self.width - 2 * self.margin, 118)

    @property
    def footer(self) -> Rect:
        return Rect(self.margin, 303, self.width - 2 * self.margin, 14)

    @property
    def charts(self) -> tuple[Rect, Rect, Rect, Rect]:
        chart_x = self.margin + 92
        chart_width = self.width - self.margin - chart_x
        return tuple(Rect(chart_x, y, chart_width, 16) for y in (196, 221, 246, 271))  # type: ignore[return-value]


DEFAULT_LAYOUT = ScreenLayout()
