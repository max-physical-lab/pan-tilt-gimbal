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
        return Rect(0, 0, self.width, 25)

    @property
    def motors(self) -> Rect:
        return Rect(self.margin, 27, self.width - 2 * self.margin, 27)

    @property
    def attitude(self) -> Rect:
        return Rect(self.margin, 58, self.width - 2 * self.margin, 86)

    @property
    def fan(self) -> Rect:
        return Rect(self.margin, 149, self.width - 2 * self.margin, 28)

    @property
    def system(self) -> Rect:
        return Rect(self.margin, 183, self.width - 2 * self.margin, 129)

    @property
    def footer(self) -> Rect:
        return Rect(self.margin, 303, self.width - 2 * self.margin, 14)

    @property
    def charts(self) -> tuple[Rect, Rect, Rect, Rect]:
        chart_x = self.margin + 46
        chart_width = self.width - self.margin - chart_x
        return tuple(Rect(chart_x, y, chart_width, 22) for y in (187, 216, 245, 274))  # type: ignore[return-value]


DEFAULT_LAYOUT = ScreenLayout()
