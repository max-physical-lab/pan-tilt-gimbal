"""Single source of truth for the portrait ST7789 layout."""

from dataclasses import dataclass

from gimbalctl.display.canvas import Rect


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
        return Rect(self.margin, 181, self.width - 2 * self.margin, 119)

    @property
    def footer(self) -> Rect:
        return Rect(self.margin, 303, self.width - 2 * self.margin, 14)

    @property
    def charts(self) -> tuple[Rect, Rect, Rect, Rect]:
        gap_x, gap_y = 8, 5
        column_width = (self.width - 2 * self.margin - gap_x) // 2
        row_height = 50
        left = self.margin
        right = self.width - self.margin - column_width
        top = self.system.y + 13
        bottom = top + row_height + gap_y
        return (
            Rect(left, top, column_width, row_height),
            Rect(right, top, column_width, row_height),
            Rect(left, bottom, column_width, row_height),
            Rect(right, bottom, column_width, row_height),
        )


DEFAULT_LAYOUT = ScreenLayout()
