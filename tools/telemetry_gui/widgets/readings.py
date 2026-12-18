"""Small, resizable telemetry instruments. Every number represents a real sample."""

from PyQt6.QtCore import QRectF, Qt
from PyQt6.QtGui import QColor, QFont, QPainter
from PyQt6.QtWidgets import QWidget

from display_text import Reading
from ..i18n import tr
from ..theme import BLUE, INK, MINT, MUTED


def text(
    p, rect, value, size=13, color=INK, bold=False, align=Qt.AlignmentFlag.AlignLeft
):
    font = QFont()
    font.setPixelSize(int(size))
    font.setWeight(QFont.Weight.DemiBold if bold else QFont.Weight.Normal)
    p.setFont(font)
    p.setPen(QColor(color))
    p.drawText(rect, align | Qt.AlignmentFlag.AlignVCenter, value)


def bar(p, x, y, width, color, height=6):
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(QColor(color))
    p.drawRoundedRect(QRectF(x, y, width, height), height / 2, height / 2)


class SignedReadings(QWidget):
    """Horizontal bars with a true zero midpoint and unclipped numeric readings."""

    def __init__(self, names, unit, extent, parent=None):
        super().__init__(parent)
        self.names, self.unit, self.extent = names, unit, extent
        self.setMinimumSize(166, 46 * len(names))
        self.values = None

    def change(self, *values):
        self.values = values
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w = self.width()
        h = min(self.height() / len(self.names), 80)
        for i, caption in enumerate(self.names):
            y = (self.height() - len(self.names) * h) / 2 + i * h
            value = self.values[i] if self.values and self.isEnabled() else None
            line = QRectF(0, y, w, h * 0.62)
            text(p, line, tr(self, caption), 13, MUTED)
            number = "—"
            if value is not None:
                digits = 0 if self.unit == " %" else 1
                number = (
                    tr(self, Reading(f"{value:+.{digits}f}" if value else "0"))
                    + self.unit
                )
            text(
                p,
                line,
                number,
                17,
                INK if value is not None else MUTED,
                True,
                Qt.AlignmentFlag.AlignRight,
            )
            y += h * 0.72
            middle = w / 2
            bar(p, 0, y, w, "#293c4c")
            if value:
                d = max(-1, min(1, value / self.extent)) * middle
                bar(p, middle + min(d, 0), y, abs(d), MINT if i == 0 else BLUE)
            bar(p, middle - 1, y - 3, 2, "#8199af", 12)
