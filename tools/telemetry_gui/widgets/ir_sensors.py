"""Read the same distance and raw reflection as the calibration screen."""

import time

from display_text import Reading
from PyQt6.QtCore import QRectF, Qt
from PyQt6.QtGui import QPainter
from PyQt6.QtWidgets import QWidget

from ..i18n import tr
from ..theme import AMBER, INK, MINT, MUTED, RED
from .readings import bar, text


class IRSensorWidget(QWidget):
    def __init__(self, parent=None, *, setup=None):
        super().__init__(parent)
        self.left_mm = self.right_mm = None
        self.setMinimumSize(362, 85)
        self.setup = setup
        if setup:
            setup.live_views.append(self)

    def update_distances(self, left_mm, right_mm):
        self.left_mm, self.right_mm = left_mm, right_mm
        self.update()

    def refresh(self):
        self.update()

    def level(self, index):
        c = self.setup
        if (
            not self.isEnabled()
            or not c
            or not c.connected
            or c.latest is None
            or c.pending
            or c.fit_busy
            or c.mode is None
            or time.monotonic() - c.raw_time >= 1
            or time.monotonic() - c.received >= 5
        ):
            return "— mV"
        row = c.latest[index]
        if not row[2] or max(row[4:7]) >= 4095:
            return tr(self, "ADC prüfen")
        return tr(self, Reading(f"{row[8]:.2f} mV"))

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = (self.width() - 30) / 2, min(self.height(), 130)
        limit = self.setup.max_mm if self.setup else 500
        for i, (name, mm) in enumerate(
            (("Links", self.left_mm), ("Rechts", self.right_mm))
        ):
            x = i * (w + 30)
            y = (self.height() - h) / 2
            line = QRectF(x, y, w, h * 0.24)
            text(p, line, tr(self, name), 13, MUTED)
            text(p, line, self.level(i), 13, MUTED, False, Qt.AlignmentFlag.AlignRight)
            valid = self.isEnabled() and mm is not None and 100 <= mm <= limit
            color = MUTED
            value = "—"
            if valid:
                color = RED if mm <= 250 else AMBER if mm < 400 else MINT
                value = (
                    tr(self, Reading(f"{mm / 10:.1f}"))
                    + " cm"
                    + ("*" if mm in (100, limit) else "")
                )
            text(
                p,
                QRectF(x, y + h * 0.23, w, h * 0.57),
                value,
                min(34, h * 0.34),
                INK if valid else MUTED,
                True,
            )
            bar(p, x, y + h * 0.86, w, "#293c4c", 7)
            if valid:
                bar(p, x, y + h * 0.86, w * mm / limit, color, 7)
