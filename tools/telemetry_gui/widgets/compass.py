"""Compass rose with separate heading and setpoint markers."""

import math
from PyQt6.QtCore import Qt, QPointF, QRectF
from PyQt6.QtGui import QPainter, QColor, QPen, QPolygonF, QRadialGradient
from PyQt6.QtWidgets import QWidget

from display_text import Reading
from ..i18n import tr
from ..theme import AMBER, MINT, MUTED, INK
from .readings import text


class CompassWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.heading = self.target_heading = None
        self.setMinimumSize(210, 192)

    def update_heading(self, heading, target=None):
        self.heading = heading % 360
        self.target_heading = target % 360 if target is not None else None
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.translate(self.width() / 2, self.height() / 2)
        r = min(self.width(), self.height()) / 2 - 7
        center = Qt.AlignmentFlag.AlignCenter
        active = self.isEnabled() and self.heading is not None
        dial = QRadialGradient(0, 0, r)
        dial.setColorAt(0, QColor("#172d37"))
        dial.setColorAt(1, QColor("#101b25"))
        p.setBrush(dial)
        p.setPen(QPen(QColor("#324757"), 1.2))
        p.drawEllipse(QPointF(), r, r)
        for deg in range(0, 360, 5):
            p.save()
            p.rotate(deg)
            major = deg % 30 == 0
            p.setPen(
                QPen(QColor("#8da6ba" if major else "#435a6b"), 1.8 if major else 1)
            )
            p.drawLine(QPointF(0, -r + 6), QPointF(0, -r + (17 if major else 11)))
            p.restore()
        for i, name in enumerate(("N", "E", "S", "W")):
            angle = i * math.pi / 2
            x, y = (r - 29) * math.sin(angle), -(r - 29) * math.cos(angle)
            text(
                p,
                QRectF(x - 13, y - 12, 26, 24),
                tr(self, name),
                13,
                MINT if i == 0 else MUTED,
                True,
                center,
            )
        if active:
            if self.target_heading is not None:
                p.save()
                p.rotate(self.target_heading)
                p.setPen(QPen(QColor(AMBER), 2))
                p.setBrush(QColor("#192430"))
                p.drawEllipse(QPointF(0, -r + 11), 4.5, 4.5)
                p.restore()
            p.save()
            p.rotate(self.heading)
            p.setPen(
                QPen(QColor(MINT), 3, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
            )
            p.drawArc(QRectF(-r, -r, r * 2, r * 2), 66 * 16, 48 * 16)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor(MINT))
            p.drawPolygon(
                QPolygonF(
                    [
                        QPointF(0, -r + 2),
                        QPointF(6, -r + 18),
                        QPointF(0, -r + 15),
                        QPointF(-6, -r + 18),
                    ]
                )
            )
            p.restore()
        value = tr(self, Reading(f"{self.heading:.1f}°")) if active else "—"
        text(
            p,
            QRectF(-r, -34, 2 * r, 54),
            value,
            min(40, r * 0.285),
            INK if active else MUTED,
            True,
            center,
        )
        caption = tr(self, "Kein Ziel") if active else tr(self, "Keine Daten")
        if active and self.target_heading is not None:
            caption = (
                tr(self, "Target")
                + "  "
                + tr(self, Reading(f"{self.target_heading:.1f}°"))
            )
        text(
            p,
            QRectF(-r, 17, 2 * r, 23),
            caption,
            13,
            AMBER if active and self.target_heading is not None else MUTED,
            False,
            center,
        )
