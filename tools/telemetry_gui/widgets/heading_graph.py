"""
Heading Graph Widget using pyqtgraph.

Shows heading history over time with optional target heading line.
"""

from typing import Optional

import numpy as np
import pyqtgraph as pg
from PyQt6.QtGui import QColor
from PyQt6.QtWidgets import QVBoxLayout, QWidget

from ..i18n import Plot


class HeadingGraphWidget(QWidget):
    """Time-series graph of heading values."""

    def __init__(self, history_seconds: float = 10.0, parent=None):
        super().__init__(parent)

        self.history_seconds = history_seconds
        self.time_data = np.array([])
        self.heading_data = np.array([])
        self.target_data = np.array([])
        self.last_ms = None

        self._setup_ui()

    def _setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        # Configure pyqtgraph for dark theme
        pg.setConfigOptions(antialias=True)

        # Create plot widget with dark background
        self.plot_widget = Plot()
        self.plot_widget.setBackground(QColor("#121e29"))
        self.plot_widget.setMenuEnabled(False)
        self.plot_widget.hideButtons()
        self.plot_widget.setMouseEnabled(x=False, y=False)
        self.plot_widget.setMinimumHeight(98)
        for side in ("left", "bottom"):
            axis = self.plot_widget.getAxis(side)
            axis.setPen(pg.mkPen("#2a4051"))
            axis.setTextPen(pg.mkPen("#96adbf"))
            axis.setStyle(tickLength=0, tickTextOffset=8)
        self.plot_widget.getAxis("left").setWidth(46)
        self.plot_widget.getAxis("left").setTicks(
            [[(d, f"{d}°") for d in (0, 90, 180, 270, 360)]]
        )
        self.plot_widget.getAxis("bottom").setTicks(
            [[(d, f"{d} s") for d in range(-10, 1, 2)]]
        )
        self.plot_widget.setYRange(-8, 368, padding=0)
        self.plot_widget.setXRange(-self.history_seconds - 0.22, 0.22, padding=0)
        self.plot_widget.showGrid(x=True, y=True, alpha=0.28)

        self.heading_line = self.plot_widget.plot(
            self.time_data,
            self.heading_data,
            pen=pg.mkPen(color="#5ce2bc", width=2.3),
            name="Heading",
        )

        # Target line (dashed)
        self.target_line = self.plot_widget.plot(
            self.time_data,
            self.target_data,
            pen=pg.mkPen(
                color="#ffbf73", width=2, style=pg.QtCore.Qt.PenStyle.DashLine
            ),
            name="Target",
        )

        layout.addWidget(self.plot_widget)

    def add_sample(
        self, heading: float, target: Optional[float] = None, timestamp_ms=None
    ):
        """Show device time, including missing packets and 32-bit uptime wrap."""
        elapsed = 0.05
        if timestamp_ms is not None and self.last_ms is not None:
            elapsed = ((timestamp_ms - self.last_ms) & 0xFFFFFFFF) / 1000
        self.last_ms = timestamp_ms
        self.time_data = np.append(self.time_data - elapsed, 0)
        keep = self.time_data >= -self.history_seconds
        self.time_data = self.time_data[keep][-1000:]
        self.heading_data = np.append(self.heading_data, heading)[keep][-1000:]
        self.target_data = np.append(
            self.target_data, target if target is not None else np.nan
        )[keep][-1000:]
        if self.isVisible():
            self.redraw()

    def showEvent(self, event):
        super().showEvent(event)
        self.redraw()

    def redraw(self):
        # Keep north crossings short. Retain the gap for every invalid sample.
        actual = self.heading_data.copy()
        ok = np.isfinite(actual)
        if ok.any():
            actual[ok] = np.degrees(np.unwrap(np.radians(actual[ok])))
        target = actual + (self.target_data - actual + 180) % 360 - 180
        self.heading_line.setData(self.time_data, actual, connect="finite")
        self.target_line.setData(self.time_data, target, connect="finite")
        if not ok.any():
            return
        values = np.concatenate((actual[ok], target[np.isfinite(target)]))
        low, high = float(values.min()), float(values.max())
        step = next(
            (v for v in (10, 15, 30, 45, 60, 90, 120, 180, 240) if high - low <= 4 * v),
            300,
        )
        center = round((low + high) / (2 * step)) * step
        span = center, step
        if span != getattr(self, "_scale", None):
            self._scale = span
            ticks = [
                (d, f"{d % 360}°")
                for d in range(center - 2 * step, center + 3 * step, step)
            ]
            self.plot_widget.getAxis("left").setTicks([ticks])
            self.plot_widget.setYRange(
                center - 2.7 * step, center + 2.7 * step, padding=0
            )

    def clear_data(self):
        self.last_ms = None
        self.time_data = self.heading_data = self.target_data = np.array([])
        self.heading_line.clear()
        self.target_line.clear()
