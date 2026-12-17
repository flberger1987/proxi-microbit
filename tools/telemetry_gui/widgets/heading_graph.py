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
        self.plot_widget.setBackground(QColor(13, 13, 13))  # #0d0d0d
        self.plot_widget.setTitle("Heading", color='#aaaaaa', size='10pt')

        # Configure axes with gray text
        axis_pen = pg.mkPen(color='#888888')
        self.plot_widget.getAxis('left').setPen(axis_pen)
        self.plot_widget.getAxis('left').setTextPen(pg.mkPen(color='#aaaaaa'))
        self.plot_widget.getAxis('bottom').setPen(axis_pen)
        self.plot_widget.getAxis('bottom').setTextPen(pg.mkPen(color='#aaaaaa'))
        self.plot_widget.setLabel('left', 'Degrees', color='#aaaaaa')
        self.plot_widget.setLabel('bottom', 'Time (s)', color='#aaaaaa')
        self.plot_widget.setYRange(0, 360)
        self.plot_widget.setXRange(-self.history_seconds, 0)

        # Grid
        self.plot_widget.showGrid(x=True, y=True, alpha=0.2)

        # Heading line - hacker green
        self.heading_line = self.plot_widget.plot(
            self.time_data,
            self.heading_data,
            pen=pg.mkPen(color=(0, 255, 65), width=2),  # Hacker green
            name='Heading'
        )

        # Target line (dashed)
        self.target_line = self.plot_widget.plot(
            self.time_data,
            self.target_data,
            pen=pg.mkPen(color=(255, 80, 80), width=2, style=pg.QtCore.Qt.PenStyle.DashLine),
            name='Target'
        )

        layout.addWidget(self.plot_widget)

    def add_sample(self, heading: float, target: Optional[float] = None, timestamp_ms=None):
        """Show device time, including missing packets and 32-bit uptime wrap."""
        elapsed = .05
        if timestamp_ms is not None and self.last_ms is not None:
            elapsed = ((timestamp_ms - self.last_ms) & 0xFFFFFFFF) / 1000
        self.last_ms = timestamp_ms
        self.time_data = np.append(self.time_data - elapsed, 0)
        keep = self.time_data >= -self.history_seconds
        self.time_data = self.time_data[keep][-1000:]
        self.heading_data = np.append(self.heading_data, heading)[keep][-1000:]
        self.target_data = np.append(self.target_data, target if target is not None else np.nan)[keep][-1000:]
        self.heading_line.setData(self.time_data, self.heading_data, connect='finite')
        self.target_line.setData(self.time_data, self.target_data, connect='finite')

    def clear_data(self):
        self.last_ms = None
        self.time_data = self.heading_data = self.target_data = np.array([])
        self.heading_line.clear()
        self.target_line.clear()
