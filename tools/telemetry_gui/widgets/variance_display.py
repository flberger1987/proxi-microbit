"""
Heading Variance Display Widget - Shows rolling 10s heading variance.
"""

import math
from collections import deque

from display_text import Message
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QFont
from PyQt6.QtWidgets import QVBoxLayout, QWidget

from ..i18n import Label


class VarianceDisplayWidget(QWidget):
    """Widget showing real-time heading variance over a rolling window."""

    def __init__(self, window_seconds: float = 10.0, sample_rate: float = 20.0, parent=None):
        super().__init__(parent)
        self.window_ms = int(window_seconds * 1000)
        self.nominal_ms = int(1000/sample_rate)
        self.heading_errors = deque(maxlen=1000)
        self.current_variance = 0.0
        self.current_std = 0.0
        self.sample_count = 0

        self.setMinimumSize(120, 80)
        self._setup_ui()

    def _setup_ui(self):
        """Set up the UI."""
        layout = QVBoxLayout(self)
        layout.setContentsMargins(5, 5, 5, 5)
        layout.setSpacing(2)

        # Title
        title = Label("Heading σ (10s)")
        title.setFont(QFont("Monospace", 8))
        title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        title.setStyleSheet("color: #888888;")
        layout.addWidget(title)

        # Value display
        self.value_label = Label("--")
        self.value_label.setFont(QFont("Monospace", 24, QFont.Weight.Bold))
        self.value_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.value_label.setStyleSheet("color: #888888;")
        layout.addWidget(self.value_label)

        # Sample count
        self.count_label = Label("0 samples")
        self.count_label.setFont(QFont("Monospace", 8))
        self.count_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.count_label.setStyleSheet("color: #555555;")
        layout.addWidget(self.count_label)

    def add_sample(self, heading, target_heading, timestamp_ms=None):
        """Use the last ten seconds of device time, with circular angular errors."""
        if target_heading is None or target_heading < 0:
            self.reset()
            return
        if timestamp_ms is None:
            timestamp_ms = self.heading_errors[-1][0] + self.nominal_ms if self.heading_errors else 0
        while self.heading_errors and ((timestamp_ms - self.heading_errors[0][0]) & 0xFFFFFFFF) >= self.window_ms:
            self.heading_errors.popleft()
        self.heading_errors.append((timestamp_ms, math.radians(heading - target_heading)))
        self.sample_count = len(self.heading_errors)
        self.count_label.setText(Message("{} samples", self.sample_count))
        if self.sample_count < 10:
            self.value_label.setText("--")
            return
        x = sum(math.cos(e) for _, e in self.heading_errors)
        y = sum(math.sin(e) for _, e in self.heading_errors)
        mean = math.atan2(y, x)
        errors = [(math.degrees(e - mean) + 180) % 360 - 180 for _, e in self.heading_errors]
        self.current_variance = sum(e * e for e in errors) / self.sample_count
        self.current_std = math.sqrt(self.current_variance)
        self._update_display()

    def _update_display(self):
        """Update the display with current variance."""
        # Format value
        self.value_label.setText(f"{self.current_std:.1f}°")

        # Color based on quality
        if self.current_std < 2.0:
            color = "#00cc66"  # Green - excellent
        elif self.current_std < 5.0:
            color = "#ffaa00"  # Yellow - good
        elif self.current_std < 10.0:
            color = "#ff6666"  # Orange - acceptable
        else:
            color = "#ff0000"  # Red - poor

        self.value_label.setStyleSheet(f"color: {color};")

    def reset(self):
        """Reset the variance calculation."""
        self.heading_errors.clear()
        self.current_variance = 0.0
        self.current_std = 0.0
        self.sample_count = 0
        self.value_label.setText("--")
        self.value_label.setStyleSheet("color: #888888;")
        self.count_label.setText("0 samples")
