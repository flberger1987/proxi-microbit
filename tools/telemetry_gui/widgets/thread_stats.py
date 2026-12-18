"""
Thread Stats Widget showing CPU and stack usage per thread.

Displays a table with thread statistics.
"""

from PyQt6.QtCore import Qt
from PyQt6.QtGui import QBrush, QColor, QFont
from PyQt6.QtWidgets import (
    QHeaderView,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)


class ThreadStatsWidget(QWidget):
    """Table display for thread statistics."""

    # Thread names (must match firmware)
    THREAD_NAMES = [
        "main",
        "motor",
        "sensor",
        "ble_ctrl",
        "telemetry",
        "audio",
        "ir_sensors",
        "autonav",
        "idle",
    ]

    def __init__(self, parent=None):
        super().__init__(parent)

        self.setMinimumSize(280, 200)

        # Store stats per thread
        self.stats = {}
        for name in self.THREAD_NAMES:
            self.stats[name] = {"cpu": 0.0, "stack": 0}

        self._setup_ui()

    def _setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(5, 5, 5, 5)

        # Create table
        self.table = QTableWidget()
        self.table.setColumnCount(3)
        self.table.setRowCount(len(self.THREAD_NAMES))
        self.table.setHorizontalHeaderLabels(["Thread", "CPU %", "Stack (B)"])

        # Set header style
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        header.setSectionResizeMode(1, QHeaderView.ResizeMode.Fixed)
        header.setSectionResizeMode(2, QHeaderView.ResizeMode.Fixed)
        self.table.setColumnWidth(1, 60)
        self.table.setColumnWidth(2, 60)

        self.table.setColumnWidth(1, 105)
        self.table.setColumnWidth(2, 105)
        self.table.setShowGrid(False)
        self.table.verticalHeader().setDefaultSectionSize(38)
        self.table.setStyleSheet("""
            QTableWidget {background:#121e29; color:#d5e0eb; border:none;}
            QTableWidget::item {padding:6px; border-bottom:1px solid #233545;}
            QHeaderView::section {background:#1d3040;color:#a6bfd3;padding:8px;
                border:none; font-weight:600;}
        """)

        # Initialize rows
        font = QFont("Menlo", 12)
        for row, name in enumerate(self.THREAD_NAMES):
            # Thread name
            item = QTableWidgetItem(name)
            item.setFont(font)
            item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.table.setItem(row, 0, item)

            # CPU %
            item = QTableWidgetItem("--")
            item.setFont(font)
            item.setTextAlignment(
                Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter
            )
            item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.table.setItem(row, 1, item)

            # Stack
            item = QTableWidgetItem("--")
            item.setFont(font)
            item.setTextAlignment(
                Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter
            )
            item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.table.setItem(row, 2, item)

        # Disable selection
        self.table.setSelectionMode(QTableWidget.SelectionMode.NoSelection)
        self.table.setFocusPolicy(Qt.FocusPolicy.NoFocus)

        # Hide vertical header
        self.table.verticalHeader().setVisible(False)

        layout.addWidget(self.table)

    def reset(self):
        for name in self.stats:
            self.stats[name] = {"cpu": 0.0, "stack": 0}
        self._refresh_display()

    def update_thread_stats(
        self, thread_name: str, cpu_percent: float, stack_used: int
    ):
        """Update stats for a single thread."""
        if thread_name not in self.stats:
            return

        self.stats[thread_name] = {"cpu": cpu_percent, "stack": stack_used}

        # Sort and refresh display after each update
        self._refresh_display()

    def _refresh_display(self):
        """Refresh the table sorted by CPU usage (descending)."""
        # Missing threads cannot be counted as idle time. Use only reported data.
        # Sort threads by CPU usage (highest first), but keep idle at bottom
        non_idle = [(n, s) for n, s in self.stats.items() if n != "idle"]
        sorted_threads = sorted(non_idle, key=lambda x: x[1]["cpu"], reverse=True)
        # Add idle at the end
        sorted_threads.append(("idle", self.stats["idle"]))

        for row, (thread_name, stats) in enumerate(sorted_threads):
            cpu_percent = stats["cpu"]
            stack_used = stats["stack"]

            # Thread name
            name_item = self.table.item(row, 0)
            if name_item:
                name_item.setText(thread_name)

            # Update CPU cell
            cpu_item = self.table.item(row, 1)
            if cpu_item:
                if cpu_percent > 0:
                    cpu_item.setText(f"{cpu_percent:.1f}")
                else:
                    cpu_item.setText("--")

                # Color based on CPU usage
                if cpu_percent > 50:
                    cpu_item.setForeground(QBrush(QColor(255, 80, 80)))  # Red
                elif cpu_percent > 20:
                    cpu_item.setForeground(QBrush(QColor(255, 180, 0)))  # Yellow
                elif cpu_percent > 0:
                    cpu_item.setForeground(QBrush(QColor("#5ce2bc")))
                else:
                    cpu_item.setForeground(QBrush(QColor("#8094a6")))  # Gray

            # Update stack cell
            stack_item = self.table.item(row, 2)
            if stack_item:
                if stack_used > 0:
                    stack_item.setText(f"{stack_used}")
                else:
                    stack_item.setText("--")

                stack_item.setForeground(
                    QBrush(QColor("#c5d3e2" if stack_used else "#8094a6"))
                )
