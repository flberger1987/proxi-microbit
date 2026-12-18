"""
Log Analysis Widget - Analyze recorded telemetry CSV files.
"""

from html import escape
from pathlib import Path

import matplotlib
import numpy as np
from dance_sync import duty
import pandas as pd
from display_text import Message, Reading
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from matplotlib.ticker import FuncFormatter
from PyQt6.QtCore import Qt, QSignalBlocker
from PyQt6.QtWidgets import (
    QFileDialog,
    QHBoxLayout,
    QSplitter,
    QFrame,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from ..theme import symbol
from ..i18n import Button, Combo, Group, Label, tr

# Plot palette
ACCENT = "#5ce2bc"

# Dark theme for matplotlib
DARK_STYLE = {
    "figure.facecolor": "#0b1118",
    "axes.facecolor": "#121e29",
    "axes.edgecolor": "#415467",  # Light gray border
    "axes.labelcolor": "#a3b6c8",  # Light gray labels
    "axes.titlecolor": "#5ce2bc",
    "xtick.color": "#a3b6c8",  # Light gray ticks
    "ytick.color": "#a3b6c8",  # Light gray ticks
    "xtick.labelcolor": "#a3b6c8",  # Light gray tick labels
    "ytick.labelcolor": "#a3b6c8",  # Light gray tick labels
    "text.color": "#c5d3e2",
    "grid.color": "#293c4c",
    "grid.alpha": 0.5,
    "legend.facecolor": "#121e29",
    "legend.edgecolor": "#415467",  # Light gray legend border
    "legend.labelcolor": "#c5d3e2",
}


class LogAnalysisWidget(QWidget):
    """Widget for analyzing recorded telemetry logs."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.df = None
        self.current_file = None
        self._error = None
        self._setup_ui()

    def _setup_ui(self):
        """Set up the UI."""
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        # Header with file selection
        header = self._create_header()
        layout.addWidget(header)

        # Splitter for plots and stats
        splitter = QSplitter(Qt.Orientation.Horizontal)

        # Left: Plots
        plot_widget = QWidget()
        plot_widget.setStyleSheet("background-color: #0b1118;")
        plot_layout = QVBoxLayout(plot_widget)
        plot_layout.setContentsMargins(0, 0, 0, 0)

        # Create matplotlib figure with dark background
        self.figure = Figure(figsize=(10, 8), dpi=100, facecolor="#0b1118")
        self.canvas = FigureCanvas(self.figure)
        self.canvas.setStyleSheet("background-color: #0b1118;")
        plot_layout.addWidget(self.canvas)

        splitter.addWidget(plot_widget)

        # Right: Statistics
        stats_widget = QWidget()
        stats_layout = QVBoxLayout(stats_widget)
        stats_layout.setContentsMargins(5, 5, 5, 5)

        stats_group = Group("Statistics")
        stats_group_layout = QVBoxLayout(stats_group)
        self.stats_text = QTextEdit()
        self.stats_text.setReadOnly(True)
        self.stats_text.setMinimumWidth(196)
        self.stats_text.setStyleSheet("""
            QTextEdit {
                background-color: #121e29;
                color: #c5d3e2;
                border: 1px solid #223343;
                border-radius: 5px;
            }
        """)
        stats_group_layout.addWidget(self.stats_text)
        stats_layout.addWidget(stats_group)

        splitter.addWidget(stats_widget)
        splitter.setSizes([800, 260])

        self.splitter = splitter
        splitter.hide()
        layout.addWidget(splitter, 1)
        self.empty = QFrame()
        self.empty.setObjectName("surface")
        blank = QVBoxLayout(self.empty)
        blank.setSpacing(14)
        blank.addStretch()
        blank.addWidget(symbol("log", size=40), 0, Qt.AlignmentFlag.AlignCenter)
        title = Label("Aufnahme auswerten")
        title.setStyleSheet("font-size:21px;color:#edf4fa;font-weight:600;")
        blank.addWidget(title, 0, Qt.AlignmentFlag.AlignCenter)
        self.empty_text = Label()
        self.empty_text.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.empty_text.setWordWrap(True)
        blank.addWidget(self.empty_text)
        self.open_file = Button("CSV öffnen")
        self.open_file.setProperty("primary", True)
        self.open_file.clicked.connect(self._on_browse)
        blank.addWidget(self.open_file, 0, Qt.AlignmentFlag.AlignCenter)
        blank.addStretch()
        layout.addWidget(self.empty, 1)
        self.empty_text.setText(
            "Oben eine Aufnahme auswählen oder eine CSV-Datei vom Mac öffnen."
        )

    def _create_header(self) -> QWidget:
        """Create the header with file selection."""
        header = QWidget()
        layout = QHBoxLayout(header)
        layout.setContentsMargins(0, 0, 0, 0)

        # Recent files dropdown
        layout.addWidget(Label("Log File:"))
        self.file_combo = Combo()
        self.file_combo.setMinimumWidth(240)
        self.file_combo.setSizeAdjustPolicy(
            Combo.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        self.file_combo.currentIndexChanged.connect(self._on_file_selected)
        layout.addWidget(self.file_combo, 1)

        # Browse button
        browse_btn = Button("Browse...")
        browse_btn.clicked.connect(self._on_browse)
        layout.addWidget(browse_btn)

        # Refresh button
        refresh_btn = Button("↻ Refresh")
        refresh_btn.clicked.connect(self._refresh_file_list)
        layout.addWidget(refresh_btn)

        # Export button
        self.export_btn = Button("📷 Export PNG")
        self.export_btn.setEnabled(False)
        self.export_btn.clicked.connect(self._on_export)
        layout.addWidget(self.export_btn)

        return header

    def _refresh_file_list(self):
        """Refresh the list of available log files."""
        self.file_combo.clear()
        self.file_combo.addItem("-- Select a log file --", None)

        # Search in current directory and tools directory
        search_paths = [
            Path.cwd(),
            Path(__file__).parent.parent.parent,  # tools/
            Path(__file__).resolve().parents[3],  # repository root
        ]

        found_files = set()
        for search_path in search_paths:
            if search_path.exists():
                for f in search_path.glob("*_telemetrie.csv"):
                    if f not in found_files:
                        found_files.add(f)

        # Sort by modification time (newest first)
        sorted_files = sorted(
            found_files, key=lambda x: x.stat().st_mtime, reverse=True
        )

        for f in sorted_files[:20]:  # Limit to 20 most recent
            # Extract timestamp from filename
            name = f.name
            size_kb = f.stat().st_size / 1024
            self.file_combo.addItem(f"{name} ({size_kb:.1f} KB)", str(f))

    def _on_browse(self):
        """Open file browser to select a log file."""
        filename, _ = QFileDialog.getOpenFileName(
            self,
            tr(self, "Select Telemetry Log"),
            str(Path.cwd()),
            tr(self, "CSV Files (*.csv);;All Files (*)"),
        )
        if filename:
            self._load_and_analyze(filename)

    def _on_file_selected(self, index: int):
        """Handle file selection from dropdown."""
        if index <= 0:
            return

        filepath = self.file_combo.itemData(index)
        if filepath:
            self._load_and_analyze(filepath)

    def _load_and_analyze(self, filepath: str):
        """Load and analyze a telemetry log file."""
        try:
            self.df = pd.read_csv(filepath)
            self.current_file = Path(filepath)

            if self.df.empty:
                raise ValueError("No telemetry samples")
            # Leave gaps in plots and exclude stale observations from statistics.
            for flag, names in (
                ("heading_stale", ["heading", "yaw_rate"]),
                ("ir_stale", ["ir_left_mm", "ir_right_mm"]),
            ):
                if flag in self.df:
                    mask = (
                        self.df[flag].astype(str).str.lower().isin(["1", "true", "1.0"])
                    )
                    for name in names:
                        if name in self.df:
                            self.df[name] = self.df[name].astype(float).mask(mask)
            delta = self.df["timestamp_ms"].astype("int64").diff().fillna(0)
            delta = delta.where(delta >= -(2**31), delta + 2**32)
            self.df["time_s"] = delta.clip(lower=0).cumsum() / 1000

            with matplotlib.rc_context(DARK_STYLE):
                self._update_plots()
            self._update_statistics()
            self._error = None
            self.export_btn.setEnabled(True)
            self.empty.hide()
            self.splitter.show()

        except Exception as e:
            self.df = self.current_file = None
            self.splitter.hide()
            self.empty.show()
            self._error = Message("Error loading file:\n{}", e)
            self.empty_text.setText(self._error)
            self.stats_text.setPlainText(tr(self, self._error))
            self.export_btn.setEnabled(False)

    def translate_log(self):
        if self._error:
            self.empty_text.setText(self._error)
            self.stats_text.setPlainText(tr(self, self._error))
        elif self.df is not None:
            with matplotlib.rc_context(DARK_STYLE):
                self._update_plots()
            self._update_statistics()

    def _update_plots(self):
        """Update the matplotlib plots."""
        if self.df is None:
            return

        self.figure.clear()
        self.figure.set_facecolor("#0b1118")

        # Filter for autonomous mode
        df = self.df
        autonav = df[
            df["nav_state"].isin(
                [
                    "HEADING_HOLD",
                    "TURNING",
                    "SCANNING",
                    "CHECKING",
                    "SETTLING",
                    "VERIFYING",
                    "PROBING",
                    "BLOCKED",
                    "SURVEYED",
                ]
            )
        ].copy()

        # Use full data if no autonomous data
        if len(autonav) < 10:
            autonav = df.copy()
            title_suffix = " (Full Session)"
        else:
            title_suffix = " (Autonomous)"

        time = autonav["time_s"]

        # Create 4 subplots
        axes = self.figure.subplots(4, 1, sharex=True)
        self.figure.subplots_adjust(
            hspace=0.3, left=0.115, right=0.97, top=0.91, bottom=0.12
        )

        # Title
        filename = self.current_file.stem if self.current_file else "Unknown"
        if len(filename) > 42:
            filename = filename[:39] + "…"
        self.figure.suptitle(
            tr(self, Message("Telemetry Analysis: {}{}", filename, title_suffix)),
            fontsize=10,
            color=ACCENT,
        )

        # Helper to style axes
        def style_ax(ax):
            ax.set_facecolor("#121e29")
            for spine in ax.spines.values():
                spine.set_color("#415467")
            ax.tick_params(colors="#a3b6c8", labelsize=8)
            ax.yaxis.label.set_size(8)
            ax.xaxis.label.set_size(8)
            ax.xaxis.label.set_color("#a3b6c8")
            ax.yaxis.label.set_color("#a3b6c8")

        # Plot 1: Heading vs Target
        ax1 = axes[0]
        actual = autonav["heading"].to_numpy(dtype=float, copy=True)
        ok = np.isfinite(actual)
        actual[ok] = np.degrees(np.unwrap(np.radians(actual[ok])))
        ax1.plot(time, actual, "#5ce2bc", label=tr(self, "Heading"), linewidth=1)
        ax1.yaxis.set_major_formatter(FuncFormatter(lambda d, _: f"{d % 360:g}"))
        if "target_heading" in autonav:
            target = autonav["target_heading"].where(autonav["target_heading"] >= 0)
            if target.notna().any():
                projected = actual + (target - actual + 180) % 360 - 180
                ax1.plot(
                    time,
                    projected,
                    "#ffbf73",
                    linestyle="--",
                    label=tr(self, "Target"),
                    linewidth=1,
                )
        ax1.set_ylabel(tr(self, "Heading (°)"))
        ax1.legend(
            loc="upper right",
            fontsize=8,
            facecolor="#121e29",
            edgecolor="#415467",
            labelcolor="#c5d3e2",
        )
        ax1.grid(True, alpha=0.3)
        style_ax(ax1)

        # Plot 2: Heading Error
        ax2 = axes[1]
        if "target_heading" in autonav.columns:
            if target.notna().any():
                heading_error = autonav["heading"] - target
                heading_error = (heading_error + 180) % 360 - 180
                ax2.plot(time, heading_error, "#5ce2bc", linewidth=1)
                ax2.axhline(0, color="#ff6666", linestyle="--", linewidth=0.5)
                ax2.axhline(2, color="#ffaa00", linestyle=":", linewidth=0.5, alpha=0.7)
                ax2.axhline(
                    -2, color="#ffaa00", linestyle=":", linewidth=0.5, alpha=0.7
                )

                # Add sigma annotation
                sigma = heading_error.std()
                if pd.isna(sigma):
                    sigma = 0.0 if len(heading_error.dropna()) == 1 else float("nan")
                ax2.text(
                    0.02,
                    0.95,
                    f"σ = {sigma:.2f}°" if pd.notna(sigma) else "σ —",
                    transform=ax2.transAxes,
                    fontsize=9,
                    color="#c5d3e2",
                    verticalalignment="top",
                    bbox=dict(
                        boxstyle="round", facecolor="#223343", edgecolor="#415467"
                    ),
                )
        ax2.set_ylabel(tr(self, "Error (°)"))
        low, high = ax2.get_ylim()
        ax2.set_ylim(min(-15, low), max(15, high))
        ax2.grid(True, alpha=0.3)
        style_ax(ax2)

        # Plot 3: Motor Angular + Yaw Rate
        ax3 = axes[2]
        ax3.plot(
            time,
            autonav["motor_angular"].map(duty, na_action="ignore"),
            "#78c5ff",
            linewidth=1,
            label=tr(self, "Motor Angular %"),
        )
        ax3.plot(
            time,
            autonav["yaw_rate"],
            "#5ce2bc",
            linewidth=0.8,
            alpha=0.7,
            label=tr(self, "Yaw Rate °/s"),
        )
        ax3.axhline(0, color="#ff6666", linestyle="--", linewidth=0.5)
        ax3.set_ylabel(tr(self, "Motor % / Rate"))
        ax3.legend(
            loc="upper right",
            fontsize=8,
            facecolor="#121e29",
            edgecolor="#415467",
            labelcolor="#c5d3e2",
        )
        ax3.grid(True, alpha=0.3)
        style_ax(ax3)

        # Plot 4: Roll/Pitch (Tilt)
        ax4 = axes[3]
        ax4.plot(
            time,
            autonav["roll"],
            "#ff6666",
            linewidth=1,
            alpha=0.8,
            label=tr(self, "Roll"),
        )
        ax4.plot(
            time,
            autonav["pitch"],
            "#5ce2bc",
            linewidth=1,
            alpha=0.8,
            label=tr(self, "Pitch"),
        )
        ax4.axhline(0, color="#415467", linestyle="--", linewidth=0.5)
        ax4.set_ylabel(tr(self, "Tilt (°)"))
        ax4.set_xlabel(tr(self, "Time (s)"))
        ax4.legend(
            loc="upper right",
            fontsize=8,
            facecolor="#121e29",
            edgecolor="#415467",
            labelcolor="#c5d3e2",
        )
        ax4.grid(True, alpha=0.3)
        style_ax(ax4)

        self.canvas.draw()

    def _update_statistics(self):
        """Update the statistics text."""
        if self.df is None:
            return

        df = self.df
        autonav = df[
            df["nav_state"].isin(
                [
                    "HEADING_HOLD",
                    "TURNING",
                    "SCANNING",
                    "CHECKING",
                    "SETTLING",
                    "VERIFYING",
                    "PROBING",
                    "BLOCKED",
                    "SURVEYED",
                ]
            )
        ]
        heading_hold = df[df["nav_state"] == "HEADING_HOLD"]
        # HTML keeps long translations wrapped and the numeric column aligned.
        content = []

        def section(title, rows):
            content.append(
                '<p style="color:#62dfba;font-weight:600">'
                + escape(tr(self, title))
                + '</p><table width="100%" cellspacing="5">'
            )
            for name, value in rows:
                content.append(
                    '<tr><td style="color:#a7bbce">'
                    + escape(tr(self, name))
                    + '</td><td align="right" style="color:#edf4fa">'
                    + escape(tr(self, value))
                    + "</td></tr>"
                )
            content.append("</table>")

        def number(x, unit="", digits=1):
            return Reading(f"{x:.{digits}f}{unit}") if pd.notna(x) else "—"

        duration = df["time_s"].max()
        rate = (len(df) - 1) / duration if duration else None
        section(
            "Aufnahme",
            [
                ("Dauer", number(duration, " s")),
                ("Messwerte", str(len(df))),
                ("Datenrate", number(rate, " Hz")),
            ],
        )
        counts = autonav["nav_state"].value_counts()
        section(
            "Automatik",
            [("Anteil", number(100 * len(autonav) / len(df), " %"))]
            + [(key, str(n)) for key, n in counts.items() if n],
        )
        if len(heading_hold) > 10:
            if "target_heading" in df:
                valid = heading_hold.loc[heading_hold["target_heading"] >= 0]
                error = (
                    (valid["heading"] - valid["target_heading"] + 180) % 360 - 180
                ).dropna()
                if len(error):
                    section(
                        "Kursabweichung",
                        [
                            ("Mittelwert", number(error.mean(), "°", 2)),
                            ("Streuung", number(error.std(), "°", 2)),
                            ("Maximum", number(error.abs().max(), "°", 2)),
                        ],
                    )
            for title, field, unit in (
                ("Roll", "roll", "°"),
                ("Pitch", "pitch", "°"),
                ("Drehrate", "yaw_rate", "°/s"),
                ("Drehmotor", "motor_angular", " %"),
            ):
                data = heading_hold[field]
                if field == "motor_angular":
                    data = data.map(duty, na_action="ignore")
                section(
                    title,
                    [
                        ("Mittelwert", number(data.mean(), unit)),
                        ("Streuung", number(data.std(), unit)),
                    ],
                )
        self.stats_text.setHtml("".join(content))

    def _on_export(self):
        """Export the current plot to PNG."""
        if self.current_file is None:
            return

        # Default filename based on log file
        default_name = self.current_file.stem + "_analysis.png"
        default_path = self.current_file.parent / default_name

        filename, _ = QFileDialog.getSaveFileName(
            self,
            tr(self, "Export Analysis"),
            str(default_path),
            tr(self, "PNG Images (*.png);;All Files (*)"),
        )

        if filename:
            self.figure.savefig(
                filename, dpi=150, facecolor="#0b1118", edgecolor="none"
            )

    def showEvent(self, event):
        """Called when the widget is shown."""
        super().showEvent(event)
        # Refresh the choices without reopening the current recording.
        with QSignalBlocker(self.file_combo):
            self._refresh_file_list()
            if self.current_file:
                index = self.file_combo.findData(str(self.current_file))
                if index < 0:
                    index = self.file_combo.count()
                    self.file_combo.addItem(
                        self.current_file.name, str(self.current_file)
                    )
                self.file_combo.setCurrentIndex(index)
