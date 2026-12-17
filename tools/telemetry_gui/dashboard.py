"""
Telemetry Dashboard - Main Window

PyQt6-based dashboard for visualizing Kosmos Proxi robot telemetry.
"""

import asyncio
import math
import time
from datetime import datetime

from display_text import LANGUAGES, Message, joined
from PyQt6.QtCore import QLocale, QTimer
from PyQt6.QtGui import QFont
from PyQt6.QtWidgets import (
    QComboBox,
    QHBoxLayout,
    QMainWindow,
    QVBoxLayout,
    QWidget,
)

from .ble_bridge import BLEReceiver
from .i18n import Button, Group, Label, StatusBar, Tabs, refresh, tooltip, tr
from .widgets import (
    CompassWidget,
    HeadingGraphWidget,
    IRSensorWidget,
    LogAnalysisWidget,
    MotorOutputWidget,
    OrientationWidget,
    PIDTuningWidget,
    StatusPanelWidget,
    ThreadStatsWidget,
    VarianceDisplayWidget,
    YawRateWidget,
)
from .widgets.dance import DanceWidget
from .widgets.ir_probe import IRProbeWidget
from .widgets.ir_setup import IRModeBar
from .widgets.magnetometer import MagnetometerWidget
from .widgets.radar import RadarWidget
from .widgets.sounds import SoundsWidget
from .widgets.spectrum import SpectrumWidget


class TelemetryLogger:
    """CSV logger for telemetry data."""

    # CSV header matching the console logger format
    CSV_HEADER = (
        "timestamp_ms,roll,pitch,heading,target_heading,yaw_rate,"
        "ir_left_mm,ir_right_mm,motor_linear,motor_angular,"
        "nav_state,autonav_enabled,motors_enabled,"
        "raw_ax,raw_ay,raw_az,raw_mx,raw_my,raw_mz,"
        "pid_kp,pid_ki,pid_kd,pid_imax,pid_dmax,pid_ymax,heading_stale,ir_stale\n"
    )

    def __init__(self):
        self.file = None
        self.virtual = False
        self.filename = None
        self.is_logging = False
        self.packet_count = 0
        self.pid_params = {}  # Only validated reports from this robot.

    def set_pid_params(self, params: dict):
        """Update PID parameters for logging."""
        self.pid_params = params.copy()

    def start(self) -> str:
        """Start logging to a new timestamped CSV file.

        Returns:
            The filename of the created log file.
        """
        timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S-%f")
        prefix = "simulation-" if self.virtual else ""
        self.filename = f"{prefix}{timestamp}_telemetrie.csv"
        self.file = open(self.filename, 'x')
        self.file.write(self.CSV_HEADER)
        self.file.flush()
        self.is_logging = True
        self.packet_count = 0
        return self.filename

    def stop(self) -> int:
        """Stop logging and close the file.

        Returns:
            The number of packets logged.
        """
        if self.file:
            self.file.flush()
            self.file.close()
            self.file = None
        self.is_logging = False
        count = self.packet_count
        return count

    def log_packet(self, pkt: dict):
        """Log a single telemetry packet to CSV."""
        if not self.is_logging or not self.file:
            return

        # Handle target_heading (None -> -1 for CSV)
        target = pkt.get('target_heading')
        target = target if target is not None else -1

        # Get raw sensor data (tuples)
        raw_accel = pkt.get('raw_accel', (0, 0, 0))
        raw_mag = pkt.get('raw_mag', (0, 0, 0))

        # Format the CSV line
        pid = self.pid_params
        line = (
            f"{pkt.get('timestamp_ms', 0)},"
            f"{pkt.get('roll', 0):.1f},{pkt.get('pitch', 0):.1f},"
            f"{pkt.get('heading', 0):.1f},{target:.1f},"
            f"{pkt.get('yaw_rate', 0):.1f},"
            f"{pkt.get('ir_left_mm', 0)},{pkt.get('ir_right_mm', 0)},"
            f"{pkt.get('motor_linear', 0)},{pkt.get('motor_angular', 0)},"
            f"{pkt.get('nav_state_name', 'UNKNOWN')},"
            f"{int(pkt.get('autonav_enabled', False))},"
            f"{int(pkt.get('motors_enabled', False))},"
            f"{raw_accel[0]},{raw_accel[1]},{raw_accel[2]},"
            f"{raw_mag[0]},{raw_mag[1]},{raw_mag[2]},"
            f"{pid.get('kp', math.nan):.2f},{pid.get('ki', math.nan):.3f},{pid.get('kd', math.nan):.2f},"
            f"{pid.get('i_max', math.nan):.1f},{pid.get('d_max', math.nan):.1f},{pid.get('yaw_max', math.nan):.1f},"
            f"{int(pkt.get('heading_stale', False))},{int(pkt.get('ir_stale', False))}\n"
        )
        self.file.write(line)
        self.packet_count += 1

        # Flush every 20 packets (~1 second at 20Hz)
        if self.packet_count % 20 == 0:
            self.file.flush()


# Hacker Green accent color
ACCENT_COLOR = "#00ff41"  # Matrix green
ACCENT_DARK = "#00cc33"   # Dimmed green

# Dark theme stylesheet
DARK_STYLESHEET = """
QMainWindow {
    background-color: #0d0d0d;
}
QWidget {
    background-color: #0d0d0d;
    color: #cccccc;
}
QGroupBox {
    border: 1px solid #2a2a2a;
    border-radius: 5px;
    margin-top: 10px;
    padding-top: 10px;
    font-weight: bold;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 5px;
    color: #00ff41;
}
QStatusBar {
    background-color: #0a0a0a;
    color: #cccccc;
    border-top: 1px solid #2a2a2a;
}
QLabel {
    color: #cccccc;
}
QPushButton#recordButton {
    background-color: #3c3c3c;
    border: 2px solid #555555;
    border-radius: 5px;
    padding: 5px 15px;
    color: #cccccc;
    font-weight: bold;
}
QPushButton#recordButton:hover {
    background-color: #4a4a4a;
    border-color: #666666;
}
QPushButton#recordButton:checked {
    background-color: #8b0000;
    border-color: #ff4444;
    color: #ffffff;
}
QPushButton#recordButton:checked:hover {
    background-color: #a00000;
}
QTabWidget::pane {
    border: 1px solid #2a2a2a;
    border-radius: 5px;
    background-color: #0d0d0d;
}
QTabWidget::tab-bar {
    left: 0px;
}
QTabBar::tab {
    background-color: #1a1a1a;
    color: #666666;
    border: 1px solid #2a2a2a;
    border-bottom: none;
    border-top-left-radius: 5px;
    border-top-right-radius: 5px;
    padding: 8px 15px;
    margin-right: 2px;
}
QTabBar::tab:selected {
    background-color: #0d0d0d;
    color: #00ff41;
    border-bottom: 2px solid #00ff41;
}
QTabBar::tab:hover:!selected {
    background-color: #2a2a2a;
    color: #cccccc;
}
"""


class TelemetryDashboard(QMainWindow):
    """Main telemetry dashboard window."""

    def __init__(self, ble_receiver: BLEReceiver, parent=None, *, settings=None):
        super().__init__(parent)

        self.settings = settings
        self.language = settings.value("language", "de") if settings is not None else "de"
        if self.language not in LANGUAGES:
            self.language = "de"
        self.ble_receiver = ble_receiver
        self.packet_count = 0
        self.last_rate = 0.0

        # CSV Logger
        self.logger = TelemetryLogger()

        self.setMinimumSize(1000, 700)
        self.setStyleSheet(DARK_STYLESHEET)

        self._setup_ui()
        self._connect_signals()
        self._last_frame = None
        self._watchdog = QTimer(self)
        self._watchdog.timeout.connect(self._check_data)
        self._watchdog.start(250)
        self.record_button.setEnabled(False)
        self.pid_tuning.setEnabled(False)
        self._exiting = False
        self._apply_language()

    def set_language(self, code):
        if code not in LANGUAGES:
            raise ValueError(f"Unknown language {code}")
        if code == self.language:
            return
        self.language = code
        if self.settings is not None:
            self.settings.setValue("language", code)
        self.language_combo.setCurrentIndex(self.language_combo.findData(code))
        self._apply_language()

    def _apply_language(self):
        self.setLocale(QLocale("de_AT" if self.language == "de" else "en_GB"))
        self.setWindowTitle(tr(self, "Kosmos Proxi Telemetry Dashboard"))
        refresh(self)
        self.log_analysis.translate_log()
        self.ir_probe.translate_report()
        self.language_combo.setAccessibleName(tr(self, "Language"))

    def show(self):
        """Show the dashboard in fullscreen and bring to front."""
        super().showFullScreen()
        self.raise_()
        self.activateWindow()

    def _setup_ui(self):
        """Set up the dashboard UI."""
        central = QWidget()
        self.setCentralWidget(central)

        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(10, 10, 10, 10)
        main_layout.setSpacing(10)

        # Header
        header = self._create_header()
        main_layout.addWidget(header)

        # Tab container with overlay for controls
        tab_container = QWidget()
        tab_container_layout = QVBoxLayout(tab_container)
        tab_container_layout.setContentsMargins(0, 0, 0, 0)

        # Tab widget (full width)
        self.tab_widget = Tabs()
        tab_container_layout.addWidget(self.tab_widget)

        # Overlay for record button - positioned absolutely
        self.controls_overlay = QWidget(tab_container)
        controls_layout = QHBoxLayout(self.controls_overlay)
        controls_layout.setContentsMargins(0, 0, 0, 0)

        # Record button
        self.record_button = Button("● REC")
        self.record_button.setObjectName("recordButton")
        self.record_button.setCheckable(True)
        self.record_button.setFixedWidth(80)
        self.record_button.setFont(QFont("Monospace", 10, QFont.Weight.Bold))
        self.record_button.clicked.connect(self._on_record_toggle)
        controls_layout.addWidget(self.record_button)

        self.controls_overlay.adjustSize()
        self.tab_container = tab_container

        main_layout.addWidget(tab_container, 1)

        # Tab 1: Live Telemetry
        live_tab = QWidget()
        self.tab_widget.addTab(live_tab, "Live")
        self.radar = RadarWidget(self.ble_receiver)
        self.tab_widget.addTab(self.radar, "IR-Radar")
        from .widgets.inputs import InputLinks
        self.links=InputLinks(self)
        self.tab_widget.addTab(self.links, "Eingaben")

        # Tab 2: Log Analysis
        self.log_analysis = LogAnalysisWidget()
        self.tab_widget.addTab(self.log_analysis, "Loganalyse")

        self.ir_probe = IRProbeWidget(self.ble_receiver)
        self.tab_widget.addTab(self.ir_probe, "IR · P12")
        self.magnetometer = MagnetometerWidget(self.ble_receiver)
        self.tab_widget.addTab(self.magnetometer, "Magnetometer")
        self.spectrum = SpectrumWidget(self.ble_receiver)
        self.tab_widget.addTab(self.spectrum, "Magnet-FFT")
        self.sounds = SoundsWidget(self.ble_receiver)
        self.tab_widget.addTab(self.sounds, "Klang")
        self.dance = DanceWidget(self.ble_receiver)
        self.tab_widget.addTab(self.dance, "Tanz")

        # Content area for live telemetry
        content = live_tab
        live_layout = QVBoxLayout(content)
        live_layout.setContentsMargins(0, 5, 0, 0)
        self.ir_modes = IRModeBar(self.ir_probe.setup_panel)
        live_layout.addWidget(self.ir_modes)
        content_layout = QHBoxLayout()
        live_layout.addLayout(content_layout, 1)
        content_layout.setContentsMargins(0, 0, 0, 0)
        content_layout.setSpacing(10)

        # Left column (compass + IR sensors + motors)
        left_col = QVBoxLayout()
        left_col.setSpacing(10)

        # Compass
        compass_group = Group("Compass")
        compass_layout = QVBoxLayout(compass_group)
        self.compass = CompassWidget()
        compass_layout.addWidget(self.compass)
        left_col.addWidget(compass_group)

        # Bottom row (IR + Motors)
        bottom_left = QHBoxLayout()
        bottom_left.setSpacing(10)

        # IR Sensors
        ir_group = Group("IR")
        ir_layout = QVBoxLayout(ir_group)
        self.ir_sensors = IRSensorWidget()
        ir_layout.addWidget(self.ir_sensors)
        bottom_left.addWidget(ir_group)

        # Motors
        motor_group = Group("Motors")
        motor_layout = QVBoxLayout(motor_group)
        self.motors = MotorOutputWidget()
        motor_layout.addWidget(self.motors)
        bottom_left.addWidget(motor_group)

        left_col.addLayout(bottom_left)
        content_layout.addLayout(left_col, 1)

        # Right column (graph + yaw + orientation + status)
        right_col = QVBoxLayout()
        right_col.setSpacing(10)

        # Heading Graph
        graph_group = Group("Heading History")
        graph_layout = QVBoxLayout(graph_group)
        self.heading_graph = HeadingGraphWidget()
        graph_layout.addWidget(self.heading_graph)
        right_col.addWidget(graph_group, 2)

        # Middle row (Yaw Rate + Orientation)
        middle_right = QHBoxLayout()
        middle_right.setSpacing(10)

        # Yaw Rate
        yaw_group = Group("Yaw Rate")
        yaw_layout = QVBoxLayout(yaw_group)
        self.yaw_rate = YawRateWidget()
        yaw_layout.addWidget(self.yaw_rate)
        middle_right.addWidget(yaw_group)

        # Orientation
        orient_group = Group("Orientation")
        orient_layout = QVBoxLayout(orient_group)
        self.orientation = OrientationWidget()
        orient_layout.addWidget(self.orientation)
        middle_right.addWidget(orient_group)

        right_col.addLayout(middle_right, 1)

        # Bottom row (Status + Thread Stats)
        bottom_right = QHBoxLayout()
        bottom_right.setSpacing(10)

        # Status Panel
        status_group = Group("Status")
        status_layout = QVBoxLayout(status_group)
        self.status_panel = StatusPanelWidget()
        status_layout.addWidget(self.status_panel)
        bottom_right.addWidget(status_group)

        # Thread Stats
        thread_group = Group("Threads")
        thread_layout = QVBoxLayout(thread_group)
        self.thread_stats = ThreadStatsWidget()
        tooltip(self.thread_stats, "CPU and stack metrics require a firmware build with thread statistics enabled.")
        thread_layout.addWidget(self.thread_stats)
        bottom_right.addWidget(thread_group)

        right_col.addLayout(bottom_right, 1)

        content_layout.addLayout(right_col, 2)

        # Far right column (Variance + PID Tuning)
        tuning_col = QVBoxLayout()
        tuning_col.setSpacing(10)

        # Heading Variance Display
        variance_group = Group("Heading σ")
        variance_layout = QVBoxLayout(variance_group)
        self.variance_display = VarianceDisplayWidget()
        variance_layout.addWidget(self.variance_display)
        tuning_col.addWidget(variance_group)

        # PID Tuning Panel
        pid_group = Group("PID Tuning")
        pid_layout = QVBoxLayout(pid_group)
        self.pid_tuning = PIDTuningWidget()
        self.pid_tuning.send_parameters.connect(self._on_send_pid)
        self.pid_tuning.refresh_requested.connect(self._on_refresh_pid)
        pid_layout.addWidget(self.pid_tuning)
        tuning_col.addWidget(pid_group)

        tuning_col.addStretch()
        content_layout.addLayout(tuning_col, 0)  # Minimum width

        # Status bar
        self.statusbar = StatusBar()
        self.setStatusBar(self.statusbar)
        self.statusbar.showMessage("Disconnected - Starting scan...")

        # Rate label in status bar (right side)
        self.rate_label = Label("0.0 Hz")
        self.rate_label.setFont(QFont("Monospace", 10))
        self.rate_label.setStyleSheet("color: #888888;")
        self.statusbar.addPermanentWidget(self.rate_label)

    def _create_header(self) -> QWidget:
        """Create the header widget."""
        header = QWidget()
        layout = QHBoxLayout(header)
        layout.setContentsMargins(0, 0, 0, 0)

        # Title
        title = Label("Kosmos Proxi Telemetry Dashboard")
        title.setFont(QFont("Monospace", 14, QFont.Weight.Bold))
        title.setStyleSheet("color: #00ff41;")
        layout.addWidget(title)

        # Connection status (after title)
        self.conn_label = Label("Disconnected")
        self.conn_label.setFont(QFont("Monospace", 10, QFont.Weight.Bold))
        self.conn_label.setStyleSheet("color: #ff6666; margin-left: 20px;")
        layout.addWidget(self.conn_label)

        # Record status label (after connection)
        self.record_label = Label("")
        self.record_label.setFont(QFont("Monospace", 9))
        self.record_label.setStyleSheet("color: #888888; margin-left: 15px;")
        layout.addWidget(self.record_label)

        # Stretch to fill remaining space
        layout.addStretch()
        self.language_combo = QComboBox(header)
        self.language_combo.setObjectName("languageSelector")
        for code, name in LANGUAGES.items():
            self.language_combo.addItem(name, code)
        self.language_combo.setCurrentIndex(self.language_combo.findData(self.language))
        self.language_combo.currentIndexChanged.connect(
            lambda: self.set_language(self.language_combo.currentData())
        )
        self.language_combo.setMinimumWidth(114)
        self.language_combo.setStyleSheet(
            "QComboBox { color:#e4edf4; background:#192c38; border:1px solid #426075;"
            " border-radius:5px; padding:5px 10px; font-size:13px; }"
            "QComboBox:focus { border-color:#55e2ad; }"
            "QComboBox QAbstractItemView { color:#e4edf4; background:#192c38; }"
        )
        layout.addWidget(self.language_combo)

        return header

    def _on_record_toggle(self, checked: bool):
        """Handle record button toggle."""
        if checked:
            # Start recording
            filename = self.logger.start()
            self.record_button.setText("■ STOP")
            self.record_label.setText(f"{filename}")
            self.record_label.setStyleSheet("color: #ff4444;")
            self.statusbar.showMessage(Message("Recording to {}", filename))
        else:
            # Stop recording
            count = self.logger.stop()
            self.record_button.setText("● REC")
            self.record_label.setText(Message("Saved {} pkts", count))
            self.record_label.setStyleSheet("color: #00cc66;")
            self.statusbar.showMessage(Message("Recording stopped: {} packets saved", count))

    def _connect_signals(self):
        """Connect BLE receiver signals to widget updates."""
        self.ble_receiver.packet_received.connect(self._on_packet)
        self.ble_receiver.thread_stats_received.connect(self._on_thread_stats)
        self.ble_receiver.text_received.connect(self._on_text_received)
        self.ble_receiver.connection_changed.connect(self._on_connection_changed)
        self.ble_receiver.scan_progress.connect(self._on_scan_progress)
        self.ble_receiver.error_occurred.connect(self._on_error)

        # PID verification state
        self._pending_pid_params = None
        self._awaiting_pid_query = False
        self._query_timer = QTimer(self)
        self._query_timer.setSingleShot(True)
        self._query_timer.timeout.connect(self._pid_query_timeout)
        self._send_timer = QTimer(self)
        self._send_timer.setSingleShot(True)
        self._send_timer.timeout.connect(self._pid_send_timeout)

    def _check_data(self):
        if getattr(self.ble_receiver, "paused", False):
            return
        if self._last_frame is not None and time.monotonic()-self._last_frame > 1:
            self.rate_label.setText("Stale: no packets")
            self.rate_label.setStyleSheet("color: #ff8866;")
            self.status_panel.update_rate(0)
            self.ir_sensors.setEnabled(False)
            self.compass.setEnabled(False)
            self.motors.setEnabled(False)
            self.variance_display.reset()
            self._last_frame = None

    def _on_packet(self, pkt: dict):
        """Handle incoming telemetry packet."""
        self.packet_count += 1

        # Log to CSV if recording
        if self.logger.is_logging:
            self.logger.log_packet(pkt)
            # Update record label with packet count
            if self.logger.packet_count % 20 == 0:  # Update every ~1 second
                self.record_label.setText(
                    f"{self.logger.filename} ({self.logger.packet_count})"
                )

        self._last_frame = time.monotonic()
        self.ir_sensors.setEnabled(not pkt.get("ir_stale"))
        self.compass.setEnabled(not pkt.get("heading_stale"))
        self.motors.setEnabled(True)
        # Keep stale readings out of statistics and mark the last display as stale.
        stale = []
        if pkt.get('heading_stale'):
            stale.append("Heading")
            self.variance_display.reset()
            self.heading_graph.add_sample(float("nan"), None, pkt.get('timestamp_ms'))
        else:
            self.compass.update_heading(pkt['heading'], pkt['target_heading'])
            self.heading_graph.add_sample(pkt['heading'], pkt['target_heading'], pkt.get('timestamp_ms'))
            self.variance_display.add_sample(pkt['heading'], pkt['target_heading'], pkt.get('timestamp_ms'))
            self.yaw_rate.update_rate(pkt['yaw_rate'])
        if pkt.get('ir_stale'):
            stale.append("IR")
        else:
            self.ir_sensors.update_distances(pkt['ir_left_mm'], pkt['ir_right_mm'])

        # Update motors
        self.motors.update_motors(pkt['motor_linear'], pkt['motor_angular'])

        # Update orientation
        self.orientation.update_orientation(pkt['roll'], pkt['pitch'])

        # Update status panel
        self.status_panel.update_status(
            pkt['nav_state_name'],
            pkt['autonav_enabled'],
            pkt['motors_enabled']
        )
        self.status_panel.update_rate(pkt['rate_hz'])

        # Update header
        self.last_rate = pkt['rate_hz']
        self.rate_label.setText(f"{pkt['rate_hz']:.1f} Hz")
        if stale:
            self.rate_label.setText("Stale: " + joined(", ", stale))
            self.rate_label.setStyleSheet("color: #ff8866;")
        elif pkt['rate_hz'] > 15:
            self.rate_label.setStyleSheet("color: #00cc66;")
        elif pkt['rate_hz'] > 5:
            self.rate_label.setStyleSheet("color: #ffaa00;")
        else:
            self.rate_label.setStyleSheet("color: #888888;")

    def _on_thread_stats(self, pkt: dict):
        """Handle incoming thread stats packet."""
        self.thread_stats.update_thread_stats(
            pkt['thread_name'],
            pkt['cpu_percent'],
            pkt['stack_used']
        )

    def _on_connection_changed(self, connected: bool, device_name: str):
        """Handle connection state change."""
        probe = connected and self.ble_receiver.probe is not None
        self._last_frame = None
        self._awaiting_pid_query = False
        self._pending_pid_params = None
        self._query_timer.stop()
        self._send_timer.stop()
        self.pid_tuning.set_sending(False)
        self.logger.set_pid_params({})
        self.thread_stats.reset()
        self.heading_graph.clear_data()
        self.variance_display.reset()
        self.ir_probe.set_connection(connected)
        self.tab_widget.setTabEnabled(self.tab_widget.indexOf(self.magnetometer), not probe)
        self.magnetometer.connection(connected and not probe)
        for widget in (self.radar,self.spectrum,self.sounds,self.dance):
            self.tab_widget.setTabEnabled(self.tab_widget.indexOf(widget),not probe)
            widget.connected(connected and not probe and device_name != "Simulation")
        self.record_button.setEnabled(connected and not probe)
        self.pid_tuning.setEnabled(connected and not probe)
        self.tab_widget.setTabEnabled(self.tab_widget.indexOf(self.links),not probe)
        self.tab_widget.setTabEnabled(0, not probe)
        self.status_panel.update_connection(connected, device_name)
        self.rate_label.setText("P12" if probe else "0.0 Hz")
        self.status_panel.update_rate(0)
        self.ir_sensors.setEnabled(False)
        self.compass.setEnabled(False)
        self.motors.setEnabled(False)
        if connected:
            self.conn_label.setText("Offline · Simulation" if device_name == "Simulation" else Message("Connected: {}", device_name))
            self.conn_label.setStyleSheet("color: #00cc66;")
            if probe:
                self.tab_widget.setCurrentWidget(self.ir_probe)
                self.statusbar.showMessage("P12 · Simulation ohne Bluetooth" if device_name == "Simulation"
                                           else "P12 · Messmodus aktiv. Antrieb und Regler aus.")
            else:
                self.statusbar.showMessage(Message("Connected to {}", device_name))
                self._send_pidget_command()
        else:
            if self.record_button.isChecked():
                self.record_button.setChecked(False)
                self._on_record_toggle(False)
            self.conn_label.setText("Disconnected")
            self.conn_label.setStyleSheet("color: #ff6666;")
            self.statusbar.showMessage("Disconnected")

    def _send_pidget_command(self):
        if (self.ble_receiver.client and self.ble_receiver.client.is_connected
                and not self.ble_receiver.probe and not self._pending_pid_params):
            self._awaiting_pid_query = True
            asyncio.ensure_future(self.ble_receiver.send_command("PIDGET"))
            self.pid_tuning.set_status("Querying...", is_error=False)
            self._query_timer.start(2000)

    def _pid_query_timeout(self):
        """Handle PID query timeout."""
        if getattr(self, '_awaiting_pid_query', False):
            self._awaiting_pid_query = False
            self.pid_tuning.set_status("Query timeout - settings unconfirmed", is_error=True)

    def _on_refresh_pid(self):
        """Handle manual PID refresh request from user."""
        if not self.ble_receiver.client or not self.ble_receiver.client.is_connected:
            self.pid_tuning.set_status("Not connected!", is_error=True)
            return
        self._send_pidget_command()

    def _on_scan_progress(self, message: str):
        """Handle scan progress update."""
        self.statusbar.showMessage(message)

    def _on_error(self, message: str):
        """Handle error."""
        self.statusbar.showMessage(Message("Error: {}", message))
        self.conn_label.setText("Error")
        self.conn_label.setStyleSheet("color: #ff6666;")

    def _on_text_received(self, text: str):
        """Handle text response from robot."""
        # Parse PID response: PID:KP=0.50,KI=0.050,KD=0.10,IMAX=5.0,DMAX=5.0,YMAX=12.0
        if text.startswith("PID:"):
            params = {}
            try:
                for part in text[4:].split(","):
                    if "=" in part:
                        key, val = part.split("=", 1)
                        key = key.strip().lower()
                        val = float(val.strip())
                        if key == "kp":
                            params['kp'] = val
                        elif key == "ki":
                            params['ki'] = val
                        elif key == "kd":
                            params['kd'] = val
                        elif key == "imax":
                            params['i_max'] = val
                        elif key == "dmax":
                            params['d_max'] = val
                        elif key == "ymax":
                            params['yaw_max'] = val
            except (ValueError, IndexError):
                pass

            if text == "PID:ERR":
                self._pending_pid_params = None
                self._awaiting_pid_query = False
                self.pid_tuning.set_sending(False)
                self.pid_tuning.set_status("Rejected by robot", is_error=True)
                return
            if (set(params) != {"kp", "ki", "kd", "i_max", "d_max", "yaw_max"}
                    or not all(math.isfinite(x) for x in params.values())):
                return
            self.logger.set_pid_params(params)
            # Check if this is a response to our initial query
            if getattr(self, '_awaiting_pid_query', False) and params:
                self._awaiting_pid_query = False
                # Update widget with values from robot
                self.pid_tuning.set_parameters(params)
                self._query_timer.stop()
                from datetime import datetime
                timestamp = datetime.now().strftime("%H:%M:%S")
                self.pid_tuning.set_status(Message("Loaded from robot @ {}", timestamp), is_error=False)
                self.statusbar.showMessage("PID parameters loaded from robot")
                return

            # Verify against pending parameters (after send)
            if self._pending_pid_params and params:
                self._send_timer.stop()
                sent = self._pending_pid_params
                # Check if values match (within tolerance)
                match = (
                    abs(params.get('kp', -1) - sent['kp']) < 0.01 and
                    abs(params.get('ki', -1) - sent['ki']) < 0.001 and
                    abs(params.get('kd', -1) - sent['kd']) < 0.01 and
                    abs(params.get('i_max', -1) - sent['i_max']) < 0.1 and
                    abs(params.get('d_max', -1) - sent['d_max']) < 0.1 and
                    abs(params.get('yaw_max', -1) - sent['yaw_max']) < 0.1
                )

                self._pending_pid_params = None
                self.pid_tuning.set_sending(False)

                if match:
                    from datetime import datetime
                    timestamp = datetime.now().strftime("%H:%M:%S")
                    self.pid_tuning.set_status(Message("OK @ {}", timestamp), is_error=False)
                    self.statusbar.showMessage("PID parameters applied successfully")
                else:
                    self.pid_tuning.set_status("Mismatch!", is_error=True)
                    self.statusbar.showMessage("Warning: PID values don't match!")

    def _on_send_pid(self, params: dict):
        """Send PID parameters to robot via BLE."""
        # Check if connected
        if not self.ble_receiver.client or not self.ble_receiver.client.is_connected:
            self.statusbar.showMessage("Error: Not connected to robot!")
            self.pid_tuning.set_status("Not connected!", is_error=True)
            return

        if self._awaiting_pid_query or self.ble_receiver.probe:
            self.pid_tuning.set_status("Wait for the current query", is_error=True)
            return
        # The robot must confirm a change before it appears in the CSV.
        self.logger.set_pid_params({})

        # Set sending state
        self.pid_tuning.set_sending(True)
        self._pending_pid_params = params

        # Format: PID:KP=0.50,KI=0.050,KD=0.10,IMAX=5.0,DMAX=5.0,YMAX=12.0
        cmd = f"PID:KP={params['kp']:.2f},KI={params['ki']:.3f},KD={params['kd']:.2f},IMAX={params['i_max']:.1f},DMAX={params['d_max']:.1f},YMAX={params['yaw_max']:.1f}"
        asyncio.ensure_future(self.ble_receiver.send_command(cmd))
        self.statusbar.showMessage(Message("Sending: {}", cmd))

        # Start timeout timer (3 seconds)
        self._send_timer.start(3000)

    def _pid_send_timeout(self):
        """Handle PID send timeout."""
        if self._pending_pid_params is not None:
            # No response received
            self._pending_pid_params = None
            self.pid_tuning.set_sending(False)
            self.pid_tuning.set_status("Timeout - no response", is_error=True)
            self.statusbar.showMessage("PID send timeout - no response from robot")

    def _position_controls_overlay(self):
        """Position the controls overlay in top-right of tab container."""
        if hasattr(self, 'controls_overlay') and hasattr(self, 'tab_container'):
            # Just the record button (80px)
            overlay_width = 85
            container_width = self.tab_container.width()
            # Position at top-right, aligned with tab bar
            self.controls_overlay.setFixedWidth(overlay_width)
            self.controls_overlay.move(container_width - overlay_width - 10, 3)
            self.controls_overlay.raise_()

    def resizeEvent(self, event):
        """Handle window resize."""
        super().resizeEvent(event)
        self._position_controls_overlay()

    def showEvent(self, event):
        """Handle window show."""
        super().showEvent(event)
        # Position overlay after window is shown
        QTimer.singleShot(0, self._position_controls_overlay)

    def closeEvent(self, event):
        """Handle window close."""
        # Stop recording if active
        if self.logger.is_logging:
            self.record_button.setChecked(False)
            count = self.logger.stop()
            print(f"Recording stopped on close: {count} packets saved to {self.logger.filename}")

        if hasattr(self, "virtual_panel"):
            self.virtual_panel.close_robot()
        self.ir_probe.cancel()
        self.ir_probe.setup_panel.timer.stop()
        self.links.timer.stop()
        self.magnetometer.timer.stop()
        self.spectrum.timer.stop()
        self.radar.timer.stop()
        self.sounds.cleanup()
        self.dance.cleanup()
        if self._exiting or not self.ble_receiver._running:
            event.accept()
            return
        event.ignore()
        self._exiting = True
        asyncio.ensure_future(self._end_session())

    async def _end_session(self):
        try:
            await asyncio.wait_for(self.ble_receiver.disconnect(), 3)
        except Exception as exc:
            print(f"BLE disconnect: {exc}")
        finally:
            self.close()
