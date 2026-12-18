"""
Telemetry Dashboard - Main Window

PyQt6-based dashboard for visualizing Kosmos Proxi robot telemetry.
"""

import asyncio
import math
import time
from datetime import datetime

from display_text import LANGUAGES, Message, Reading, joined
from PyQt6.QtCore import QLocale, QTimer
from PyQt6.QtWidgets import (
    QHBoxLayout,
    QMainWindow,
    QVBoxLayout,
    QWidget,
)

from .ble_bridge import BLEReceiver
from .theme import Card, STYLE, AMBER, MINT, dark_palette, icon
from .navigation import Pages, build_shell
from .i18n import Button, Label, StatusBar, refresh, tooltip, tr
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
from .widgets.bluetooth import BluetoothDialog
from .widgets.usb import USBDialog
from .widgets.inputs import InputLinks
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
        self.file = open(self.filename, "x")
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
        target = pkt.get("target_heading")
        target = target if target is not None else -1

        # Get raw sensor data (tuples)
        raw_accel = pkt.get("raw_accel", (0, 0, 0))
        raw_mag = pkt.get("raw_mag", (0, 0, 0))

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


def trend(graph):
    panel = Card("Kursverlauf", "wave")
    for title, color in (("●  Ist", MINT), ("●  Soll", AMBER), ("10 s", "#98acbf")):
        field = Label(title)
        field.setStyleSheet(f"color:{color};font-size:12px;")
        panel.head.addWidget(field)
    panel.body.addWidget(graph, 1)
    return panel


class TelemetryDashboard(QMainWindow):
    """Main telemetry dashboard window."""

    def __init__(self, ble_receiver: BLEReceiver, parent=None, *, settings=None):
        super().__init__(parent)

        self.settings = settings
        self.language = (
            settings.value("language", "de") if settings is not None else "de"
        )
        if self.language not in LANGUAGES:
            self.language = "de"
        self.ble_receiver = ble_receiver
        self.packet_count = 0
        self.last_rate = 0.0

        # CSV Logger
        self.logger = TelemetryLogger()

        self.setMinimumSize(980, 680)
        self.resize(1340, 850)
        self.setPalette(dark_palette())
        self.setStyleSheet(STYLE)

        self._setup_ui()
        self._connect_signals()
        self.bluetooth = BluetoothDialog(self)
        self.bluetooth_button.clicked.connect(self.bluetooth.show)
        self.bluetooth.setPalette(dark_palette())
        self.usb = USBDialog(self)
        self.usb_button.clicked.connect(self.usb.open_tool)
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
        self.rail.sync()
        self.log_analysis.translate_log()
        self.ir_probe.translate_report()
        self.language_combo.setAccessibleName(tr(self, "Language"))

    def show(self):
        """Show the dashboard in fullscreen and bring to front."""
        super().showFullScreen()
        self.raise_()
        self.activateWindow()

    def _setup_ui(self):
        rx = self.ble_receiver
        self.tab_widget = Pages()
        self.radar = RadarWidget(rx)
        self.links = InputLinks(self)
        self.log_analysis = LogAnalysisWidget()
        self.ir_probe = IRProbeWidget(rx)
        self.magnetometer = MagnetometerWidget(rx)
        self.spectrum = SpectrumWidget(rx)
        self.sounds = SoundsWidget(rx)
        self.dance = DanceWidget(rx)
        self.overview = self._overview()
        self.control_page = self._controller()
        self.system_page = self._diagnostics()
        # Navigation is keyed by page, so inserting the virtual field is safe.
        for page, title in (
            (self.overview, "Live"),
            (self.radar, "IR-Radar"),
            (self.links, "Eingaben"),
            (self.log_analysis, "Loganalyse"),
            (self.ir_probe, "IR · P12"),
            (self.magnetometer, "Magnetometer"),
            (self.spectrum, "Magnet-FFT"),
            (self.sounds, "Klang"),
            (self.dance, "Tanz"),
            (self.system_page, "System"),
            (self.control_page, "Kursregler"),
        ):
            self.tab_widget.addTab(page, title)
        build_shell(self)
        self.statusbar = StatusBar()
        self.statusbar.setSizeGripEnabled(False)
        self.setStatusBar(self.statusbar)
        self.statusbar.showMessage("Disconnected - Starting scan...")
        self._empty()

    def _overview(self):
        page = QWidget()
        root = QVBoxLayout(page)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(14)
        upper = QHBoxLayout()
        upper.setSpacing(14)
        root.addLayout(upper, 3)
        direction = Card("Heading", "compass")
        self.mode = Label("—")
        self.mode.setObjectName("subtle")
        direction.head.addWidget(self.mode)
        self.compass = CompassWidget()
        direction.body.addWidget(self.compass, 1)
        self.yaw_rate = YawRateWidget()
        self.yaw_rate.setMaximumHeight(56)
        direction.body.addWidget(self.yaw_rate)
        upper.addWidget(direction, 2)
        right = QVBoxLayout()
        right.setSpacing(14)
        upper.addLayout(right, 3)
        infrared = Card("Abstand vorn", "ir")
        self.ir_toggle = Button("IR-Modi")
        self.ir_toggle.setCheckable(True)
        self.ir_toggle.setObjectName("quiet")
        tooltip(self.ir_toggle, "Messmodus und Leerwert einblenden")
        infrared.head.addWidget(self.ir_toggle)
        self.ir_sensors = IRSensorWidget(setup=self.ir_probe.setup_panel)
        tooltip(
            self.ir_sensors,
            "* Messgrenze der IR-Kurve. Dunkle Flächen können wenig Licht reflektieren.",
        )
        infrared.body.addWidget(self.ir_sensors, 1)
        right.addWidget(infrared, 1)
        instruments = QHBoxLayout()
        instruments.setSpacing(14)
        right.addLayout(instruments, 1)
        drive = Card("Antrieb", "drive")
        self.motor_status = Label("—")
        self.motor_status.setObjectName("subtle")
        drive.head.addWidget(self.motor_status)
        self.motors = MotorOutputWidget()
        drive.body.addWidget(self.motors, 1)
        instruments.addWidget(drive)
        posture = Card("Lage", "level")
        self.orientation = OrientationWidget()
        posture.body.addWidget(self.orientation, 1)
        instruments.addWidget(posture)
        self.ir_modes = IRModeBar(self.ir_probe.setup_panel)
        self.ir_modes.hide()
        self.ir_toggle.toggled.connect(self.ir_modes.setVisible)
        root.addWidget(self.ir_modes)
        self.heading_graph = HeadingGraphWidget()
        root.addWidget(trend(self.heading_graph), 2)
        return page

    def _controller(self):
        page = QWidget()
        root = QHBoxLayout(page)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(14)
        parameters = Card("PID-Parameter", "pid")
        parameters.note(
            "Werte zuerst vom Proxi lesen. Änderungen werden erst beim Senden übernommen."
        )
        self.pid_tuning = PIDTuningWidget()
        self.pid_tuning.send_parameters.connect(self._on_send_pid)
        self.pid_tuning.refresh_requested.connect(self._on_refresh_pid)
        parameters.body.addWidget(self.pid_tuning, 1)
        root.addWidget(parameters, 2)
        right = QVBoxLayout()
        right.setSpacing(14)
        self.tuning_graph = HeadingGraphWidget()
        right.addWidget(trend(self.tuning_graph), 2)
        deviation = Card("Streuung der Kursabweichung", "spectrum")
        self.variance_display = VarianceDisplayWidget()
        deviation.body.addWidget(self.variance_display, 1)
        deviation.note(
            "Die Standardabweichung zeigt, wie ruhig der Proxi den Zielkurs hält. Ohne Zielkurs bleibt das Feld leer."
        )
        right.addWidget(deviation, 1)
        root.addLayout(right, 3)
        return page

    def _diagnostics(self):
        page = QWidget()
        root = QHBoxLayout(page)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(14)
        state = Card("Gerätestatus", "system")
        self.status_panel = StatusPanelWidget()
        state.body.addWidget(self.status_panel, 1)
        root.addWidget(state, 2)
        firmware = Card("Prozessor und Speicher", "chip")
        self.thread_stats = ThreadStatsWidget()
        firmware.body.addWidget(self.thread_stats, 1)
        firmware.note(
            "CPU and stack metrics require a firmware build with thread statistics enabled."
        )
        root.addWidget(firmware, 3)
        return page

    def _empty(self):
        for instrument in (
            self.ir_sensors,
            self.compass,
            self.motors,
            self.yaw_rate,
            self.orientation,
        ):
            instrument.setEnabled(False)
        self.mode.setText("—")
        self.motor_status.setText("—")
        self.status_panel.clear_readings()
        self.thread_stats.reset()
        self.heading_graph.clear_data()
        self.tuning_graph.clear_data()
        self.variance_display.reset()

    def _on_record_toggle(self, checked: bool):
        """Handle record button toggle."""
        if checked:
            # Start recording
            filename = self.logger.start()
            self.record_button.setText("Aufnahme stoppen")
            self.record_button.setIcon(icon("stop", "#ff898c"))
            self.record_label.setText("CSV")
            tooltip(self.record_label, str(filename))
            self.record_label.setStyleSheet("color: #ff898c;")
            self.statusbar.showMessage(Message("Recording to {}", filename))
        else:
            # Stop recording
            count = self.logger.stop()
            self.record_button.setText("Aufnehmen")
            self.record_button.setIcon(icon("record", "#ff898c"))
            self.record_label.setText(Message("Saved {} pkts", count))
            self.record_label.setStyleSheet("color: #5ce2bc;")
            self.statusbar.showMessage(
                Message("Recording stopped: {} packets saved", count)
            )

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
        if self._last_frame is not None and time.monotonic() - self._last_frame > 1:
            self.rate_label.setText("Stale: no packets")
            self.rate_label.setStyleSheet("color: #ff8866;")
            self.status_panel.update_rate(0)
            self._empty()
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
                    Message("{} samples", self.logger.packet_count)
                )

        self._last_frame = time.monotonic()
        self.ir_sensors.setEnabled(not pkt.get("ir_stale"))
        self.compass.setEnabled(not pkt.get("heading_stale"))
        self.motors.setEnabled(True)
        self.orientation.setEnabled(True)
        self.yaw_rate.setEnabled(not pkt.get("heading_stale"))
        self.mode.setText(
            pkt["nav_state_name"] if pkt["nav_state_name"] != "DISABLED" else "MANUAL"
        )
        self.motor_status.setText("PWM" if pkt["motors_enabled"] else "OFF")
        # Keep stale readings out of statistics and mark the last display as stale.
        stale = []
        if pkt.get("heading_stale"):
            stale.append("Heading")
            self.variance_display.reset()
            self._sample(float("nan"), None, pkt.get("timestamp_ms"))
        else:
            self.compass.update_heading(pkt["heading"], pkt["target_heading"])
            self._sample(pkt["heading"], pkt["target_heading"], pkt.get("timestamp_ms"))
            self.variance_display.add_sample(
                pkt["heading"], pkt["target_heading"], pkt.get("timestamp_ms")
            )
            self.yaw_rate.update_rate(pkt["yaw_rate"])
        if pkt.get("ir_stale"):
            stale.append("IR")
        else:
            self.ir_sensors.update_distances(pkt["ir_left_mm"], pkt["ir_right_mm"])

        # Update motors
        self.motors.update_motors(pkt["motor_linear"], pkt["motor_angular"])

        # Update orientation
        self.orientation.update_orientation(pkt["roll"], pkt["pitch"])

        # Update status panel
        self.status_panel.update_status(
            pkt["nav_state_name"], pkt["autonav_enabled"], pkt["motors_enabled"]
        )
        self.status_panel.update_rate(pkt["rate_hz"])

        # Update header
        self.last_rate = pkt["rate_hz"]
        self.rate_label.setText(Reading(f"{pkt['rate_hz']:.1f} Hz"))
        if stale:
            self.rate_label.setText(Message("Stale: {}", joined(", ", stale)))
            self.rate_label.setStyleSheet("color: #ff8866;")
        elif pkt["rate_hz"] > 15:
            self.rate_label.setStyleSheet("color: #5ce2bc;")
        elif pkt["rate_hz"] > 5:
            self.rate_label.setStyleSheet("color: #ffbf73;")
        else:
            self.rate_label.setStyleSheet("color: #98acbf;")

    def _sample(self, heading, target, tick):
        for graph in (self.heading_graph, self.tuning_graph):
            graph.add_sample(heading, target, tick)

    def _on_thread_stats(self, pkt: dict):
        """Handle incoming thread stats packet."""
        self.thread_stats.update_thread_stats(
            pkt["thread_name"], pkt["cpu_percent"], pkt["stack_used"]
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
        self.ir_probe.set_connection(connected)
        self.tab_widget.setTabEnabled(
            self.tab_widget.indexOf(self.magnetometer), not probe
        )
        self.magnetometer.connection(connected and not probe)
        for widget in (self.radar, self.spectrum, self.sounds, self.dance):
            self.tab_widget.setTabEnabled(self.tab_widget.indexOf(widget), not probe)
            widget.connected(connected and not probe and device_name != "Simulation")
        self.record_button.setEnabled(connected and not probe)
        self.pid_tuning.setEnabled(connected and not probe)
        self.tab_widget.setTabEnabled(self.tab_widget.indexOf(self.links), not probe)
        self.tab_widget.setTabEnabled(
            self.tab_widget.indexOf(self.control_page), not probe
        )
        self.tab_widget.setTabEnabled(0, not probe)
        self.status_panel.update_connection(connected, device_name)
        self.rate_label.setText("P12" if probe else "— Hz")
        self.rate_label.setStyleSheet("color:#98acbf;")
        self.status_panel.update_rate(0)
        self._empty()
        if connected:
            self.conn_label.setText(
                "Offline · Simulation"
                if device_name == "Simulation"
                else Message("Connected: {}", device_name)
            )
            self.conn_label.setStyleSheet("color: #5ce2bc;")
            if probe:
                self.tab_widget.setCurrentWidget(self.ir_probe)
                self.statusbar.showMessage(
                    "P12 · Simulation ohne Bluetooth"
                    if device_name == "Simulation"
                    else "P12 · Messmodus aktiv. Antrieb und Regler aus."
                )
            else:
                self.statusbar.showMessage(Message("Connected to {}", device_name))
                self._send_pidget_command()
        else:
            if self.record_button.isChecked():
                self.record_button.setChecked(False)
                self._on_record_toggle(False)
            self.conn_label.setText("Disconnected")
            self.conn_label.setStyleSheet("color: #ff898c;")
            self.statusbar.showMessage("Disconnected")

    def _send_pidget_command(self):
        if (
            self.ble_receiver.client
            and self.ble_receiver.client.is_connected
            and not self.ble_receiver.probe
            and not self._pending_pid_params
        ):
            self._awaiting_pid_query = True
            asyncio.ensure_future(self.ble_receiver.send_command("PIDGET"))
            self.pid_tuning.set_status("Querying...", is_error=False)
            self._query_timer.start(2000)

    def _pid_query_timeout(self):
        """Handle PID query timeout."""
        if getattr(self, "_awaiting_pid_query", False):
            self._awaiting_pid_query = False
            self.pid_tuning.set_status(
                "Query timeout - settings unconfirmed", is_error=True
            )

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
        self.conn_label.setStyleSheet("color: #ff898c;")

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
                            params["kp"] = val
                        elif key == "ki":
                            params["ki"] = val
                        elif key == "kd":
                            params["kd"] = val
                        elif key == "imax":
                            params["i_max"] = val
                        elif key == "dmax":
                            params["d_max"] = val
                        elif key == "ymax":
                            params["yaw_max"] = val
            except (ValueError, IndexError):
                pass

            if text == "PID:ERR":
                self._pending_pid_params = None
                self._awaiting_pid_query = False
                self.pid_tuning.set_sending(False)
                self.pid_tuning.set_status("Rejected by robot", is_error=True)
                return
            if set(params) != {
                "kp",
                "ki",
                "kd",
                "i_max",
                "d_max",
                "yaw_max",
            } or not all(math.isfinite(x) for x in params.values()):
                return
            self.logger.set_pid_params(params)
            # Check if this is a response to our initial query
            if getattr(self, "_awaiting_pid_query", False) and params:
                self._awaiting_pid_query = False
                # Update widget with values from robot
                self.pid_tuning.set_parameters(params)
                self._query_timer.stop()
                from datetime import datetime

                timestamp = datetime.now().strftime("%H:%M:%S")
                self.pid_tuning.set_status(
                    Message("Loaded from robot @ {}", timestamp), is_error=False
                )
                self.statusbar.showMessage("PID parameters loaded from robot")
                return

            # Verify against pending parameters (after send)
            if self._pending_pid_params and params:
                self._send_timer.stop()
                sent = self._pending_pid_params
                # Check if values match (within tolerance)
                match = (
                    abs(params.get("kp", -1) - sent["kp"]) < 0.01
                    and abs(params.get("ki", -1) - sent["ki"]) < 0.001
                    and abs(params.get("kd", -1) - sent["kd"]) < 0.01
                    and abs(params.get("i_max", -1) - sent["i_max"]) < 0.1
                    and abs(params.get("d_max", -1) - sent["d_max"]) < 0.1
                    and abs(params.get("yaw_max", -1) - sent["yaw_max"]) < 0.1
                )

                self._pending_pid_params = None
                self.pid_tuning.set_sending(False)

                if match:
                    from datetime import datetime

                    timestamp = datetime.now().strftime("%H:%M:%S")
                    self.pid_tuning.set_status(
                        Message("OK @ {}", timestamp), is_error=False
                    )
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

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, "rail"):
            self.rail.adapt(self.width() < 1160, self.height() < 780)

    def closeEvent(self, event):
        if self.usb.busy:
            event.ignore()
            return
        """Handle window close."""
        # Stop recording if active
        if self.logger.is_logging:
            self.record_button.setChecked(False)
            count = self.logger.stop()
            print(
                f"Recording stopped on close: {count} packets saved to {self.logger.filename}"
            )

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
        self.bluetooth.hide()
        if self.bluetooth.job and not self.ble_receiver._running:
            self.bluetooth.pause()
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
