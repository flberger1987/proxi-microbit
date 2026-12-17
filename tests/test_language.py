"""Language switches must be presentation-only, even with live telemetry."""

import os
import sys
import tempfile
import unittest
from pathlib import Path
from string import Formatter
from unittest.mock import patch

os.environ["QT_QPA_PLATFORM"] = "offscreen"
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from display_text import Message, catalog, render
from mag_protocol import instruction
from PyQt6.QtCore import QSettings
from PyQt6.QtWidgets import QApplication, QMainWindow
from telemetry_gui import BLEReceiver, TelemetryDashboard
from telemetry_gui.dashboard import TelemetryLogger
from telemetry_gui.widgets.virtual import VirtualPanel
from virtual_proxi import build

APP = QApplication.instance() or QApplication([])


class Language(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.settings = QSettings(
            str(self.folder / "prefs.ini"), QSettings.Format.IniFormat
        )
        self.rx = BLEReceiver()
        self.win = TelemetryDashboard(self.rx, settings=self.settings)
        self.addCleanup(self.win.close)
        QMainWindow.show(self.win)

    def test_templates_preserve_substitutions(self):
        def fields(s):
            return [n for _, n, _, _ in Formatter().parse(s) if n is not None]

        for lang in ("de", "en"):
            for key, value in catalog(lang).items():
                with self.subTest(key=key):
                    self.assertTrue(value.strip())
                    self.assertEqual(fields(key), fields(value))
        self.assertIn("Hold steady", render(instruction(0, 0), "en"))
        self.assertIn("Release sticks", render(instruction(0, 1), "en"))
        self.assertEqual(
            render(Message("Gespeichert · {}", "Datei {1}.csv"), "en"),
            "Saved · Datei {1}.csv",
        )

    async def test_switch_persistence_and_controls(self):
        d = self.win
        self.assertEqual(d.language, "de")
        self.assertEqual(d.tab_widget.tabText(2), "Eingaben")
        d.tab_widget.setCurrentWidget(d.dance)
        d.dance.goal.setValue(312)
        d.dance.slow.setChecked(False)
        d.dance.start_robot.setText("Fläche frei · Start bestätigen")
        self.rx.scan_progress.emit(Message("Disconnected. Reconnecting in {}s...", 2))
        d.language_combo.setCurrentIndex(1)
        self.assertEqual(d.language, "en")
        self.assertEqual(d.tab_widget.tabText(2), "Inputs")
        self.assertIs(d.tab_widget.currentWidget(), d.dance)
        self.assertIn("Confirm start", d.dance.start_robot.text())
        self.assertEqual(d.dance.goal.value(), 312)
        self.assertFalse(d.dance.slow.isChecked())
        self.assertIn("Reconnecting", d.statusbar.currentMessage())
        self.assertIn("Set baseline", d.ir_modes.reference.text())
        self.assertEqual(d.ir_probe.pages.tabText(2), "Device profile · 10–55 cm")
        self.assertEqual(d.spectrum.motor.itemText(0), "Walk forward")
        self.assertEqual(d.spectrum.plot.getAxis("bottom").labelText, "Frequency")
        self.assertEqual(d.magnetometer.motortab.text(), "Motor field")
        self.assertIn("Playback", render("Wiedergabe", d.language))
        self.assertEqual(d.sounds.play.text(), "Play on Proxi")
        self.assertIn("Confirming", d.dance.start_robot.toolTip())
        self.assertEqual(d.dance.preview.text(), "Preview on Mac")
        self.settings.sync()
        reopened = TelemetryDashboard(BLEReceiver(), settings=self.settings)
        self.addCleanup(reopened.close)
        self.assertEqual(reopened.language_combo.currentText(), "English")
        self.assertEqual(reopened.tab_widget.tabText(8), "Dance")
        reopened.set_language("de")
        self.assertEqual(reopened.dance.preview.text(), "Vorschau am Mac")
        self.assertEqual(d.dance.preview.text(), "Preview on Mac")
        self.assertRaises(ValueError, reopened.set_language, "es")

    async def test_switch_mid_run_is_not_a_command(self):
        win = self.win
        vp = win.virtual_panel = VirtualPanel(win, build(self.folder))
        self.addCleanup(vp.close_robot)
        vp.scene.setCurrentIndex(0)
        vp.timer.stop()
        bot = vp.bot
        vp.start(False)
        vp.timer.stop()
        vp.advance(250)
        win.tab_widget.setCurrentWidget(win.radar)
        before = (
            bot.state.copy(),
            win.tab_widget.currentIndex(),
            vp.scene.currentIndex(),
        )
        with (
            patch.object(
                bot, "command", side_effect=AssertionError("unexpected command")
            ),
            patch.object(
                self.rx, "send_command", side_effect=AssertionError("unexpected BLE")
            ),
        ):
            for code in ("en", "de", "en"):
                win.set_language(code)
                self.assertIs(vp.bot, bot)
                self.assertEqual(
                    before,
                    (bot.state, win.tab_widget.currentIndex(), vp.scene.currentIndex()),
                )
        self.assertEqual(vp.scene.currentText(), "Open floor")
        self.assertEqual(win.tab_widget.tabText(2), "Test area")
        self.assertEqual(vp.go.text(), "Explore")
        self.assertIn("Heading", win.radar.follow.text())
        vp.advance(100)
        self.assertIn("Position", win.statusbar.currentMessage())
        vp.halt()
        self.rx.text_received.emit("DANCE:3,1,1250,1,1000,1")
        self.assertIn("Recording", win.dance.info.text())
        win.set_language("de")
        self.assertIn("Messung läuft", win.dance.info.text())
        self.assertEqual(bot.state["pwm"], [0, 0])

    async def test_recording_and_interlocks_survive_language_switch(self):
        win = self.win
        rx = self.rx
        rx.connection_changed.emit(True, "Test device")
        with patch(
            "telemetry_gui.dashboard.open",
            create=True,
            side_effect=lambda name, mode: (self.folder / name).open(mode),
        ):
            win.record_button.click()
        self.assertTrue(win.logger.is_logging)
        handle = win.logger.file
        self.addCleanup(win.logger.stop)
        win.dance.start_robot.setEnabled(False)
        header = win.logger.CSV_HEADER
        old_tab = win.tab_widget.currentWidget()
        with patch.object(
            rx, "send_command", side_effect=AssertionError("unexpected BLE")
        ):
            win.language_combo.setCurrentIndex(1)
            self.assertTrue(win.record_button.isChecked())
            self.assertTrue(win.logger.is_logging)
            self.assertFalse(win.dance.start_robot.isEnabled())
            self.assertIs(win.logger.file, handle)
            self.assertIs(win.tab_widget.currentWidget(), old_tab)
            self.assertEqual(win.conn_label.text(), "Connected: Test device")
            self.assertIn("per phase", win.ir_modes.buttons[0].toolTip())
            win.language_combo.setCurrentIndex(0)
            self.assertIn("je Phase", win.ir_modes.buttons[0].toolTip())
        win.record_button.click()
        self.assertTrue(handle.closed)
        self.assertEqual((self.folder / win.logger.filename).read_text(), header)

    async def test_log_plot_and_stats_retranslate_without_reopening_file(self):
        log = self.win.log_analysis
        path = self.folder / "demo_telemetrie.csv"
        header = TelemetryLogger.CSV_HEADER
        fields = header.strip().split(",")
        rows = [
            ",".join(
                str(dict(timestamp_ms=t, nav_state="TURNING").get(k, 0)) for k in fields
            )
            for t in range(0, 1500, 50)
        ]
        path.write_text(header + "\n".join(rows) + "\n")
        log._load_and_analyze(str(path))
        self.assertTrue(log.export_btn.isEnabled(), log.stats_text.toPlainText())
        path.unlink()
        data = log.df
        self.win.set_language("en")
        self.assertIs(log.df, data)
        self.assertIn("Samples", log.stats_text.toPlainText())
        self.assertEqual(log.figure.axes[0].get_ylabel(), "Heading (°)")
        self.win.set_language("de")
        self.assertIn("Messwerte", log.stats_text.toPlainText())
        self.assertEqual(log.figure.axes[0].get_ylabel(), "Kurs (°)")
