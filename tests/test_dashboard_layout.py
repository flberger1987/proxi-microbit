"""Navigation, light desktop palettes and small-window regressions, without radio."""

import asyncio
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

os.environ["QT_QPA_PLATFORM"] = "offscreen"
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import numpy as np
from PyQt6.QtGui import QImage, QPalette, QColor
from PyQt6.QtWidgets import QApplication, QMainWindow

from telemetry_gui import TelemetryDashboard, BLEReceiver

APP = QApplication.instance() or QApplication([])


def light_area(widget):
    image = widget.grab().toImage().convertToFormat(QImage.Format.Format_RGBA8888)
    pixels = np.frombuffer(
        image.constBits().asstring(image.sizeInBytes()), dtype=np.uint8
    )
    rgba = pixels.reshape((image.height(), image.width(), 4))
    return np.mean(np.min(rgba[::4, ::4, :3], axis=2) > 205)


class DashboardLayout(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        old = APP.palette()
        self.addCleanup(APP.setPalette, old)
        light = QPalette()
        for role in (
            QPalette.ColorRole.Base,
            QPalette.ColorRole.Window,
            QPalette.ColorRole.Button,
        ):
            light.setColor(role, QColor("white"))
        APP.setPalette(light)
        self.rx = BLEReceiver()
        self.win = TelemetryDashboard(self.rx)
        self.addCleanup(self.win.close)
        self.win.resize(1280, 800)
        QMainWindow.show(self.win)
        APP.processEvents()

    async def test_pages_keep_dark_canvas_with_light_desktop(self):
        win = self.win
        self.assertFalse(win.tab_widget.tabBar().isVisible())
        self.assertEqual(len(win.rail.items), win.tab_widget.count())
        self.assertFalse(win.bluetooth_button.isEnabled())
        with patch.object(
            self.rx, "send_command", side_effect=AssertionError("unexpected BLE")
        ):
            for page, (button, title, _) in win.rail.items.items():
                with self.subTest(page=title):
                    button.click()
                    APP.processEvents()
                    self.assertIs(page, win.tab_widget.currentWidget())
                    self.assertTrue(button.isChecked())
                    self.assertEqual(
                        sum(b.isChecked() for b, _, _ in win.rail.items.values()), 1
                    )
                    self.assertTrue(win.record_button.isVisible())
                    self.assertLess(light_area(win.page_scroll), 0.025)
            win.bluetooth.show()
            APP.processEvents()
            self.assertLess(light_area(win.bluetooth), 0.025)
            win.bluetooth.close()
            await asyncio.sleep(0)

    async def test_controls_separate_from_settings(self):
        win = self.win
        self.assertTrue(win.compass.isVisible())
        self.assertFalse(win.pid_tuning.isVisible())
        self.assertFalse(win.thread_stats.isVisible())
        self.assertFalse(win.ir_modes.isVisible())
        win.ir_toggle.click()
        self.assertTrue(win.ir_modes.isVisible())
        win.rail.items[win.control_page][0].click()
        self.assertTrue(win.pid_tuning.isVisible())
        self.assertFalse(win.pid_tuning.isEnabled())
        self.assertFalse(win.ir_modes.isVisible())
        win.set_language("en")
        self.assertEqual(win.page_title.text(), "Heading control")
        self.assertEqual(win.record_button.text(), "Record")
        win.resize(1000, 690)
        APP.processEvents()
        self.assertLess(win.rail.width(), 100)
        self.assertEqual(win.rail.items[win.overview][0].accessibleName(), "Overview")
        win.rail.items[win.system_page][0].click()
        self.assertTrue(win.thread_stats.isVisible())
        self.assertFalse(win.pid_tuning.isVisible())
        self.assertTrue(win.record_button.isVisible())
        win.resize(1440, 900)
        APP.processEvents()
        self.assertGreater(win.rail.width(), 150)
        self.assertEqual(
            win.rail.items[win.control_page][0].text().strip(), "Heading control"
        )
        self.assertEqual(win.language_combo.currentText(), "English")

    async def test_heading_north_crossing_and_stale_sample(self):
        graph = self.win.heading_graph
        for t, value in enumerate((359, 1, np.nan, 3)):
            graph.add_sample(value, 0, t * 50)
        _, data = graph.heading_line.getData()
        self.assertEqual(round(data[1] - data[0]), 2)
        self.assertTrue(np.isnan(data[2]))
        np.testing.assert_equal(graph.heading_data, [359, 1, np.nan, 3])
        self.win._last_frame = -10
        self.win._check_data()
        self.assertEqual(len(graph.heading_data), 0)
        self.assertFalse(self.win.orientation.isEnabled())
        self.assertFalse(self.win.yaw_rate.isEnabled())
