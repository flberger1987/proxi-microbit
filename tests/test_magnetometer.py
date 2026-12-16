"""Sensor-to-dashboard replay. The real C service runs behind fake I/O."""

import os

os.environ["QT_QPA_PLATFORM"] = "offscreen"
import csv
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PyQt6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from mag_protocol import MODEL, PARAMS, SAMPLE, WINDOW, State, decode_mag, instruction
from mag_sim import MagnetometerDemo
from telemetry_gui import BLEReceiver, TelemetryDashboard
from telemetry_gui.widgets import magnetometer as view

APP = QApplication.instance() or QApplication([])


class MagnetometerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.demo = MagnetometerDemo()
        cls.start()

    @classmethod
    def start(cls):
        cls.demo.motor_page = False
        cls.demo.fault = False
        cls.demo.fw.sim_fault(0)
        list(cls.demo.advance())
        cls.demo.command("MCANCEL")
        list(cls.demo.advance())
        assert cls.demo.command("CAL")
        for _ in range(600):
            list(cls.demo.advance())
        assert cls.demo.last["state"] == State.SAVED

    def setUp(self):
        self.start()

    def train(self, fault=False):
        self.demo.motor_page = True
        self.demo.fault = fault
        list(self.demo.advance())
        self.assertTrue(self.demo.command("MTRAIN"))
        for _ in range(WINDOW * 17):
            packets = list(self.demo.advance())
        return packets

    def test_mouse_press_survives_refresh_but_not_real_interlocks(self):
        from PyQt6.QtCore import Qt
        from PyQt6.QtTest import QTest
        from PyQt6.QtWidgets import QMainWindow

        w = TelemetryDashboard(BLEReceiver())
        self.addCleanup(w.close)
        panel = w.magnetometer
        panel.demo = self.demo
        panel.connection(True)
        w.tab_widget.setCurrentWidget(panel)
        QMainWindow.show(w)
        panel.timer.stop()
        for packet in self.demo.advance():
            panel.receive(packet)
        panel.frozen = True
        APP.processEvents()

        def press(widget, command):
            with patch.object(panel, "send") as send:
                self.assertTrue(widget.isEnabled())
                QTest.mousePress(widget, Qt.MouseButton.LeftButton)
                for _ in range(3):
                    panel.refresh()
                self.assertTrue(widget.isDown())
                QTest.mouseRelease(widget, Qt.MouseButton.LeftButton)
                send.assert_called_once_with(command)

        panel.latest.update(flags=16, state=State.COVERAGE)
        panel.refresh()
        press(panel.action, "CAL")
        panel.parked = True
        panel.latest.update(flags=32, state=State.IDLE)
        panel.refresh()
        press(panel.action, "CALSAFE")
        panel.latest.update(flags=32 | 1 | 128, state=State.SAVED)
        panel.page(1)
        self.assertFalse(panel.action.isEnabled())
        self.assertTrue(panel.armed.isVisible())
        QTest.mousePress(panel.armed, Qt.MouseButton.LeftButton)
        for _ in range(3):
            panel.refresh()
        QTest.mouseRelease(panel.armed, Qt.MouseButton.LeftButton)
        self.assertTrue(panel.armed.isChecked())
        panel.latest["flags"] = 1 | 128
        panel.refresh()
        self.assertFalse(panel.action.isEnabled())
        panel.latest["flags"] = 32 | 1 | 128
        panel.refresh()
        press(panel.action, "MTRAIN")
        panel.latest.update(state=State.TRAIN)
        panel.refresh()
        press(panel.cancel, "MCANCEL")
        panel.latest.update(state=State.READY)
        panel.model.update(mode=2, epoch=panel.latest["epoch"])
        panel.refresh()
        press(panel.action, "MAPPLY")
        with patch.object(panel, "send") as send:
            QTest.mousePress(panel.action, Qt.MouseButton.LeftButton)
            panel.latest["flags"] = 1
            panel.refresh()
            QTest.mouseRelease(panel.action, Qt.MouseButton.LeftButton)
            send.assert_not_called()

    def test_wire_and_fragmentation(self):
        self.assertEqual((SAMPLE.size, PARAMS.size, MODEL.size), (36, 20, 32))
        receiver = BLEReceiver()
        output = []
        receiver.mag_received.connect(output.append)
        data = SAMPLE.pack(
            174,
            1,
            0x0AACABAF,
            110,
            120,
            -310,
            100,
            100,
            -300,
            0,
            0,
            1000,
            -80,
            40,
            22,
            17,
            1,
            1,
            3,
            111,
            12,
        )
        cfg = PARAMS.pack(175, 1, 80, 40, 20, 10000, 10500, 9800, 111, 12, 1, 3)
        model = MODEL.pack(176, 1, *range(12), 581, 123, 2, 3)
        stream = data + cfg + model
        for split in range(len(stream) + 1):
            output.clear()
            receiver._handle_notification(None, stream[:split])
            receiver._handle_notification(None, stream[split:])
            self.assertEqual(len(output), 3)
            self.assertEqual(output[0]["walk"], -80)
            self.assertEqual(output[0]["raw"], (11.0, 12.0, -31.0))
            self.assertAlmostEqual(output[1]["scales"][1], 1.05)
            self.assertAlmostEqual(output[2]["after"], 1.23)
        self.assertIsNone(decode_mag(data[:-1]))
        self.assertIsNone(decode_mag(bytes([174, 2]) + data[2:]))
        self.assertIn("LT", instruction(7 * WINDOW))
        self.assertIn("RT", instruction(13 * WINDOW))

    def test_fit_and_profile_integrity(self):
        s, p, _ = list(self.demo.advance())
        self.assertEqual(s["mask"], 63)
        self.assertLess(p["after"], 2)
        self.assertGreater(p["before"], 10)
        np.testing.assert_allclose(p["offsets"], [8.5, -5.5, 3.5], atol=0.4)
        self.assertEqual(self.demo.fw.sim_load(0), 0)
        self.assertNotEqual(self.demo.fw.sim_load(1), 0)

    def test_no_coverage_and_no_overwrite(self):
        _, old, _ = list(self.demo.advance())
        self.demo.command("CAL")
        for _ in range(600):
            s, p, _ = list(self.demo.feed([200, 0, 450], [0, 0, 1000]))
        self.assertEqual(s["state"], State.COVERAGE)
        self.assertEqual(old["offsets"], p["offsets"])
        self.assertTrue(s["flags"] & 1)

    def test_flash_failure_and_cancel(self):
        old = list(self.demo.advance())[1]
        self.demo.fw.sim_fault(1)
        self.demo.command("CAL")
        for _ in range(600):
            s, p, _ = list(self.demo.advance())
        self.assertEqual(s["state"], State.FLASH)
        self.assertEqual(old["offsets"], p["offsets"])
        self.demo.command("CAL")
        list(self.demo.advance())
        self.demo.command("MCANCEL")
        self.assertEqual(list(self.demo.advance())[0]["state"], State.CANCELLED)

    def test_explain_rejected_motor_profile(self):
        model = dict(mode=3, effects=[(1.9, 0.4, 0.8)] * 4, before=1.33, after=0.90)
        self.assertIn("Richtung", view.rejection_reason(model))
        self.assertIn("0,8", view.rejection_reason({**model, "before": 0.79}))
        self.assertIn("20 %", view.rejection_reason({**model, "after": 1.07}))
        self.assertIn(
            "20 µT", view.rejection_reason({**model, "effects": [(20, 1, 0)]})
        )
        self.assertEqual(view.rejection_reason(None), view.STATES[State.REJECTED])

    def test_bad_validation_is_rejected(self):
        s, p, model = self.train(fault=True)
        self.assertEqual(s["state"], State.REJECTED)
        self.assertFalse(s["flags"] & 4)
        self.demo.command("MAPPLY")
        self.assertFalse(list(self.demo.advance())[0]["flags"] & 4)

    def test_timeouts_and_invalid_field(self):
        self.demo.command("CAL")
        list(self.demo.advance())
        self.demo.fw.sim_gap(46000)
        self.assertEqual(list(self.demo.advance())[0]["state"], State.TIMEOUT)
        self.demo.command("CAL")
        packets = list(self.demo.feed([32500, 30, 30], [0, 0, 1000]))
        self.assertEqual(packets[0]["state"], State.SENSOR_ERROR)
        self.demo.motor_page = True
        list(self.demo.advance())
        self.demo.command("MTRAIN")
        list(self.demo.advance())
        self.demo.fw.sim_gap(4050)
        self.assertEqual(list(self.demo.advance())[0]["state"], State.INTERRUPTED)

    def test_motor_field_rechecks_transient_rest_drift_once(self):
        def window(offset, duty=0):
            for _ in range(WINDOW):
                sample, _, _ = self.demo.feed(
                    [285 + offset, -60, 445], [0, 0, 1000], True, duty, 0
                )
            return sample

        self.demo.motor_page = True
        list(self.demo.advance())
        self.assertTrue(self.demo.command("MTRAIN"))
        window(0)
        window(45, 90)
        retry = window(17)  # 1.7 µT, as observed after a real motor stop
        self.assertEqual((retry["state"], retry["progress"]), (State.TRAIN, 2 * WINDOW))
        self.assertEqual(window(0)["progress"], 3 * WINDOW)
        window(-36, -90)
        self.assertEqual(window(17)["retry"], 1)
        retry = window(17)
        self.assertEqual(
            (retry["state"], retry["progress"], retry["retry"]),
            (State.TRAIN, 2 * WINDOW, 2),
        )
        self.assertIn("loslassen", instruction(retry["progress"], retry["retry"]))
        self.assertFalse(retry["flags"] & 4)
        self.assertEqual(window(0)["retry"], 2)
        self.assertEqual(
            window(31)["retry"], 2
        )  # unstable, not a second stable baseline
        self.assertEqual(window(31)["progress"], 3 * WINDOW)
        window(-5, -90)
        self.assertEqual(window(31)["progress"], 5 * WINDOW)
        window(0, 0)
        self.demo.command("MCANCEL")
        list(self.demo.advance())

    def test_motor_field_distinguishes_vibration_from_tilt(self):
        def window(acc, duty):
            for _ in range(WINDOW):
                sample, _, _ = self.demo.feed(
                    [285 + duty // 2, -60, 445], acc, True, duty, 0
                )
            return sample

        self.demo.motor_page = True
        list(self.demo.advance())
        for vector, expected in (
            ([35, 0, 859], 0),  # measured 0.86 g and about 2.3° tilt
            ([0, 0, 840], 3),  # insufficient gravity magnitude
            ([276, 0, 961], 3),  # 16 degrees, retry after a new stationary baseline
        ):
            self.assertTrue(self.demo.command("MTRAIN"))
            self.assertEqual(window([0, 0, 1000], 0)["state"], State.TRAIN)
            result = window(vector, 90)
            self.assertEqual(result["retry"], expected)
            if not expected:
                self.assertEqual(window([35, 0, 859], 0)["retry"], 3)
            self.assertEqual(window([0, 0, 1000], 0)["retry"], 3)
            self.assertEqual(window([0, 0, 1000], 0)["progress"], WINDOW)
            self.demo.command("MCANCEL")
            list(self.demo.advance())

    def test_motor_retry_keeps_prior_directions_and_validation_scores(self):
        self.demo.motor_page = True
        list(self.demo.advance())
        self.assertTrue(self.demo.command("MTRAIN"))
        for stage in range(17):
            if stage in (4, 14):
                # Lose either a learning or a held-out direction at its closing rest.
                for _ in range(WINDOW):
                    s, _, _ = self.demo.feed([330, -60, 445], [0, 0, 1000], True)
                self.assertEqual(s["retry"], 2)
                self.assertEqual(s["progress"], (stage - 2) * WINDOW)
                for _ in range(3 * WINDOW):
                    list(self.demo.advance())
                self.assertEqual(self.demo.last["progress"], stage * WINDOW)
            for _ in range(WINDOW):
                s, _, model = self.demo.advance()
        self.assertEqual(s["state"], State.READY)
        np.testing.assert_allclose(
            np.array(model["effects"]) * 10, self.demo.effects, atol=4
        )
        self.assertLess(model["after"], 0.8 * model["before"])

    def _trial_direction_gate(self, reject_check):
        self.demo.motor_page = True
        list(self.demo.advance())
        self.assertTrue(self.demo.command("MTRAIN"))
        for step in range(17):
            for i in range(WINDOW):
                duty = 90 if step < 9 else 50
                walk = turn = 0
                x = 285
                if step % 2:
                    direction = (step // 2) % 4
                    signed = -duty if direction % 2 else duty
                    if direction < 2:
                        walk = signed
                    else:
                        turn = signed
                    x += duty // 2
                    if step == 13 and (i % 2 == int(reject_check)):
                        x = 285
                s, _, model = self.demo.feed(
                    [x, -60, 445], [0, 0, 1000], True, walk, turn
                )
        return s, model

    def test_motor_excludes_one_direction_and_preserves_static_profile(self):
        sample, model = self._trial_direction_gate(False)
        self.assertEqual(sample["state"], State.READY)
        np.testing.assert_array_equal(np.array(model["effects"])[:, 0], [5, 5, 0, 5])
        # Skipped right turn contributes the same error to both sides of the score.
        self.assertEqual((model["before"], model["after"]), (2.5, 1.25))
        self.assertTrue(self.demo.command("MAPPLY"))
        _, _, applied = self.demo.feed([285, -60, 445], [0, 0, 1000], True)
        self.assertEqual(applied["effects"][2], (0, 0, 0))
        off, _, _ = self.demo.feed([285, -60, 445], [0, 0, 1000], True, 0, 50)
        self.assertTrue(self.demo.command("MOFF"))
        base, _, _ = self.demo.feed([285, -60, 445], [0, 0, 1000], True)
        self.assertEqual(off["corrected"], base["corrected"])
        self.assertFalse(off["flags"] & 8)

    def test_motor_does_not_use_holdout_to_rescue_bad_direction(self):
        sample, model = self._trial_direction_gate(True)
        self.assertEqual(sample["state"], State.REJECTED)
        self.assertEqual(model["mode"], 3)
        self.assertGreater(model["effects"][2][0], 0)
        self.assertFalse(sample["flags"] & 4)

    def test_motion_and_disconnect(self):
        self.demo.motor_page = True
        list(self.demo.advance())
        self.assertFalse(self.demo.command("CAL"))
        self.demo.command("MTRAIN")
        for _ in range(WINDOW):
            list(self.demo.advance())
        for _ in range(WINDOW):
            s, _, _ = list(self.demo.feed([310, -45, 430], [1000, 0, 0], True, 90, 0))
        self.assertEqual(s["state"], State.MOVED)
        list(self.demo.advance())
        self.demo.command("MTRAIN")
        list(self.demo.advance())
        self.demo.motor_page = False
        self.assertEqual(list(self.demo.advance())[0]["state"], State.INTERRUPTED)

    def test_approval_enable_disable_and_recalibration(self):
        s, _, model = self.train()
        self.assertEqual(s["state"], State.READY)
        self.assertFalse(s["flags"] & 4)
        self.assertEqual(model["mode"], 2)
        self.assertLess(model["after"], 0.8 * model["before"])
        np.testing.assert_allclose(
            np.array(model["effects"]) * 10, self.demo.effects, atol=4
        )
        # Motor still running: no activation.
        self.demo.command("MAPPLY")
        self.assertFalse(
            list(self.demo.feed([332, -60, 450], [0, 0, 1000], True, 90, 0))[0]["flags"]
            & 4
        )
        self.demo.command("MAPPLY")
        zero, p, m = list(self.demo.feed([285, -60, 445], [0, 0, 1000], True))
        self.assertEqual(zero["state"], State.APPLIED)
        self.assertEqual(m["mode"], 1)
        self.assertFalse(zero["flags"] & 8)
        self.assertTrue(zero["flags"] & 4)
        combined = (
            np.array([285, -60, 445])
            + 0.8 * self.demo.effects[0]
            + 0.5 * self.demo.effects[3]
        )
        both = list(self.demo.feed(combined, [0, 0, 1000], True, 80, -50))[0]
        self.assertTrue(both["flags"] & 8)
        np.testing.assert_allclose(both["corrected"], zero["corrected"], atol=0.4)
        self.assertEqual(self.demo.fw.sim_load(0), 0)
        self.demo.command("MOFF")
        self.assertEqual(
            list(self.demo.feed([285, -60, 445], [0, 0, 1000], True))[0]["state"],
            State.DISABLED,
        )
        self.demo.command("MON")
        self.assertEqual(
            list(self.demo.feed([285, -60, 445], [0, 0, 1000], True))[0]["state"],
            State.APPLIED,
        )
        self.start()
        self.assertFalse(self.demo.last["flags"] & 6)

    def test_ui_demo_and_export(self):
        rx = BLEReceiver()
        dash = TelemetryDashboard(rx)
        tab = dash.magnetometer
        tab.demo = self.demo
        rx.connection_changed.emit(True, "Simulation")
        dash.tab_widget.setCurrentWidget(tab)
        tab.tick()
        tab.refresh()
        tab.action.click()
        for _ in range(76):
            tab.tick()
        tab.refresh()
        self.assertEqual(tab.latest["state"], State.SAVED)
        self.assertEqual(len(tab.cloud.fixed), 600)
        self.assertGreater(
            np.std(np.linalg.norm(tab.cloud.raw, axis=1)),
            np.std(np.linalg.norm(tab.cloud.fixed, axis=1)),
        )
        with (
            tempfile.TemporaryDirectory() as d,
            patch.object(view, "ROOT", Path(d)),
            patch.object(view.QDesktopServices, "openUrl"),
        ):
            tab.save()
            with next(Path(d).glob("*.csv")).open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), len(tab.history))
            self.assertTrue(rows[0]["static_x_uT"])
        tab.motortab.click()
        tab.tick()
        tab.armed.setChecked(True)
        tab.refresh()
        tab.action.click()
        for _ in range(44):
            tab.tick()
        tab.refresh()
        self.assertEqual(tab.latest["state"], State.READY)
        self.assertIsNotNone(tab.preview_line.getData()[0])
        self.assertTrue(tab.action.isEnabled())
        tab.action.click()
        tab.tick()
        self.assertTrue(tab.latest["flags"] & 4)
        rx.connection_changed.emit(False, "")
        self.assertFalse(tab.action.isEnabled())
        dash.close()


if __name__ == "__main__":
    unittest.main()
