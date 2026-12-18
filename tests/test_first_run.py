"""No hardware. All removable volumes and pairing reports are simulated."""

import os
from pathlib import Path
import tempfile
import sys
import unittest
from unittest.mock import patch, AsyncMock

os.environ["QT_QPA_PLATFORM"] = "offscreen"
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from PyQt6.QtWidgets import QApplication
import usb_install as usb
from telemetry_gui import TelemetryDashboard, BLEReceiver
from telemetry_gui.widgets.inputs import parse_status
from virtual_proxi import Robot, build

APP = QApplication.instance() or QApplication([])


class FirstRun(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "MICROBIT"
        self.path.mkdir()
        self.details = self.path / "DETAILS.TXT"
        self.uid = "99063602000000000000000000000000"
        self.put(self.uid)
        self.image = usb.load_image()
        self.board = usb.identify(self.path)
        self.mounts = patch.object(usb, "volumes", return_value=[self.path])
        self.mounts.start()
        self.addCleanup(self.mounts.stop)

    def put(self, uid, mode="Interface"):
        self.details.write_bytes(
            f"# DAPLink\r\nUnique ID: {uid}\r\nDaplink Mode: {mode}\r\n".encode()
        )

    def test_device_swapped_or_wrong_generation(self):
        self.assertEqual(self.image.build, 57)
        for uid, mode in (
            (self.uid, "Bootloader"),
            ("9900" + self.uid[4:], "Interface"),
            ("123", "Interface"),
        ):
            self.put(uid, mode)
            self.assertEqual(usb.boards(), [])
        self.put(self.uid[:-1] + "1")
        with self.assertRaises(RuntimeError):
            usb.install(self.board, self.image, lambda _: None)
        self.assertFalse((self.path / "PROXI.HEX").exists())

    def test_damaged_image_or_failure_report_never_written(self):
        for name in ("FAIL.TXT", "ASSERT.TXT"):
            (self.path / name).touch()
            with self.assertRaises(RuntimeError):
                usb.install(self.board, self.image, lambda _: None)
            (self.path / name).unlink()
        (self.path / "manifest.json").write_bytes(
            (usb.BUNDLE / "manifest.json").read_bytes()
        )
        (self.path / usb.FILENAME).write_bytes(self.image.data[:-2])
        self.assertRaises(ValueError, usb.load_image, self.path)
        self.assertFalse((self.path / "PROXI.HEX").exists())

    def test_transfer_is_exclusive_with_no_false_reboot_confirmation(self):
        calls = []
        self.assertFalse(usb.install(self.board, self.image, calls.append, timeout=0))
        self.assertEqual(calls[-1], 100)
        self.assertEqual((self.path / "PROXI.HEX").read_bytes(), self.image.data)
        self.assertRaises(
            FileExistsError, usb.install, self.board, self.image, calls.append
        )

    async def test_usb_confirmation_and_radio_exclusion(self):
        win = TelemetryDashboard(BLEReceiver())
        self.addCleanup(win.close)
        panel = win.usb
        self.assertFalse(win.usb_button.isEnabled())
        win.usb_button.setEnabled(True)
        with patch.object(usb, "boards", return_value=[self.board, self.board]):
            panel.open_tool()
            self.assertFalse(panel.confirm.isEnabled())
        panel.refresh()
        self.assertTrue(panel.confirm.isEnabled())
        self.assertFalse(panel.write.isEnabled())
        panel.confirm.click()
        self.assertTrue(panel.write.isEnabled())
        panel.refresh()
        self.assertFalse(panel.confirm.isChecked())
        win.ble_receiver.client = object()
        panel.refresh()
        self.assertFalse(panel.confirm.isEnabled())
        win.ble_receiver.client = None
        panel.refresh()
        with patch.object(usb, "install", return_value=True) as perform:
            panel.confirm.click()
            panel.write.click()
            panel.begin()
            await panel.task
            perform.assert_called_once()
            self.assertFalse(panel.write.isEnabled())
        panel.close()

    async def test_pair_buttons_require_support_status_and_neutral(self):
        rx = BLEReceiver()
        win = TelemetryDashboard(rx)
        self.addCleanup(win.close)
        panel = win.links
        panel.connection(True, "Ozzy")
        panel.motion({})
        panel.response("HID:0,0,0,0,0,0,0,0")
        panel.response("VER:1.0.0-ble.56,SLOT:A,")
        self.assertFalse(any(b.isEnabled() for b in panel.pair_buttons))
        panel.response("VER:1.0.0-ble.57,SLOT:B,")
        for index, key in enumerate(("X", "K")):
            with patch.object(
                rx, "send_command", new=AsyncMock(return_value=True)
            ) as send:
                panel.pair_buttons[index].click()
                await panel.pair_task
                send.assert_awaited_once_with("PAIR:" + key)
                self.assertFalse(any(b.isEnabled() for b in panel.pair_buttons))
                panel.response("PAIR:BUSY")
        panel.motion({"motor_angular": 40})
        panel.pair_controls()
        self.assertFalse(any(b.isEnabled() for b in panel.pair_buttons))
        panel.connection(False, "")
        self.assertFalse(any(b.isEnabled() for b in panel.pair_buttons))


class PairFirmware(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.folder.cleanup)
        cls.binary = build(cls.folder.name)

    def test_dashboard_xbox_then_cherry(self):
        with Robot(self.binary) as b:
            self.assertIn(b"PAIR:BUSY\r\n", b.nus("PAIR:?"))
            b.nus("PAIR:X")
            self.assertIn(b"PAIR:OK\r\n", b.step(160))
            self.assertEqual(b.state["pwm"], [0, 0])
            b.attach()
            b.step(950)
            b.hid()
            b.step(100)
            b.nus("PAIR:K")
            self.assertIn(b"PAIR:OK\r\n", b.step(160))
            b.command("kb 0")
            b.step(200)
            status = parse_status(b.nus("HID?")[0].decode())
            self.assertEqual(status[:2], (10, 6))
            self.assertEqual(status[6:8], (1, 1))
            self.assertEqual(b.state["pwm"], [0, 0])
            b.nus("PAIR:X")
            self.assertIn(b"PAIR:BUSY\r\n", b.step(120))
            self.assertTrue(b.state["connected"])

    def test_drive_blocks_pairing(self):
        with Robot(self.binary) as b:
            b.attach()
            b.step(900)
            b.hid(walk=80)
            b.step(220)
            b.nus("PAIR:K")
            self.assertIn(b"PAIR:BUSY\r\n", b.step(110))
            self.assertTrue(b.state["connected"])
