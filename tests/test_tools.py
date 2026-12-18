"""Offline packet/log checks. No radio, disk logs or device required."""
import csv
import asyncio
from contextlib import redirect_stdout
from types import SimpleNamespace
import tempfile
from unittest.mock import patch
from io import StringIO
import os
from pathlib import Path
import struct
import sys
import unittest

os.environ["QT_QPA_PLATFORM"] = "offscreen"
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from PyQt6.QtWidgets import QApplication
import telemetry_receiver as console
from telemetry_gui import BLEReceiver, TelemetryDashboard
from telemetry_gui import ble_bridge as gui
from telemetry_gui.dashboard import TelemetryLogger
from ir_compare import FRAME, decode, capture, summarize


class Packets(unittest.TestCase):
    def test_ir(self):
        packet = FRAME.pack(0xad, 3, 100, 0, 1, 200, 100, 600, 300, 400, 200)
        l, r = decode(packet)
        self.assertEqual(l[8], r[8])
        self.assertEqual(l[8], 300 * 150 / 4096)
        self.assertFalse(decode(packet[:-1]))
        self.assertFalse(decode(b'\xab' + packet[1:]))
        self.assertFalse(decode(packet[:6] + b'\x08' + packet[7:]))

    def test_dark_bright_capture(self):
        class FakeClient:
            async def __aenter__(self):
                return self

            async def __aexit__(self, *_):
                pass

            async def start_notify(self, uuid, fn):
                self.notify = fn

            async def write_gatt_char(self, uuid, payload, response):
                assert payload == b"IRADC" and response
                light = args.light == "hell"
                off, delta, gain = (1800, 100, 1) if light else (100, 200, 0)
                data = FRAME.pack(0xad, 3, 10, gain, gain, off, off,
                                  off+delta, off+delta, off, off)
                self.notify(None, b"other notification")
                self.notify(None, data)

        output = StringIO()
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(output):
            args = SimpleNamespace(address="test", csv=Path(tmp)/"ir.csv", mm=250,
                                   angle=0, surface="weiss", count=1)
            with patch("bleak.BleakClient", return_value=FakeClient()):
                for args.light in ("dunkel", "hell"):
                    asyncio.run(capture(args))
            summarize(args.csv)
            self.assertEqual(output.getvalue().count("+0.000 mV"), 2)

    def test_motor_display_shows_duty_not_raw_command(self):
        app = QApplication.instance() or QApplication([])
        widget = TelemetryDashboard(BLEReceiver())
        self.addCleanup(widget.close)
        for command, expected in ((75, 80), (60, 68), (0, 0), (15, 0), (100, 100)):
            widget.motors.update_motors(command, -command)
            self.assertEqual((widget.motors.linear, widget.motors.angular), (expected, -expected))
        app.processEvents()

    def test_gui_and_csv(self):
        app = QApplication.instance() or QApplication([])
        widget = TelemetryDashboard(BLEReceiver())
        logger = TelemetryLogger()
        logger.file = StringIO()
        logger.is_logging = True
        for flags in [15, 3]:
            frame = struct.pack(gui.TELEMETRY_FORMAT, 0xab, 1, 100, 4, 6, 250, -20,
                                100, 150, 5, 6, 1, flags, 0xffff, 0, 0, 980, 25, 50, 0)
            for parser in [gui.parse_telemetry, console.parse_telemetry]:
                pkt = parser(frame)
                self.assertEqual(pkt["heading_stale"], flags == 15)
                self.assertEqual(pkt["ir_stale"], flags == 15)
            pkt = gui.parse_telemetry(frame)
            widget._on_packet(dict(pkt, rate_hz=20))
            self.assertEqual("Veraltet" in widget.rate_label.text(), flags == 15)
            widget.set_language("en")
            self.assertEqual("Stale" in widget.rate_label.text(), flags == 15)
            widget.set_language("de")
            logger.log_packet(pkt)
        rows = list(csv.DictReader(StringIO(logger.CSV_HEADER + logger.file.getvalue())))
        self.assertEqual([r["ir_stale"] for r in rows], ["1", "0"])
        self.assertEqual([r["heading_stale"] for r in rows], ["1", "0"])
        widget.deleteLater()
        app.processEvents()


if __name__ == "__main__":
    unittest.main()
