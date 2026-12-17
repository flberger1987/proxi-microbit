"""Offline replay of the actual C navigator and the NUS dashboard."""

import csv
import json
import os

os.environ["QT_QPA_PLATFORM"] = "offscreen"
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from PyQt6.QtWidgets import QApplication
import radar_protocol as rp
import radar_demo
from telemetry_stream import frames
from telemetry_gui import TelemetryDashboard, BLEReceiver
from telemetry_gui.widgets.radar import point
import telemetry_receiver as console

APP = QApplication.instance() or QApplication([])


class RadarTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases = [radar_demo.scene(i) for i in range(len(radar_demo.SCENES))]

    def test_decisions_and_failure_memory(self):
        for i, chosen in [(0, 13), (1, 16), (2, 2)]:
            data = self.cases[i]
            first = next(p for p in data if p["chosen"] != 255)
            self.assertEqual(first["chosen"], chosen)
            self.assertGreaterEqual(first["width"], 3)
            self.assertEqual(first["state"], 2)
            self.assertEqual(first["target"], (first["origin"] + 20 * chosen) % 360)
            self.assertEqual(sum(bool(x & 63) for x in first["cells"]), 18 if i == 0 else 7)
            states = [p["state"] for p in data]
            self.assertLess(states.index(6), states.index(7))
            self.assertLess(states.index(7), states.index(1))
        for i, reason in [(3, 11), (4, 14), (5, 11), (6, 13)]:
            data = self.cases[i]
            self.assertEqual((data[-1]["state"], data[-1]["reason"]), (8, reason))
            self.assertIsNone(data[-1]["target"])
            self.assertTrue(all(f["state"] not in (1, 7) for f in data))
        self.assertEqual(self.cases[5][-1]["scan"], 2)
        self.assertTrue(any(any(v & 128 for v in f["cells"]) for f in self.cases[5]))
        data = self.cases[7]
        self.assertEqual(data[-1]["state"], 9)
        self.assertTrue(all(f["state"] not in (1, 7) for f in data))
        self.assertLess(abs(rp.signed(data[-1]["heading"] - data[0]["heading"])), 6)

    def test_fragmentation_and_drop(self):
        ref = self.cases[1][-1]
        raw = bytes.fromhex(ref["wire"])
        self.assertEqual(len(raw), 72)
        for i in range(73):
            buf = bytearray()
            decoded = list(frames(buf, raw[:i])) + list(frames(buf, raw[i:]))
            self.assertEqual([tag for tag, _ in decoded], [0xB3, 0xB4])
            assembler = rp.RadarDecoder()
            self.assertIsNone(assembler.feed(decoded[0][1]))
            self.assertEqual(assembler.feed(decoded[1][1]), ref)
        old = bytes.fromhex(self.cases[1][-2]["wire"])
        b = rp.RadarDecoder()
        self.assertIsNone(b.feed(old[:36]))
        self.assertIsNone(b.feed(raw[36:]))
        self.assertEqual(b.feed(raw[:36]), ref)
        self.assertIsNone(b.feed(old[36:]))
        self.assertIsNone(b.feed(raw[:36]))
        self.assertIsNone(rp.decode(raw[:36], old[36:]))
        self.assertIsNone(rp.decode(raw[:12] + b"\x7f" + raw[13:36], raw[36:]))

    def test_export_replay(self):
        with tempfile.TemporaryDirectory() as d:
            folder = rp.save_frames(self.cases[2], True, Path(d) / "radar")
            saved, simulated = rp.load_frames(folder / "radar.json")
            self.assertTrue(simulated)
            self.assertEqual(saved, self.cases[2])
            with (folder / "sektoren.csv").open() as file:
                rows = list(csv.DictReader(file))
            self.assertEqual(len(rows), 18 * len(saved))
            self.assertEqual(rows[-16]["relative_deg"], "40")
            self.assertEqual(rows[-16]["selected"], "True")
            path = folder / "radar.json"
            meta = json.loads(path.read_text())
            meta["frames"][0] = "00"
            path.write_text(json.dumps(meta))
            with self.assertRaises(ValueError):
                rp.load_frames(path)

    def test_mixed_telemetry_and_live_watchdog(self):
        rx = BLEReceiver()
        dash = TelemetryDashboard(rx)
        widget = dash.radar
        widget.connected(True)
        ref = self.cases[2][-1]
        for f in self.cases[2][::7] + [ref]:
            raw = bytes.fromhex(f["wire"])
            rx._handle_notification(None, raw[:36])
            rx._handle_notification(None, b"VOL:60\r\n")
            rx._handle_notification(None, raw[36:])
        self.assertEqual(widget.frame, ref)
        self.assertIn("links", widget.selection.text())
        widget.last_frame -= 3
        widget.last_query = widget.last_frame + 4
        with patch.object(widget, "isVisible", return_value=True):
            widget.tick()
        self.assertTrue(widget.view.stale)
        widget.connected(False)
        self.assertFalse(widget.online)
        self.assertTrue(widget.view.stale)
        widget.start_replay(self.cases[3], True)
        widget.decision()
        self.assertEqual(widget.title.text(), "Blockiert")
        widget.start_replay(self.cases[1], True)
        widget.decision()
        self.assertIn("rechts", widget.selection.text())
        self.assertTrue(point(40, 100).x() < 0 < point(-40, 100).x())
        self.assertEqual(console.NAV_STATES[8], "BLOCKED")
        dash.close()


if __name__ == "__main__":
    unittest.main()
