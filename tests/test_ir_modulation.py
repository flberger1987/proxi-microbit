"""Offline checks for the P12 wire protocol, measurement choices and dashboard."""
import asyncio
from contextlib import redirect_stdout
import csv
from io import StringIO
import os
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

os.environ["QT_QPA_PLATFORM"] = "offscreen"
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import numpy as np
from PyQt6.QtWidgets import QApplication
import ir_modulation as ir
from ir_compare import FRAME
from telemetry_stream import frames, rate_hz
from telemetry_gui import TelemetryDashboard, BLEReceiver
from telemetry_gui import ble_bridge as gui
from telemetry_gui.dashboard import TelemetryLogger

APP = QApplication.instance() or QApplication([])


class Client:
    """Emulate an ATT MTU of 23. Include an old packet and a lost fragment."""
    is_connected = True

    def __init__(self, mode=True):
        self.mode = mode
        self.commands = []

    async def start_notify(self, uuid, notify):
        self.notify = notify

    async def write_gatt_char(self, uuid, command, response):
        self.commands.append(command)
        if command == b"IRP?":
            self.notify(None, ir.HELLO if self.mode else b"ERR:UNKNOWN\r\n")
        elif command.startswith(b"IRP1"):
            _, seq, side, gain, code = struct.unpack("<4sHBBH", command)
            self.notify(None, ir.HEADER.pack(0xd5, 0, seq-1, side, gain, code, 0))
            for pos in range(0, ir.length(code), 5):
                if seq == 1 and pos == 5:
                    continue
                values = range(pos-1, min(pos+5, ir.length(code))-1)
                packet = ir.HEADER.pack(0xd5, 0, seq, side, gain, code, pos)
                self.notify(None, packet + struct.pack(f"<{len(values)}h", *values))


class ProbeTests(unittest.TestCase):
    def test_fragment_retry_and_normal_handshake(self):
        async def run():
            receiver = BLEReceiver()
            receiver.client = Client()
            await receiver._subscribe()
            self.assertEqual(receiver.client.commands, [b"IRP?"])
            values = await receiver.probe.trace("R", 2, 1)
            self.assertEqual(values, list(range(-1, 299)))
            self.assertEqual(receiver.probe.seq, 2)
            self.assertFalse(await receiver.send_command("PIDGET"))
            receiver.client = Client(False)
            await receiver._subscribe()
            self.assertIsNone(receiver.probe)
            self.assertEqual(receiver.client.commands[-1], b"TELEON\n")
        asyncio.run(run())

    def test_mixed_notifications(self):
        # IRADC contains all packet markers and a newline in its timestamp.
        raw = FRAME.pack(0xad, 3, 0x0aacabad, 0, 0, 100, 100, 123, 123, 105, 105)
        tele = struct.pack(gui.TELEMETRY_FORMAT, 0xab, 1, 13, 4, 6, 250, -20,
                           100, 150, 5, 6, 1, 3, 0xffff, 0, 0, 980, 25, 50, 0)
        data = b"VER:test\r\n" + raw + tele + b"PID:ERR\n"
        for i in range(len(data)+1):
            buf = bytearray()
            decoded = list(frames(buf, data[:i])) + list(frames(buf, data[i:]))
            self.assertEqual(decoded, [(None, b"VER:test"), (0xad, raw),
                                       (0xab, tele), (None, b"PID:ERR")])
        self.assertEqual(rate_hz(0xffffffff-24, 25), 20.)
        self.assertIsNone(gui.parse_telemetry(b"\xab\x02"+tele[2:]))

    def test_known_signal_and_failures(self):
        off = np.array([3,5,7,9,11,13,15,17,19])
        samples = off + np.array([0,31,0,31,0,31,0,31,0])
        self.assertEqual(ir.demodulate([samples])[0], 31)
        self.assertTrue(ir.clipped([0,4095]))
        self.assertFalse(ir.clipped([-2,150]))
        x = np.arange(40)*50+42
        self.assertEqual(ir.settling(np.r_[0, .9, 1, .9, np.ones(36)], x, 1), 242)
        self.assertIsNone(ir.settling(np.linspace(0,1,40), x, 1))
        flat = np.ones((8, 120))
        metrics, _ = ir.step_metrics(flat, flat, 0, .1, 7)
        self.assertNotEqual(metrics["status"], "OK")
        self.assertIsNone(ir.recommend([], ["hell"]))

    def test_worst_side_and_lighting(self):
        rows = [dict(licht=l, seite=s, halbperiode_us=h, snr_db=v, status="OK")
                for l in ir.LIGHTS for s in ir.SIDES for h, v in [(500, 35), (250, 34.5)]]
        self.assertEqual(ir.recommend(rows, ir.LIGHTS)[0], 250)
        rows[-1]["status"] = "too early"
        self.assertEqual(ir.recommend(rows, ir.LIGHTS)[0], 500)
        rows[0]["status"] = "noise"
        self.assertIsNone(ir.recommend(rows, ir.LIGHTS))

    def test_full_dashboard_workflow(self):
        async def run(tmp):
            rx = BLEReceiver()
            rx.probe = ir.Demo()
            dashboard = TelemetryDashboard(rx)
            dashboard._on_connection_changed(True, "Test")
            tab = dashboard.ir_probe
            self.assertIs(dashboard.tab_widget.currentWidget(), tab)
            self.assertFalse(dashboard.record_button.isEnabled())
            with patch.object(ir, "create_session", side_effect=lambda demo: create(8, demo, tmp)):
                for stage in range(4):
                    rx.probe.card = stage % 2 == 0
                    rx.probe.bright = stage >= 2
                    await tab.acquire(rx.probe)
            self.assertEqual(tab.stage, 4)
            self.assertFalse(tab.original.isNull())
            with (tmp/"frequenzen.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 40)
            self.assertEqual(sum(r["status"]=="OK" for r in rows if r["hz"]=="5000.0"), 0)
            self.assertIn("SIMULATION", tab.detail.text())
            self.assertIn("Kandidat", tab.detail.text())
            dashboard.set_language("en")
            self.assertIn("Common candidate",tab.detail.text())
            self.assertIn("pulses",tab.choice.itemText(2))
            self.assertTrue((tmp / "p12.en.png").exists())
            dashboard.set_language("de")
            self.assertIn("Kandidat", tab.detail.text())
            dashboard.close()
        create = ir.create_session
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(StringIO()):
            asyncio.run(run(Path(tmp)/"demo"))

    def test_device_time_and_variance(self):
        dash = TelemetryDashboard(BLEReceiver())
        graph, variance = dash.heading_graph, dash.variance_display
        graph.add_sample(357, 0, 0xffffffce)
        graph.add_sample(358, 0, 50)
        self.assertAlmostEqual(graph.time_data[0], -.1)
        for i in range(12):
            variance.add_sample(179 if i % 2 else 181, 0, i*100)
        self.assertAlmostEqual(variance.current_std, 1)
        variance.add_sample(20, 0, 12000)
        self.assertEqual(variance.sample_count, 1)
        dash.close()

    def test_pid_and_stale_logs(self):
        dash = TelemetryDashboard(BLEReceiver())
        dash._on_text_received("PID:KP=2")
        self.assertFalse(dash.logger.pid_params)
        dash._on_text_received("PID:KP=2,KI=.2,KD=.1,IMAX=1,DMAX=1,YMAX=30")
        self.assertEqual(dash.logger.pid_params["kp"], 2)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"data.csv"
            logger = TelemetryLogger()
            logger.file = path.open("w")
            logger.file.write(logger.CSV_HEADER)
            logger.is_logging = True
            for i in range(20):
                logger.log_packet(dict(timestamp_ms=i*50, heading=i, heading_stale=i==2,
                                        nav_state_name="HEADING_HOLD", target_heading=5))
            logger.stop()
            dash.log_analysis._load_and_analyze(path)
            self.assertTrue(np.isnan(dash.log_analysis.df.loc[2,"heading"]))
            self.assertTrue(dash.log_analysis.export_btn.isEnabled(), dash.log_analysis.stats_text.toPlainText())
        dash.close()


if __name__ == "__main__":
    unittest.main()
