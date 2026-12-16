"""Cross-check embedded C FFT with NumPy and replay a complete BLE dashboard session."""

import os

os.environ["QT_QPA_PLATFORM"] = "offscreen"
import sys
import csv
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch
import zlib
import wave
import numpy as np
from PyQt6.QtWidgets import QApplication

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import mag_spectrum as fft
import proxi_sounds as sounds
from telemetry_gui import TelemetryDashboard, BLEReceiver
from telemetry_stream import frames

APP = QApplication.instance() or QApplication([])


def header(m):
    return fft.STATUS.pack(
        0xB1,
        1,
        *(
            m[k]
            for k in (
                "id",
                "scene",
                "direction",
                "phase",
                "reason",
                "count",
                "span",
                "raw_bin",
                "used_bin",
                "raw_rms",
                "used_rms",
                "raw_peak",
                "used_peak",
                "target",
                "flags",
            )
        ),
    )


def frame(m, index, row):
    data = fft.DATA.pack(0xB2, 1, m["id"], index, *row, m["profile"], 0)
    return data[:-4] + zlib.crc32(data[:-4]).to_bytes(4, "little")


class FFTandSounds(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.series = fft.demo_records()

    def test_sine_and_dc(self):
        t = np.arange(fft.N)
        data = np.column_stack(
            [
                450 + 3 * np.cos(2 * np.pi * 7 * t / fft.N),
                -60 + 4 * np.sin(2 * np.pi * 7 * t / fft.N),
                np.zeros(fft.N),
            ]
        )
        mean, rms, amp = fft.spectrum(data)
        np.testing.assert_allclose(mean, [450, -60, 0], atol=1e-8)
        self.assertAlmostEqual(rms, np.sqrt(12.5))
        self.assertAlmostEqual(amp[7], 5)
        self.assertEqual(amp.argmax(), 7)
        self.assertAlmostEqual(fft.spectrum(data, 1)[2][7], 3)
        self.assertAlmostEqual(fft.spectrum(data, 2)[2][7], 4)
        self.assertTrue(np.all(fft.spectrum(np.ones((512, 3)))[2] == 0))
        self.assertEqual(fft.spectrum(data, 4)[2].argmax(), 7)

    def test_integrity(self):
        r = self.series[1]
        one = frame(r.meta, 0, r.points[0])
        damaged = bytearray(one)
        damaged[17] ^= 1
        self.assertIsNone(fft.decode(damaged))
        stream = header(r.meta) + one + b"VOL:100\r\n"
        for split in range(len(stream)):
            b = bytearray()
            part = list(frames(b, stream[:split])) + list(frames(b, stream[split:]))
            self.assertEqual([x[0] for x in part], [0xB1, 0xB2, None])
        tx = fft.Transfer(r.meta)
        tx.add(fft.decode(one))
        self.assertEqual(tx.missing(), 1)
        with self.assertRaises(ValueError):
            tx.finish()
        with self.assertRaises(ValueError):
            tx.add(dict(fft.decode(one), profile=33))
        with self.assertRaises(ValueError):
            fft.Record(dict(r.meta, used_peak=5000), r.points)
        values = r.points.copy()
        values[2, 0] += 8000
        with self.assertRaises(ValueError):
            fft.Record(r.meta, values)

    def test_dashboard_loss_and_export(self):
        rx = BLEReceiver()
        dash = TelemetryDashboard(rx)
        widget = dash.spectrum
        widget.connected(True)
        commands = []
        widget.command = commands.append
        with tempfile.TemporaryDirectory() as tmp, patch.object(fft, "ROOT", Path(tmp)):
            for scene, r in self.series.items():
                widget.begin(scene)
                m = dict(r.meta, id=widget.ident)
                self.assertEqual(commands[-1], f"FFT:{scene}0:060:{widget.ident:04d}")
                rx._handle_notification(None, header(m))
                self.assertTrue(commands[-1].endswith(":000"))
                for i, row in enumerate(r.points):
                    if i != 27:
                        rx._handle_notification(None, frame(m, i, row))
                widget.last_frame = widget.last_request = 0
                widget.tick()
                self.assertTrue(commands[-1].endswith(":027"))
                rx._handle_notification(None, frame(m, 27, r.points[27]))
                self.assertIsNone(widget.active)
                self.assertIn(scene, widget.records)
            restored, demo = fft.load(widget.folder)
            self.assertFalse(demo)
            self.assertEqual(len(restored), 3)
            for i, rec in restored.items():
                np.testing.assert_equal(rec.points, self.series[i].points)
            with (widget.folder / "vergleich.csv").open() as stream:
                self.assertEqual(len(list(csv.DictReader(stream))), 45)
            widget.wide.setChecked(True)
            for i in range(3):
                widget.source.setCurrentIndex(i)
                for j in range(5):
                    widget.axis.setCurrentIndex(j)
            rx._handle_notification(None, b"VOL:72\r\n")
            self.assertEqual(dash.sounds.synced, 72)
            dash.sounds.slider.setValue(42)
            self.assertFalse(dash.sounds.play.isEnabled())
        dash.close()

    def test_audio(self):
        for event in sounds.EXAMPLE:
            frames = sounds.notes(event)
            self.assertLessEqual(frames[:, 1].max(), 500)
            self.assertGreater(frames[:, 1].max(), 0)
        self.assertTrue(np.all(sounds.render([7], 0) == 0))
        with tempfile.TemporaryDirectory() as tmp:
            name = Path(tmp) / "test.wav"
            sounds.write(name)
            with wave.open(str(name)) as f:
                self.assertEqual(f.getframerate(), 48000)
                self.assertAlmostEqual(f.getnframes() / 48000, 6.075)
                values = np.frombuffer(f.readframes(f.getnframes()), dtype="<i2")
                self.assertTrue(0 < max(values) < 32767)


if __name__ == "__main__":
    unittest.main()
