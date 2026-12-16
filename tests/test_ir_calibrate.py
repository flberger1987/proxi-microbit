"""Offline checks with synthetic IRADC packets. No Bluetooth access."""
import asyncio
from contextlib import asynccontextmanager, redirect_stdout
import csv
from io import StringIO
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import ir_calibrate as ir
from ir_compare import FRAME, decode


def fake_sample(mm, count, light):
    # Independent linear responses and sensor-specific offsets. Higher ambient
    # requires a wider range. The net response in mV should stay unchanged.
    level = int(light == "hell")
    off = 1200 if level else 20
    delta = (3200-4*mm, 2600-4*mm) if mm else (0, 0)
    left, right = (delta[0]+40) >> level, (delta[1]+24) >> level
    return [row for i in range(count) for row in decode(
        FRAME.pack(0xad, 3, 50*i+1, level, level, off, off, off+left, off+right, off, off))]


def csv_rows(file):
    with file.open() as stream:
        return list(csv.DictReader(stream))


class Calibration(unittest.TestCase):
    def test_resume_and_separate_curves(self):
        plan = iter((light, mm) for light in ir.LIGHTS for mm in ir.STEPS)

        @asynccontextmanager
        async def fake_link():
            async def sample(count):
                if count == 2:
                    return fake_sample(0, 2, "dunkel")
                light, mm = next(plan)
                return fake_sample(mm, count, light)
            yield sample

        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(StringIO()), \
                patch.object(ir, "ir_connection", fake_link), patch("asyncio.sleep"):
            folder = Path(tmp)
            (folder/"oberflaeche.txt").write_text("weiss")
            replies = iter(["", "q"])
            asyncio.run(ir.measure(folder, "weiss", lambda _: next(replies)))
            self.assertEqual(len(list(folder.glob("*.csv"))), 1)
            asyncio.run(ir.measure(folder, "weiss", lambda s: "j" if "[j/N]" in s else ""))
            ir.analyze(folder)
            self.assertEqual(len(csv_rows(folder/"rohdaten.csv")), 26*60*2)
            nodes = csv_rows(folder/"kennlinien.csv")
            self.assertEqual(len(nodes), 4*len(ir.TRAIN))
            self.assertEqual({int(p["mm"]) for p in nodes}, set(ir.TRAIN))
            self.assertNotEqual(nodes[0]["netto_mv"], nodes[len(ir.TRAIN)]["netto_mv"])
            self.assertEqual(nodes[0]["netto_mv"], nodes[2*len(ir.TRAIN)]["netto_mv"])
            checks = csv_rows(folder/"pruefung.csv")
            self.assertEqual(len(checks), 4*len(ir.CHECK))
            self.assertTrue(all(abs(float(p["fehler_mm"])) < .001 for p in checks))
            comparison = csv_rows(folder/"hell_dunkel.csv")
            self.assertEqual(len(comparison), 2*len(ir.STEPS))
            self.assertTrue(all(float(p["umgebung_delta_mv"]) > 0 for p in comparison))
            self.assertTrue(all(float(p["netto_delta_mv"]) == 0 for p in comparison))
            self.assertTrue((folder/"kennlinien.png").is_file())

    def test_limits(self):
        points = [dict(mm=mm, signal_mv=(600-mm if mm else 0), n=60, mad_mv=1, schritt_mv=.04)
                  for mm in ir.STEPS]
        points[1]["n"] = 20  # invalid near response
        points[len(ir.TRAIN)]["signal_mv"] = 1  # below noise
        curve, _ = ir.select_curve(points)
        self.assertEqual([p["mm"] for p in curve], list(ir.TRAIN[1:-1]))
        self.assertIsNone(ir.estimate(curve, 1000))
        self.assertIsNone(ir.estimate(curve, 0))
        points[-1]["n"] = 0
        self.assertFalse(ir.select_curve(points)[0])

    def test_plateau(self):
        points = [dict(mm=mm, signal_mv=20 if mm else 0, n=60, mad_mv=0, schritt_mv=.04)
                  for mm in ir.STEPS]
        self.assertFalse(ir.select_curve(points)[0])


if __name__ == "__main__":
    unittest.main()
