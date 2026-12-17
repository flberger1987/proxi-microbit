"""FFT telemetry v1. All timing derives from the sensor block, never BLE arrivals."""

from dataclasses import dataclass
from datetime import datetime
import csv
import ctypes as ct
import json
from pathlib import Path
import struct
import subprocess
import tempfile
import zlib

import numpy as np

N = 512
STATUS = struct.Struct("<BBHBBBBHIHHffffBB")
DATA = struct.Struct("<BBHHI9hbbHI")
SIZES = {0xB1: STATUS.size, 0xB2: DATA.size}
SCENES = ("Stillstand", "Freilauf", "Last")
DIRECTIONS = ("Gehen vorwärts", "Gehen rückwärts", "Drehen rechts", "Drehen links")
SOURCES = ("Rohfeld", "Korrigiertes Feld", "Beschleunigung")
AXES = ("XYZ kombiniert", "X", "Y", "Z", "Betrag")
NAMES = ("stillstand", "freilauf", "last")
REASONS = (
    "OK",
    "Abgebrochen",
    "Zeitlimit erreicht",
    "Sensor überlaufen",
    "Abtastlücke",
    "Sensorfehler",
    "Antrieb außerhalb des Messbereichs",
    "Verbindung verloren",
    "Controller oder Profil gewechselt",
    "Abtastrate unplausibel",
)
ROOT = Path(__file__).resolve().parents[1] / "messungen" / "fft"
COLUMNS = (
    "us",
    "raw_x_mG",
    "raw_y_mG",
    "raw_z_mG",
    "used_x_mG",
    "used_y_mG",
    "used_z_mG",
    "ax_mg",
    "ay_mg",
    "az_mg",
    "walk_pct",
    "turn_pct",
)


def decode(packet):
    if len(packet) != 36 or packet[1] != 1:
        return None
    if packet[0] == 0xB1:
        fields = STATUS.unpack(packet)
        keys = (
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
        d = dict(zip(keys, fields[2:]))
        if (
            d["scene"] > 2
            or d["direction"] > 3
            or d["phase"] > 5
            or d["count"] > N
            or d["reason"] >= len(REASONS)
        ):
            return None
        return d
    if packet[0] == 0xB2:
        x = DATA.unpack(packet)
        if x[3] >= N or zlib.crc32(packet[:-4]) != x[-1]:
            return None
        return dict(id=x[2], index=x[3], values=x[4:-2], profile=x[-2])
    return None


class Transfer:
    """Frames may be retried from the first missing index without driving again."""

    def __init__(self, status):
        self.status = status
        self.points = {}
        self.profile = None

    def add(self, packet):
        if packet["id"] != self.status["id"]:
            return
        if self.profile is None:
            self.profile = packet["profile"]
        if self.profile != packet["profile"]:
            raise ValueError("Magnetprofil wechselte während der Übertragung.")
        idx = packet["index"]
        if self.points.setdefault(idx, packet["values"]) != packet["values"]:
            raise ValueError("Widersprüchliche Daten am gleichen Index.")

    def missing(self):
        return next((i for i in range(N) if i not in self.points), N)

    def finish(self):
        if self.missing() != N:
            raise ValueError("Unvollständiger Messblock.")
        return Record(
            dict(self.status, profile=self.profile), np.array([self.points[i] for i in range(N)])
        )


def spectrum(samples, axis=0):
    """Single-sided coherent peak amplitudes, plus unwindowed AC RMS."""
    x = np.asarray(samples, dtype=float)
    if axis == 4:
        x = np.linalg.norm(x, axis=1)[:, None]
    elif axis:
        x = x[:, axis - 1 : axis]
    mean = x.mean(axis=0)
    ac = x - mean
    rms = float(np.sqrt((ac * ac).sum(axis=1).mean()))
    window = np.hanning(N + 1)[:-1]
    fourier = np.fft.rfft(ac * window[:, None], axis=0)
    amp = 2 * np.linalg.norm(fourier, axis=1) / window.sum()
    amp[0] = 0
    amp[-1] /= 2
    return mean, rms, amp


@dataclass
class Record:
    meta: dict
    points: np.ndarray

    def __post_init__(self):
        a = self.points
        m = self.meta
        if (
            a.shape != (N, 12)
            or not np.isfinite(a).all()
            or m["count"] != N
            or m["phase"] != 4
            or m["scene"] not in range(3)
            or m["direction"] not in range(4)
            or not 45 <= m["target"] <= 100
            or m["flags"] & 4
        ):
            raise ValueError("Ungültige Aufnahme oder Korrekturgrenze überschritten.")
        self.t = a[:, 0].astype(float) / 1e6
        dt = np.diff(self.t)
        if self.t[0] != 0 or a[-1, 0] != m["span"] or min(dt) < 0.0034999 or max(dt) > 0.0165001:
            raise ValueError("Zeitlücke oder falsche Aufnahmedauer.")
        self.fs = (N - 1) / self.t[-1]
        if not 90 <= self.fs <= 110:
            raise ValueError("Messrate außerhalb des zulässigen Bereichs.")
        self.freq = np.fft.rfftfreq(N, 1 / self.fs)
        self.fields = (a[:, 1:4] * 0.1, a[:, 4:7] * 0.1, a[:, 7:10].astype(float))
        self.pwm = a[:, 10:12]
        drive = m["direction"] // 2
        duty = self.pwm[:, drive] * (-1 if m["direction"] % 2 else 1)
        if (
            np.max(np.abs(self.pwm)) > 100
            or np.any(self.pwm[:, 1 - drive])
            or (np.any(np.abs(duty - m["target"]) > 10) if m["scene"] else np.any(duty))
        ):
            raise ValueError("Die Motorwerte passen nicht zum Betriebszustand.")
        self.duty = float(duty.mean())
        self.duty_std = float(duty.std())
        self.jitter = float(np.std(dt) * 1000)
        self.spectra = [[spectrum(x, i) for i in range(5)] for x in self.fields]
        # Verify the embedded FFT numerically. Tied peaks can choose adjacent bins.
        for i, prefix in enumerate(("raw", "used")):
            _, rms, amp = self.spectra[i][0]
            peak = amp[: N // 4 + 1].max()
            k = m[prefix + "_bin"]
            if not (
                0 <= k <= N // 4
                and np.allclose(
                    [rms, peak, amp[k]],
                    [m[prefix + "_rms"], m[prefix + "_peak"], peak],
                    rtol=0.001,
                    atol=0.0005,
                )
            ):
                raise ValueError("FFT der Firmware stimmt nicht mit den Rohdaten überein.")

    def metrics(self, source, axis, full=False):
        mean, rms, amp = self.spectra[source][axis]
        k = int(np.argmax(amp[: N // (2 if full else 4) + 1]))
        return mean, rms, amp, float(self.freq[k]), float(amp[k])


def differences(records):
    warnings = []
    if 1 in records and 2 in records:
        a, b = records[1], records[2]
        if abs(a.duty - b.duty) > 5:
            warnings.append("Mehr als 5 Prozentpunkte PWM-Abweichung")
    if len({(r.meta["profile"], r.meta["flags"]) for r in records.values()}) > 1:
        warnings.append("Verschiedene Kalibrierungen oder Kompensationszustände")
    if len({(r.meta["direction"], r.meta["target"]) for r in records.values()}) > 1:
        warnings.append("Unterschiedliche Motorvorgaben")
    if any(r.duty_std > 4 for r in records.values()):
        warnings.append("PWM schwankt stark")
    if 0 in records:
        g0 = records[0].fields[2].mean(axis=0)
        if any(np.linalg.norm(r.fields[2].mean(axis=0) - g0) > 90 for r in records.values()):
            warnings.append("Lage oder mittlere Beschleunigung verändert")
    return warnings


def save(folder, records, demo=False):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    metadata = {"format": 1, "simulation": demo, "records": {}, "warnings": differences(records)}
    with (folder / "vergleich.csv").open("w", newline="", encoding="utf-8") as file:
        summary = csv.writer(file)
        summary.writerow(
            [
                "zustand",
                "quelle",
                "achse",
                "einheit",
                "fs_hz",
                "raster_hz",
                "jitter_ms",
                "pwm_pct",
                "pwm_std",
                "dc_delta",
                "ac_rms",
                "peak_hz",
                "amplitude",
                "simulation",
            ]
        )
        for scene, r in sorted(records.items()):
            metadata["records"][str(scene)] = r.meta
            with (folder / (NAMES[scene] + ".csv")).open("w", newline="") as stream:
                raw = csv.writer(stream)
                raw.writerow(COLUMNS)
                raw.writerows(r.points)
            with (folder / (NAMES[scene] + "-fft.csv")).open(
                "w", newline="", encoding="utf-8"
            ) as stream:
                bins = csv.writer(stream)
                cols = [r.freq]
                labels = ["Hz"]
                for source, name in enumerate(SOURCES):
                    for axis, label in enumerate(AXES):
                        mean, rms, amp, f, peak = r.metrics(source, axis)
                        delta = (
                            np.linalg.norm(mean - records[0].spectra[source][axis][0])
                            if 0 in records
                            else None
                        )
                        unit = "mg" if source == 2 else "µT"
                        summary.writerow(
                            [
                                SCENES[scene],
                                name,
                                label,
                                unit,
                                r.fs,
                                r.fs / N,
                                r.jitter,
                                r.duty,
                                r.duty_std,
                                delta,
                                rms,
                                f,
                                peak,
                                demo,
                            ]
                        )
                        cols.append(amp)
                        labels.append(f"{name} {label} ({unit})")
                bins.writerow(labels)
                bins.writerows(zip(*cols))
    tmp = folder / "session.tmp"
    tmp.write_text(json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8")
    tmp.replace(folder / "session.json")


def load(folder):
    folder = Path(folder)
    meta = json.loads((folder / "session.json").read_text(encoding="utf-8"))
    if meta["format"] != 1:
        raise ValueError("Unbekanntes Format")
    records = {}
    for key, m in meta["records"].items():
        if key not in ("0", "1", "2") or m["scene"] != int(key):
            raise ValueError("Unbekannter Messzustand")
        a = np.loadtxt(
            folder / (NAMES[int(key)] + ".csv"), delimiter=",", dtype=np.int64, skiprows=1
        )
        records[int(key)] = Record(m, a)
    if not records:
        raise ValueError("Leere Aufnahme")
    return records, bool(meta["simulation"])


def new_folder(demo):
    return ROOT / datetime.now().strftime(("demo-" if demo else "proxi-") + "%Y%m%d-%H%M%S-%f")


def demo_records():
    """Deterministic synthetic motion. Compute both embedded FFTs with the C source."""
    src = Path(__file__).resolve().parents[1] / "imu_orientation/firmware/src"

    class Result(ct.Structure):
        _fields_ = [("rms", ct.c_float), ("peak", ct.c_float), ("bin", ct.c_uint16)]

    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "spectrum.so"
        subprocess.run(
            [
                "cc",
                "-O2",
                "-std=c11",
                "-shared",
                "-fPIC",
                str(src / "mag_fft.c"),
                "-lm",
                "-o",
                str(path),
            ],
            check=True,
        )
        fft = ct.CDLL(str(path)).fft_analyze
        fft.argtypes = [ct.c_void_p, ct.c_bool, ct.POINTER(Result)]
        fft.restype = None
        records = {}
        rng = np.random.default_rng(312)
        for scene in range(3):
            t = np.arange(N) / 100
            x = np.tile(np.array([210.0, -45.0, 435.0]), (N, 1)) + rng.normal(0, 2.1, (N, 3))
            a = np.tile(np.array([0.0, 0.0, 1000.0]), (N, 1)) + rng.normal(0, 3, (N, 3))
            pwm = np.zeros((N, 2))
            if scene:
                w = 2 * np.pi * (1.37 if scene == 1 else 1.17) * t
                ripple = np.sin(w * 5)
                pwm[:, 0] = 60 + np.rint(2 * ripple)
                a[:, 1] += np.sin(w) * (12 if scene == 1 else 67)
                x[:, 0] += pwm[:, 0] * 0.78 + (4 if scene == 1 else 21) * np.sin(w)
                x[:, 1] += (7 if scene == 1 else 13) * ripple + scene * 7
                x[:, 2] += (2 if scene == 1 else 6) * np.sin(2 * w)
            x[:, 2] += 2 * np.sin(t * 2 * np.pi * 12.5)
            used = x.copy()
            used[:, 0] -= 0.78 * pwm[:, 0]
            values = np.rint(np.column_stack([t * 1e6, x, used, a, pwm])).astype(np.int64)
            packed = b"".join(struct.pack("<I9hbb", *row) for row in values)
            block = ct.create_string_buffer(packed)
            meta = dict(
                id=scene + 1,
                scene=scene,
                direction=0,
                phase=4,
                reason=0,
                count=N,
                span=int(values[-1, 0]),
                target=60,
                flags=3,
                profile=123,
            )
            for i, key in enumerate(("raw", "used")):
                out = Result()
                fft(block, bool(i), ct.byref(out))
                for attr in ("rms", "peak", "bin"):
                    meta[key + "_" + attr] = getattr(out, attr)
            records[scene] = Record(meta, values)
        return records
