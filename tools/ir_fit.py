"""Generate a paired, checksummed Proxi lookup from free IRADC measurements."""

import struct
import zlib
from dataclasses import dataclass

import numpy as np
from display_text import Message

NODES = 17
DATA = struct.Struct("<HH34H")


def interpolation(rows, side):
    from scipy.interpolate import PchipInterpolator
    from scipy.optimize import isotonic_regression

    points = [(row[3], row[4 + side]) for row in rows if row[6 + 7 * side]]
    x = sorted({d for d, _ in points})
    if len(x) < 2:
        return None
    y = [np.median([v for d, v in points if d == dist]) for dist in x]
    fitted = isotonic_regression(y, increasing=False).x
    return PchipInterpolator(x, fitted, extrapolate=False)


def fit_points(rows, index):
    curve = interpolation(rows, index)
    if curve is None:
        return None
    grid = np.linspace(curve.x[0], curve.x[-1], 300)
    return grid, curve(grid)


@dataclass(frozen=True)
class DeviceFit:
    mode: int
    start: int
    end: int
    levels: tuple

    @property
    def payload(self):
        return DATA.pack(self.start, self.end, *self.levels[0], *self.levels[1])

    @property
    def crc(self):
        return f"{zlib.crc32(bytes([self.mode]) + self.payload):08x}"

    @property
    def test_command(self):
        return f"IRFIT:{self.mode}:{self.payload.hex()}:{self.crc}"

    @property
    def save_command(self):
        return f"IRKEEP:{self.mode}:{self.crc}"

    def confirms(self, reply, saved=False):
        return reply.strip() in [
            f"IRFIT:{self.mode},{self.start},{self.end},{self.crc},{dirty}"
            for dirty in ((0,) if saved else (0, 1))
        ]

    def mm(self, side, mv):
        """Same rounding, boundary handling and interpolation as ir_calibrated_mm."""
        raw = max(0, int(np.floor(mv * 8 + 0.5)))
        r = self.levels[side]
        if raw >= r[0]:
            return self.start
        for j in range(1, NODES):
            if raw >= r[j]:
                width = r[j - 1] - r[j]
                pos = (j - 1) * width + r[j - 1] - raw
                div = (NODES - 1) * width
                return self.start + (pos * (self.end - self.start) + div // 2) // div
        return self.end


def device_fit(rows):
    if not rows or len({r[2] for r in rows}) != 1 or rows[0][2] not in range(4):
        raise ValueError("Für die Übertragung genau einen Pulsmodus verwenden.")
    curves = []
    end = 550
    for side, name in enumerate(("Links", "Rechts")):
        curve = interpolation(rows, side)
        if curve is None or len(curve.x) < 4:
            raise ValueError(
                Message("{} · Mindestens vier verschiedene Abstände nötig.", name)
            )
        if curve.x[0] > 10 or curve.x[-1] < 40:
            raise ValueError(
                Message("{} · Messbereich muss 10 bis 40 cm abdecken.", name)
            )
        end = min(end, int(np.floor(10 * curve.x[-1] + 1e-6)))
        curves.append(curve)
    grid = np.linspace(100, end, NODES) / 10
    levels = []
    for side, curve in enumerate(curves):
        y = curve(grid)
        quantized = np.floor(8 * y + 0.5)
        if (
            not np.isfinite(y).all()
            or np.any(quantized < 1)
            or np.any(quantized > 28800)
            or np.any(np.diff(quantized) >= 0)
            or quantized[0] - quantized[-1] < 30
        ):
            label = ("Links", "Rechts")[side]
            raise ValueError(
                Message(
                    "{} · Pegel nicht eindeutig trennbar. Nur lokale Auswertung.", label
                )
            )
        levels.append(tuple(map(int, quantized)))
    return DeviceFit(int(rows[0][2]), 100, end, tuple(levels))
