"""Synthetic, interactive test track. The navigation logic comes from the firmware."""

import ctypes as ct
from functools import lru_cache
import math
from pathlib import Path
import subprocess
import tempfile

from radar_protocol import decode

SCENES = (
    "Seitlicher Durchgang",
    "Rechts frei",
    "Links frei",
    "Sackgasse",
    "Drehung blockiert",
    "Weg plötzlich belegt",
    "Kompassausfall",
    "Rundscan ohne Fahrt",
)


@lru_cache(maxsize=1)
def library():
    tools = Path(__file__).resolve().parent
    src = tools.parent / "imu_orientation/firmware/src"
    with tempfile.TemporaryDirectory() as dest:
        path = Path(dest) / "radar.so"
        subprocess.run(
            [
                "cc",
                "-O2",
                "-std=c11",
                "-shared",
                "-fPIC",
                "-I",
                str(src),
                str(tools / "radar_sim.c"),
                str(src / "nav_core.c"),
                "-lm",
                "-o",
                str(path),
            ],
            check=True,
        )
        lib = ct.CDLL(str(path))
    lib.radar_step.argtypes = [
        ct.c_uint32,
        ct.c_float,
        ct.c_float,
        ct.c_float,
        ct.c_int,
        ct.c_int,
        ct.c_int,
        ct.c_int,
        ct.c_int,
        ct.c_int,
        ct.POINTER(ct.c_uint8),
    ]
    lib.radar_step.restype = ct.c_float
    lib.radar_reset.restype = None
    return lib


def scene(index):
    lib = library()
    lib.radar_reset()
    # Synthetic cm clearances at 20° intervals, positive left.
    ring = [18, 24, 46, 30, 17, 20, 28, 37, 44, 32, 25, 33, 45, 52, 49, 42, 26, 21]
    if index in (1, 2, 4, 5, 6):
        ring = [19, 23, 48, 29, 25, 18, 28, 30, 20, 15, 28, 25, 40, 29, 23, 51, 52, 50]
        if index == 2:
            ring = [ring[-j] for j in range(18)]
    if index == 3:
        ring = [18, 21, 28, 32, 26, 21, 16, 19, 18, 22, 25, 31, 34, 32, 20, 23, 35, 26]
    if index == 7:
        ring = [44, 39, 23, 16, 20, 24, 42, 55, 47, 45, 31, 34, 17, 27, 43, 47, 32, 37]
    wire = (ct.c_uint8 * 72)()
    origin = 351.0
    yaw = cmd = angle = 0.0
    frames = []
    l = r = ring[0] * 10
    previous = None
    closed = False
    for i in range(4200):
        yaw += (cmd - yaw) * 0.24
        if index == 4:
            yaw = 0.0
        angle -= yaw * 0.05
        heading = (origin + angle) % 360

        def read(bearing):
            a = (bearing % 360) / 20
            j = int(a)
            return 10 * ((1 - (a - j)) * ring[j] + (a - j) * ring[(j + 1) % 18])

        if index == 5 and previous and previous["state"] == 2 and previous["chosen"] != 255:
            closed = True
        if closed:
            ring[15:18] = [17, 19, 20]
        left = min(550, round(read(angle + 2) + 3 * math.sin(0.73 * i)))
        right = min(550, round(read(angle - 2) + 3 * math.cos(0.85 * i)))
        l += 0.35 * (left - l)
        r += 0.35 * (right - r)
        valid = 1 if index == 6 and i > 65 else 3
        cmd = lib.radar_step(
            100 + i * 50,
            heading,
            (heading + 0.48 * math.sin(i * 0.27)) % 360,
            yaw,
            round(l),
            round(r),
            left,
            right,
            valid,
            (2 if index == 7 else 1) if i == 0 else 0,
            wire,
        )
        packet = decode(bytes(wire[:36]), bytes(wire[36:]))
        if packet is None:
            raise ValueError("Demo lieferte ungültige Radardaten")
        if i % 2 == 0 or not previous or previous["state"] != packet["state"]:
            frames.append(packet)
        previous = packet
        if packet["state"] in (1, 8, 9):
            break
    return frames
