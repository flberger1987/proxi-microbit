"""Offline demo running the real C profile, quality checks and motor compensation."""

import ctypes as ct
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from mag_protocol import State, decode_mag, SIZES, WINDOW


class MagnetometerDemo:
    def __init__(self):
        tools = Path(__file__).resolve().parent
        src = tools.parent / "imu_orientation/firmware/src"
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            for name in ("kernel", "bluetooth/services/nus", "settings/settings", "sys/crc"):
                stub = root / "zephyr" / (name + ".h")
                stub.parent.mkdir(exist_ok=True, parents=True)
                stub.touch()
            lib = root / "mag.so"
            subprocess.run(
                [
                    "cc",
                    "-std=c11",
                    "-O2",
                    "-shared",
                    "-fPIC",
                    "-I",
                    str(root),
                    "-I",
                    str(src),
                    str(tools / "mag_sim.c"),
                    str(src / "mag_model.c"),
                    str(src / "heading_filter.c"),
                    str(src / "mahony_filter.c"),
                    "-lm",
                    "-o",
                    str(lib),
                ],
                check=True,
            )
            self.fw = ct.CDLL(str(lib))
        i16 = ct.POINTER(ct.c_int16)
        self.fw.sim_sample.argtypes = [
            i16,
            i16,
            ct.c_int,
            ct.c_int,
            ct.c_int,
            ct.POINTER(ct.c_uint8),
        ]
        self.fw.sim_command.argtypes = [ct.c_char_p]
        self.rng = np.random.default_rng(128)
        self.phase = 0
        self.motor_page = False
        self.last = None
        self.effects = np.array([[45, -20, 14], [-36, 28, -19], [14, 57, -31], [-21, -42, 38]])
        self.fault = False

    def command(self, cmd):
        if cmd == "CAL":
            self.phase = 0
        return self.fw.sim_command(cmd.encode())

    def feed(self, xyz, accel, paired=False, walk=0, turn=0):
        v3 = ct.c_int16 * 3
        buf = (ct.c_uint8 * 128)()
        n = self.fw.sim_sample(
            v3(*np.rint(xyz).astype(int)),
            v3(*np.rint(accel).astype(int)),
            int(paired),
            int(walk),
            int(turn),
            buf,
        )
        data = bytes(buf[:n])
        while data:
            length = SIZES[data[0]]
            packet = decode_mag(data[:length])
            if not packet:
                raise ValueError("Invalid simulated packet")
            data = data[length:]
            if packet["kind"] == "sample":
                self.last = packet
            yield packet

    def advance(self):
        i = self.phase
        self.phase += 1
        walk = turn = 0
        if not self.motor_page:
            # Spherical spiral with a hard-iron translation and anisotropic scale.
            z = 1 - 2 * ((i % 600) + 0.5) / 600
            r = np.sqrt(1 - z * z)
            phi = i * 0.123
            direction = np.array([r * np.cos(phi), r * np.sin(phi), z])
            accel = 1000 * direction
            xyz = np.array([85, -55, 35]) + np.array([530, 395, 460]) * direction
        else:
            accel = np.array([0.0, 0.0, 1000.0])
            xyz = np.array([285.0, -60.0, 445.0])
            if self.last and self.last["state"] == State.TRAIN:
                step = self.last["progress"] // WINDOW
                if step % 2:
                    d = (step // 2) % 4
                    duty = 90 if step < 9 else 53
                    if d < 2:
                        walk = duty if not d else -duty
                    else:
                        turn = duty if d == 2 else -duty
                    xyz += self.effects[d] * duty / 100 * (-1 if self.fault and step >= 9 else 1)
            elif self.last and self.last["state"] in (State.APPLIED, State.DISABLED):
                d = (i // 50) % 4
                duty = 72 if i % 50 < 34 else 0
                walk = (duty, -duty, 0, 0)[d]
                turn = (0, 0, duty, -duty)[d]
                xyz += self.effects[d] * duty / 100
        return self.feed(xyz + self.rng.normal(0, 2.4, 3), accel, self.motor_page, walk, turn)
