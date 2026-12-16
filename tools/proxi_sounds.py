"""Render the actual C tone bank as a band-limited digital preview, without device I/O."""

import argparse
import ctypes as ct
import subprocess
import tempfile
import wave
from functools import lru_cache
from pathlib import Path

import numpy as np

EVENTS = {
    11: ("Aufwachen", "Start"),
    7: ("Frage & Antwort", "A"),
    5: ("Klick", "B"),
    8: ("Pixeltriller", "X"),
    4: ("Radar", "Y"),
    1: ("Suche", "Koppeln"),
    2: ("Angedockt", "Verbunden"),
    3: ("Abschied", "Getrennt"),
    6: ("Stolperer", "Fehler"),
    9: ("Takt", "Kalibrierung"),
    10: ("Geschafft", "Fertig"),
}
EXAMPLE = (11, 7, 5, 8, 4, 1, 2, 3, 6, 9, 10)
RATE = 48000


@lru_cache(maxsize=1)
def library():
    source = (
        Path(__file__).resolve().parents[1]
        / "imu_orientation/firmware/src/sound_bank.c"
    )
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "sounds.so"
        subprocess.run(
            ["cc", "-O2", "-std=c11", "-shared", "-fPIC", str(source), "-o", str(path)],
            check=True,
        )
        lib = ct.CDLL(str(path))
        fn = lib.sound_frame
        word = ct.POINTER(ct.c_uint16)
        fn.argtypes = [ct.c_uint, ct.c_uint, ct.c_uint, word, word]
        fn.restype = ct.c_bool
        lib.dance_lights.argtypes = [ct.c_uint, ct.c_uint]
        lib.dance_lights.restype = ct.c_uint32
        return lib


def bank():
    return library().sound_frame


class Beat(ct.Structure):
    _fields_ = [("pulse", ct.c_int8), ("icon", ct.c_uint8), ("phrase", ct.c_uint16)]

    @property
    def forward(self):
        return self.pulse >= 16

    @property
    def backward(self):
        return self.pulse <= -16

    @property
    def ms(self):
        return (abs(self.pulse) % 16) * 50

    @property
    def motor(self):
        if self.forward:
            return "forward"
        if self.backward:
            return "reverse"
        return "left" if self.pulse < 0 else "right" if self.pulse else None

    @property
    def arrow(self):
        return {"left": "←", "right": "→", "forward": "↑", "reverse": "↓", None: "·"}[
            self.motor
        ]


class Score(ct.Structure):
    _fields_ = [("period", ct.c_uint16), ("count", ct.c_uint16), ("beat", Beat * 48)]

    @property
    def duration(self):
        return self.period * self.count


@lru_cache(maxsize=1)
def scores():
    return (Score * 3).in_dll(library(), "dances")


def notes(event, volume=100):
    fn = bank()
    hz, duty = ct.c_uint16(), ct.c_uint16()
    result = []
    while fn(event, len(result), volume, ct.byref(hz), ct.byref(duty)):
        result.append((hz.value, duty.value))
    return np.array(result, dtype=float)


def _pcm(frames):
    from scipy.signal import butter, resample_poly, sosfilt

    h, d = np.repeat(frames, 4 * RATE // 200, axis=0).T
    phase = np.cumsum(h / (4 * RATE)) % 1
    gate = d / 1000
    pulses = (phase < gate).astype(float) - gate
    samples = resample_poly(pulses, 1, 4)
    filtered = sosfilt(
        butter(3, [180, 7600], btype="bandpass", fs=RATE, output="sos"), samples
    )
    return (np.clip(filtered * 0.52, -0.9, 0.9) * 32767).astype("<i2")


def render(events, volume=100):
    pieces = []
    for event in events:
        frames = notes(event, volume)
        if not len(frames):
            raise ValueError("Unbekannter Klang")
        pieces.extend([frames, np.zeros((50, 2))])
    return _pcm(np.vstack(pieces))


@lru_cache(maxsize=4)
def motor_hit(name):
    """Cleaned, tightly cropped microphone recordings of the actual robot."""
    if name not in ("forward", "reverse", "left", "right", "spin", "run"):
        raise ValueError("Unbekannte Richtung")
    path = Path(__file__).parent / "assets" / "proxi_motors" / (name + ".wav")
    with wave.open(str(path), "rb") as f:
        if (f.getframerate(), f.getsampwidth(), f.getnchannels()) != (RATE, 2, 1):
            raise ValueError("Ungültiges Motor-Sample")
        return np.frombuffer(f.readframes(f.getnframes()), dtype="<i2").astype(float)


def mix_motors(music, score, volume, index):
    # Preserve the recorded pitch, attack and release. For a short impulse
    # shorten only the middle of the sample with a 12 ms crossfade.
    out = music.astype(float)
    fade = RATE * 12 // 1000
    ramp = np.linspace(0, 1, fade)
    for i, b in enumerate(score.beat[: score.count]):
        if not b.pulse:
            continue
        hit = motor_hit(b.motor)
        n = min(len(hit), (b.ms + 100) * RATE // 1000)
        if n < len(hit):
            cut = n // 2
            head = hit[: cut + fade]
            tail = hit[-(n - cut) :]
            hit = np.concatenate(
                (head[:cut], (1 - ramp) * head[cut:] + ramp * tail[:fade], tail[fade:])
            )
        start = i * score.period * RATE // 1000
        out[start : start + n] += hit * (volume / 100) * (0.66 if b.ms >= 250 else 0.54)
    # Longer recordings form a separate percussion bed for the Mac.
    # This never extends the robot's physical motor pulses.
    for beat, stem in (((16, "spin"),), ((20, "run"),), ((24, "spin"), (39, "run")))[
        index
    ]:
        hit = motor_hit(stem)
        start = beat * score.period * RATE // 1000
        out[start : start + len(hit)] += hit * (0.42 * volume / 100)
    peak = np.max(abs(out))
    if peak > 31200:
        out *= 31200 / peak
    return np.rint(out).astype("<i2")


def dance_audio(index, volume=75, motors=True):
    if index not in range(3) or not 0 <= volume <= 100:
        raise ValueError("Ungültige Tanzvorschau")
    s = scores()[index]
    ticks = s.period // 5
    timeline = np.zeros((s.count * ticks, 2))
    for beat in range(s.count):
        phrase = notes(32 + index * 48 + beat, volume)
        assert 0 < len(phrase) < ticks
        timeline[beat * ticks : beat * ticks + len(phrase)] = phrase
    music = _pcm(timeline)
    return mix_motors(music, s, volume, index) if motors else music


def write_dance(path, index, motors=True):
    with wave.open(str(path), "wb") as file:
        file.setnchannels(1)
        file.setsampwidth(2)
        file.setframerate(RATE)
        file.writeframes(dance_audio(index, motors=motors).tobytes())


def write(path, events=EXAMPLE, volume=100):
    pcm = render(events, volume)
    with wave.open(str(path), "wb") as file:
        file.setnchannels(1)
        file.setsampwidth(2)
        file.setframerate(RATE)
        file.writeframes(pcm.tobytes())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wav", type=Path)
    args = parser.parse_args()
    write(args.wav)
    print("  ·  ".join(EVENTS[i][0] for i in EXAMPLE))
