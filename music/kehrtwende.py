"""Kehrtwende. 16 bars at 120 BPM. Mirrored melodies and mechanical brushes."""

import argparse
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, sosfilt

S = 48000
ASSETS = Path(__file__).resolve().parents[1] / "tools/assets/proxi_motors"


def render(path):
    mix = np.zeros((int(32.5 * S), 2))

    def put(at, x, gain, pan=0):
        i = round(at * S)
        end = min(i + len(x), len(mix))
        if end > i:
            mix[i:end] += (
                gain * x[: end - i, None] * np.sqrt([0.5 - 0.5 * pan, 0.5 + 0.5 * pan])
            )

    def tone(t0, n, duration, voice, gain, pan=0):
        t = np.arange(round(S * duration)) / S
        phi = 2 * np.pi * t * 440 * 2 ** ((n - 69) / 12)
        env = np.minimum(1, t / 0.005) * np.minimum(1, (duration - t) / 0.045)
        if voice == "reed":
            phase = phi + 0.035 * np.sin(t * 35) * np.minimum(1, t * 3)
            x = (
                np.sin(phase + 0.54 * np.exp(-6 * t) * np.sin(2 * phase))
                + 0.23 * np.sin(phase * 2)
                + 0.18 * np.sin(phase * 3)
            )
            x *= 0.7 + 0.3 * np.exp(-14 * t)
        elif voice == "bass":
            x = np.tanh(
                1.35 * np.sin(phi) + 0.3 * np.sin(2 * phi) + 0.12 * np.sin(phi * 4)
            ) * np.exp(-1.6 * t)
        else:
            x = (
                np.sin(phi + 1.6 * np.exp(-14 * t) * np.sin(2.005 * phi))
                + 0.33 * np.sin(phi * 3.008)
            ) * np.exp(-6 * t)
        put(t0, x * env, gain, pan)
        if voice == "reed":
            put(t0 + 0.375, x * env, 0.16 * gain, -0.5)
            put(t0 + 0.75, x * env, 0.08 * gain, 0.55)

    def brush(name, lo, sec):
        rate, x = wavfile.read(ASSETS / (name + ".wav"))
        assert rate == S
        t = np.arange(round(sec * S)) / S
        y = sosfilt(butter(2, lo, "high", fs=S, output="sos"), x[2780 : 2780 + len(t)])
        return y / np.max(abs(y)) * np.exp(-t * 3 / sec) * np.minimum(1, t * 750)

    snap = brush("reverse", 1100, 0.22)
    tick = brush("spin", 7400, 0.085)
    step = brush("forward", 1600, 0.3)
    t = np.arange(S // 3) / S
    kick = (
        np.sin(2 * np.pi * (52 * t + 3.1 * (1 - np.exp(-43 * t))))
        * np.exp(-11 * t)
        * np.minimum(1, t * 1200)
    )
    # D minor / Bb / G minor / A7. The reed exchanges places with the mallets.
    chords = [
        (38, [53, 57, 62, 64]),
        (34, [53, 58, 62, 69]),
        (31, [53, 58, 62, 67]),
        (33, [55, 61, 64, 69]),
    ]
    lines = [
        [(0, 69, 2), (3, 72, 1), (4, 74, 3), (10, 77, 2), (13, 76, 2)],
        [(0, 74, 4), (6, 72, 1), (8, 70, 2), (11, 69, 1), (12, 65, 3)],
        [(1, 67, 2), (4, 70, 2), (7, 74, 3), (12, 77, 2), (15, 76, 1)],
        [(0, 76, 3), (5, 73, 2), (8, 69, 2), (11, 67, 1), (14, 64, 2)],
    ]
    for b in range(16):
        t0 = b * 2
        k = [0, 0, 1, 1, 2, 3, 0, 3, 0, 1, 1, 2, 3, 3, 0, 0][b]
        root, ch = chords[k]
        mirror = 1 if b < 8 else -1
        if b == 15:
            for j, n in enumerate([50, 57, 62, 65, 69, 74, 81]):
                tone(t0 + 0.09375 * j, n, 1.4, "keys", 0.26, 0.14 * (j - 3))
            tone(t0, 38, 1.7, "bass", 0.6)
            continue
        for i in [0, 6, 8, 14] if b not in (0, 7) else [0, 8]:
            put(t0 + i * 0.125, kick, 0.62 if not i % 8 else 0.29)
        for i in [4, 12]:
            put(t0 + i * 0.125, snap, 0.65, 0.1 * mirror)
        for i in [2, 3, 6, 10, 11, 14]:
            put(
                t0 + i * 0.125 + 0.009,
                tick,
                0.27 if i % 2 else 0.48,
                0.55 * (-1) ** (i // 2),
            )
        if b in (3, 6, 10, 13):
            for i in (0, 8):
                put(t0 + i * 0.125, step, 0.47, (-0.4 if not i else 0.4) * mirror)
        for i, n in [
            (0, root),
            (5, root + 12),
            (8, root + 7),
            (12, root + 12),
            (14, root + 7),
        ]:
            tone(
                t0 + i * 0.125,
                n,
                0.36 if i % 4 == 0 else 0.19,
                "bass",
                0.49 if not i else 0.35,
            )
        for j in range(8):
            n = ch[j % 4 if mirror == 1 else 3 - j % 4]
            tone(t0 + j * 0.25 + 0.012, n + 12, 0.28, "keys", 0.17, (-1) ** j * 0.48)
        if not b:
            continue
        for i, n, l in lines[k]:
            if mirror < 0:
                i = 16 - i - l
            if b == 14:
                n += 12
            tone(t0 + i * 0.125, n, 0.119 * l, "reed", 0.29, mirror * -0.14)
            if b in (3, 6, 10, 13):
                tone(
                    t0 + i * 0.125 + 0.01, n + 12, 0.12 * l, "keys", 0.20, mirror * 0.37
                )
    mix = np.tanh(mix * 1.1) * 0.84
    mix[-S // 2 :] *= np.linspace(1, 0, S // 2)[:, None]
    with path.open("xb") as f:
        wavfile.write(f, S, np.round(mix * 32767).astype("<i2"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Kehrtwende · d-Moll · 120 BPM")
    parser.add_argument("wav", type=Path)
    render(parser.parse_args().wav)
