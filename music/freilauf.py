"""FREILAUF / 36 bars of original motor electro, 120 BPM, E minor."""

import argparse
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.ndimage import maximum_filter1d
from scipy.signal import butter, fftconvolve, sosfilt


def render(destination):
    """Render the original recording-based arrangement to a new WAV file."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
    try:
        from proxi_sounds import RATE as S
        from proxi_sounds import motor_hit
    finally:
        sys.path.pop(0)
    R = np.random.default_rng(38)
    tau = 2 * np.pi
    dur = 73.15
    N = round(S * dur)

    def bus():
        return np.zeros((N, 2), dtype=np.float32)

    drum, bass, chord, lead, mechanics, fx = [bus() for _ in range(6)]

    def tt(sec):
        return np.arange(int(sec * S)) / S

    def norm(x):
        return x / max(1e-8, np.max(abs(x)))

    def filt(x, cut, mode="low", order=2):
        return sosfilt(butter(order, cut, btype=mode, fs=S, output="sos"), x, axis=0)

    def fade(x, a=0.004, r=0.024):
        return x * np.minimum(
            np.minimum(
                np.arange(len(x)) / max(1, a * S),
                np.arange(len(x))[::-1] / max(1, r * S),
            ),
            1,
        )

    def trans(x, rate):
        return np.interp(np.arange(0, len(x) - 1, rate), np.arange(len(x)), x)

    def put(dest, x, sec, level=1, pan=0):
        i = round(sec * S)
        if i < 0:
            x = x[-i:]
            i = 0
        j = min(N, i + len(x))
        if j <= i:
            return
        g = (pan + 1) * np.pi / 4
        dest[i:j, 0] += level * np.cos(g) * x[: j - i]
        dest[i:j, 1] += level * np.sin(g) * x[: j - i]

    def freq(note):
        return 440 * 2 ** ((note - 69) / 12)

    hits = {
        k: motor_hit(k) / 32768
        for k in ("left", "right", "forward", "reverse", "spin", "run")
    }
    # Lift the captured 3133 Hz gear whistle into a playable bell, with the
    # click transients still present in the modulator.
    grain = norm(filt(hits["run"], [3050, 3220], "bandpass", 3))[
        round(0.31 * S) : round(0.53 * S)
    ]

    @lru_cache(maxsize=256)
    def key(note, beats, voice):
        f = freq(note)
        sec = beats * 0.125
        t = tt(sec)
        phase = t * f
        if voice == "bass":
            phase += 0.05 * (1 - np.exp(-60 * t))
            x = (
                np.sin(tau * phase)
                + 0.36 * np.sin(tau * 2 * phase + 0.3)
                + 0.2 * np.sin(tau * 3 * phase + 0.6)
            )
            for k in range(4, 13):
                x += 0.46 / k * np.sin(tau * k * phase) * np.exp(-15 * t)
            x = np.tanh(1.35 * x) * (0.76 + 0.24 * np.exp(-8 * t))
        elif voice == "lead":
            phase += 0.019 * np.sin(tau * 5.35 * t) * np.minimum(
                4 * t, 1
            ) - 0.03 * np.exp(-105 * t)
            x = np.sin(tau * phase + 0.5 * np.exp(-19 * t) * np.sin(2 * tau * phase))
            x += (
                0.27 * np.sin(tau * phase * 2 + 0.2)
                + 0.18 * np.sin(tau * phase * 3.008 + 0.3)
                + 0.08 * np.sin(tau * phase * 4.995)
            )
            g = trans(grain, f / 3133.0)
            x[: min(len(g), len(x))] += 0.64 * g[: len(x)]
            x *= 0.43 + 0.56 * np.exp(-13 * t)
        elif voice == "arp":
            x = np.sin(
                tau * phase + np.exp(-17 * t) * 1.3 * np.sin(tau * phase * 3.01)
            ) + 0.38 * np.sin(tau * 2.002 * phase)
            x *= np.exp(-12 * t)
        elif voice == "chip":
            x = sum(np.sin(tau * k * phase) / k for k in [1, 3, 5, 7])
            x *= np.exp(-7 * t)
        else:
            x = sum(np.sin(tau * phase * k + 0.15) / k**1.5 for k in range(1, 6))
            x *= 0.84 + 0.16 * np.sin(tau * 1.6 * t)
        return fade(
            norm(x),
            0.035 if voice == "pad" else 0.004,
            min(sec * 0.34, 0.17 if voice == "pad" else 0.045),
        )

    def note(dst, t, n, l, voice, g, pan=0):
        put(dst, key(n, l, voice), t, g, pan)

    def noiseburst(name, start, duration, pitch, hp, lp, release=0.025):
        x = hits[name][round(start * S) : round((start + duration) * S)]
        return norm(fade(filt(trans(x, pitch), [hp, lp], "bandpass"), 0.001, release))

    # Every drum carries a fragment of the actual motor. The sub is synthesized.
    t = tt(0.45)
    kick = np.sin(
        tau * (49 * t + 2.55 * (1 - np.exp(-t * 48)) + 0.49 * (1 - np.exp(-t * 260)))
    )
    kick = fade(np.tanh(kick * 1.37) * np.exp(-10 * t), 0.001, 0.05)
    click = noiseburst("forward", 0.03, 0.095, 0.43, 700, 4600)
    sn1 = noiseburst("reverse", 0.085, 0.17, 0.87, 400, 9400)
    sn2 = noiseburst("left", 0.195, 0.145, 0.55, 350, 6300)
    hat = noiseburst("spin", 0.53, 0.1, 1.43, 5100, 14000)
    tick = noiseburst("spin", 0.35, 0.055, 1.69, 5700, 14600)
    openhat = noiseburst("right", 0.08, 0.23, 0.96, 3500, 10000)
    t = tt(0.21)
    snap = fade(
        np.sin(tau * (174 * t + 0.92 * (1 - np.exp(-t * 81)))) * np.exp(-23 * t),
        0.001,
        0.035,
    )

    def hit(t, name, vel=1, pan=0):
        if name == "kick":
            put(drum, kick, t, 0.9 * vel)
            put(drum, click, t, 0.28 * vel)
        elif name == "snare":
            put(drum, sn1, t, 0.52 * vel, -0.18)
            put(drum, sn2, t + 0.012, 0.42 * vel, 0.19)
            put(drum, snap, t, 0.5 * vel)
            put(drum, hat, t + 0.026, 0.13 * vel, 0.32)
        else:
            put(drum, {"hat": hat, "tick": tick, "open": openhat}[name], t, vel, pan)

    def motor(t, name, g, pan=0, rate=1, cut=0):
        raw = hits[name]
        if cut:
            raw = fade(raw[: int(S * cut)], 0.002, 0.03)
        put(mechanics, trans(raw, rate), t, g, pan)

    # Bare machine count-in, then the continuous gearbox sweeps in time with the bass.
    for i, name in enumerate(("left", "right", "forward", "reverse")):
        motor(0.5 * i, name, 1.03, (-0.60, 0.60, -0.18, 0.18)[i], 1, 0.48)
    motor(2, "run", 0.95, -0.05)
    motor(4, "spin", 0.66, 0.25)
    for bar in [3, 11, 15, 19, 27, 31]:
        rise = norm(filt(hits["run"][::-1], [1450, 9800], "bandpass"))
        t = np.linspace(0, 1, len(rise))
        put(fx, fade(rise * t**2.5, 0.04, 0.05), bar * 2 + 0.07, 0.36, 0.25)
    for p, n in enumerate([76, 79, 83, 86, 88]):
        note(lead, 2.25 + p * 0.375, n, 1.5, "arp", 0.18, -0.4 + 0.2 * p)
    # Em–C–G–D with Am and B for the eight-second breakdown.
    H = {
        "Em": (40, [55, 59, 64, 66]),
        "C": (36, [55, 59, 60, 64]),
        "G": (31, [55, 59, 62, 69]),
        "D": (38, [54, 57, 62, 64]),
        "Am": (33, [55, 57, 60, 64]),
        "B": (35, [54, 59, 63, 69]),
    }
    changes = (
        ["Em", "C", "G", "D"] * 4
        + ["Am", "C", "Em", "B"]
        + ["Em", "C", "G", "D"] * 2
        + ["Am", "C", "D", "B", "Em", "C", "D", "Em"]
    )
    # First four beats share the Doppelbeat firmware phrase 5086 / 0400 / 0585 / 6070.
    hooks = [
        [
            (0, 76, 1.65),
            (2, 83, 0.92),
            (3, 79, 1.45),
            (5, 71, 2.65),
            (9, 76, 0.9),
            (10, 83, 0.85),
            (11, 76, 0.75),
            (12, 79, 1.55),
            (14, 81, 1.6),
        ],
        [
            (0, 79, 2.7),
            (3, 76, 0.85),
            (4, 72, 1.8),
            (7, 71, 0.85),
            (8, 72, 1.7),
            (10, 76, 1.75),
            (13, 79, 0.9),
            (14, 76, 1.55),
        ],
        [
            (0, 74, 1.7),
            (2, 79, 0.8),
            (3, 83, 1.6),
            (5, 86, 2.5),
            (9, 83, 1.45),
            (11, 81, 0.8),
            (12, 79, 1.7),
            (14, 74, 1.5),
        ],
        [
            (0, 78, 2.3),
            (3, 81, 1.5),
            (6, 78, 0.9),
            (7, 76, 0.8),
            (8, 74, 2.75),
            (12, 69, 1.7),
            (14, 71, 1.35),
        ],
    ]
    alt = [
        [
            (0, 76, 2.7),
            (3, 72, 1.5),
            (6, 69, 2),
            (9, 72, 0.9),
            (10, 76, 1.5),
            (12, 79, 3),
        ],
        [
            (0, 79, 0.8),
            (1, 76, 0.8),
            (2, 72, 1.5),
            (5, 76, 1.5),
            (8, 79, 1.9),
            (11, 83, 0.8),
            (12, 84, 2.6),
        ],
        [
            (0, 86, 2.1),
            (3, 81, 1.8),
            (6, 78, 2),
            (9, 74, 1.5),
            (11, 76, 0.8),
            (12, 78, 3),
        ],
        [
            (0, 75, 1.7),
            (2, 78, 0.9),
            (3, 83, 1.7),
            (6, 81, 1.5),
            (8, 78, 2),
            (10, 75, 2),
            (12, 71, 1.7),
            (14, 75, 1.7),
        ],
    ]
    kick_times = []
    for bar in range(2, 36):
        base = bar * 2
        root, triad = H[changes[bar]]
        breakdown = 16 <= bar <= 19
        heavy = 8 <= bar < 16 or 20 <= bar <= 31

        def when(i, base=base):
            return base + i * 0.125 + (0.013 if i % 2 else 0)

        if bar < 35:
            for j, k in enumerate(triad):
                if bar < 4 and j > 1:
                    continue
                t = base + j * 0.014
                for sign in (-1, 1):
                    note(
                        chord,
                        t,
                        k + sign * 0.055,
                        15.75,
                        "pad",
                        (0.065 if heavy else 0.052),
                        (0.2 + 0.14 * j) * sign,
                    )
        if breakdown:
            if bar in (16, 18):
                motor(
                    base,
                    "run" if bar == 16 else "spin",
                    1.18,
                    -0.2 if bar == 16 else 0.2,
                )
                note(bass, base, root, 14, "bass", 0.31)
            if bar == 17:
                for j, k in enumerate(
                    ("left", "right", "reverse", "forward", "left", "right")
                ):
                    motor(
                        when([0, 3, 6, 9, 12, 14][j]), k, 0.8, (-1) ** j * 0.48, 1, 0.25
                    )
            if bar == 19:
                for j in (0, 4, 8, 10, 12, 13, 14):
                    hit(when(j), "snare", 0.42 + 0.035 * j)
                    note(
                        lead,
                        when(j),
                        [59, 63, 66, 69][(j // 2) % 4] + 12,
                        0.8,
                        "chip",
                        0.23,
                        0.22,
                    )
            else:
                for i, k in enumerate([triad[0], triad[2], triad[1], triad[-1]]):
                    note(
                        lead,
                        when(2 + i * 4),
                        k + 12,
                        2.45,
                        "arp",
                        0.19,
                        0.3 * (-1) ** i,
                    )
            continue
        kicks = [0, 4, 8, 12] if heavy else [0, 6, 8, 11]
        if bar in (2, 3):
            kicks = [0, 8]
        if bar in (7, 11, 15, 23, 27, 31):
            kicks = [0, 4, 8, 11]
        if bar == 35:
            kicks = [0]
        for i in kicks:
            t = when(i)
            hit(t, "kick", 1 if i % 4 == 0 else 0.79)
            kick_times.append(t)
        if bar < 35:
            for i in [4, 12]:
                hit(when(i) + 0.004, "snare", 0.9 if heavy else 0.8)
            if bar % 2:
                hit(when(15), "snare", 0.24)
            for i in (2, 6, 10, 14):
                hit(
                    when(i),
                    "open" if i in (6, 14) and heavy else "hat",
                    0.25 if heavy else 0.19,
                    -0.36 if i % 8 == 2 else 0.36,
                )
            if heavy:
                for i in [1, 3, 7, 9, 11, 13, 15]:
                    hit(
                        when(i),
                        "tick",
                        0.09 + 0.04 * (i % 4 == 3),
                        0.54 * (-1) ** (i // 2),
                    )
            if bar >= 4:
                # One recognizable mechanical answer every bar, plus a clipped second strike.
                motor(
                    when(7 if bar % 2 else 10),
                    ["left", "right", "forward", "reverse"][bar % 4],
                    0.63,
                    0.43 * (-1) ** bar,
                    1,
                    0.34,
                )
                motor(
                    when(14 if not bar % 2 else 2),
                    ["forward", "reverse", "left", "right"][bar % 4],
                    0.41,
                    -0.49 * (-1) ** bar,
                    0.8,
                    0.18,
                )
            if bar % 4 == 3:
                for j in range(3):
                    motor(
                        when(13 + j),
                        "reverse",
                        0.50 + 0.1 * j,
                        0.38 * (j - 1),
                        0.68 + j * 0.27,
                        0.10,
                    )
        if bar == 35:
            note(bass, base, 40, 12, "bass", 0.46)
            for j, k in enumerate([64, 71, 76, 79, 83, 88]):
                note(lead, base + j * 0.115, k, 3.8, "arp", 0.26, 0.17 * (j - 2.5))
            motor(base + 0.82, "reverse", 0.91, 0.1)
            continue
        if bar < 4:
            line = [(0, 0, 3), (6, 12, 2), (8, 0, 3), (14, 7, 1)]
        elif heavy:
            line = [
                (0, 0, 1.7),
                (2, 12, 1.5),
                (5, 0, 1.7),
                (7, 7, 0.85),
                (9, 0, 1.7),
                (11, 12, 0.87),
                (13, 7, 1.5),
                (15, 0, 0.8),
            ]
        else:
            line = [
                (0, 0, 2.8),
                (3, 7, 1),
                (5, 12, 1.6),
                (8, 0, 2.4),
                (11, 0, 1.75),
                (14, 12, 1.6),
            ]
        for i, k, l in line:
            note(bass, when(i), root + k, l, "bass", 0.495 if k == 0 else 0.32)
        if bar >= 3:
            for i in range(0, 16, 2 if bar < 20 or bar >= 32 else 1):
                if i % 4 == 0:
                    continue
                n = triad[[0, 1, 2, 3, 2, 1, 3, 2][i % 8]] + (12 if i % 4 == 3 else 0)
                note(
                    chord,
                    when(i),
                    n,
                    1.1,
                    "arp",
                    0.16 if heavy else 0.115,
                    0.56 * (-1) ** (i // 2),
                )
        if bar < 4:
            continue
        line = alt[bar % 4] if 28 <= bar < 32 else hooks[bar % 4]
        if bar in (12, 13, 14, 15):
            line = [(i, k - 12, l) for i, k, l in line if i < 9]
            for j in range(4):
                note(
                    lead,
                    when(9 + j * 1.72),
                    triad[j] + 12,
                    1.2,
                    "chip",
                    0.25,
                    0.25 * (-1) ** j,
                )
        if bar == 34:
            line = hooks[3]
        for i, k, l in line:
            note(lead, when(i), k, l, "lead", 0.31 if bar < 32 else 0.25)
            if bar in range(20, 28) or bar in range(8, 12):
                note(lead, when(i) + 0.012, k - 12, l, "chip", 0.20, 0.12)
            if bar in range(24, 28) and i % 2:
                note(lead, when(i) + 0.018, k + 7, l, "arp", 0.127, -0.35)
    # Ping-pong echoes, a short stereo room and beat-synchronous bass ducking.
    for num, gain in ((1, 0.19), (2, 0.09), (3, 0.045)):
        shift = int(S * 0.375 * num)
        fx[shift:] += (
            gain * lead[:-shift, ::-1] * [1, 0.49]
            if num % 2
            else gain * lead[:-shift] * [0.46, 1]
        )
    for ch in range(2):
        t = tt(1.02)
        ir = R.normal(size=len(t)) * np.exp(-t * 5.2)
        ir[: int(0.017 * S)] = 0
        ir = filt(ir, [480, 6500], "bandpass")
        ir /= np.sqrt(np.sum(ir**2))
        fx[:, ch] += fftconvolve(
            0.135 * lead[:, ch] + 0.075 * mechanics[:, ch] + 0.09 * chord[:, ch], ir
        )[:N]
    for onset in kick_times:
        pos = round(onset * S)
        t = tt(0.30)
        bass[pos : pos + len(t)] *= (1 - 0.64 * np.exp(-t * 15))[:, None]
        chord[pos : pos + len(t)] *= (1 - 0.44 * np.exp(-t * 12))[:, None]
    mix = filt((drum + bass + chord + lead + mechanics + fx), 29, "high")
    mix = np.tanh(mix * 1.04)
    peak = maximum_filter1d(np.max(abs(mix), axis=1), int(0.052 * S))
    mix *= 0.88 * np.minimum(1, 0.945 / (peak + 1e-6))[:, None]
    mix[-round(0.9 * S) :] *= np.linspace(1, 0, round(0.9 * S))[:, None]
    pcm = np.rint(mix * 32767).astype("<i2")
    with destination.open("xb") as file:
        wavfile.write(file, S, pcm)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Freilauf · Proxi · e-Moll · 120 BPM · 36 Takte"
    )
    parser.add_argument(
        "wav", type=Path, help="Zieldatei für die Stereofassung (48 kHz, 16 Bit)"
    )
    args = parser.parse_args()
    if args.wav.exists():
        parser.error("Die Zieldatei existiert bereits.")
    render(args.wav)
    print(args.wav)
