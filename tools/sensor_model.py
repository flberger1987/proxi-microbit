#!/usr/bin/env python3
"""Replay synthetic LSM303AGR traces through the firmware's actual C filter.

Run with Python >=3.10, NumPy, a host C compiler and optionally Matplotlib.
All physical assumptions are explicit. No attached device or radio is used.
"""
import argparse
import ctypes as ct
from itertools import product
from pathlib import Path
import subprocess
import tempfile

import numpy as np

SRC = Path(__file__).resolve().parents[1] / "imu_orientation/firmware/src"
# See ST LSM303AGR tables 3 and 10. Simulate independent noise per axis at
# 100 Hz with high resolution and offset cancellation, then sample at 20 Hz.
ACC_NOISE_G, ACC_STEP_G = 0.003, 0.001
MAG_NOISE_GAUSS, MAG_STEP_GAUSS = 0.003, 0.0015
G = 9.80665

WRAPPER = """
#include "heading_filter.h"
void replay(int n, const float x[][8], float out[][3], const float *params)
{
    struct heading_filter f = {0};
    struct heading_tuning q = heading_defaults;
    if (params) q = (struct heading_tuning){params[0], params[1], params[2], params[3]};
    for (int i = 0; i < n; i++) {
        out[i][2] = heading_step(&f, &q, (uint32_t)x[i][0], x[i][1], x[i]+2, x[i]+5);
        out[i][0] = f.theta;
        out[i][1] = f.omega;
    }
}
"""


def compile_filter(tmp):
    source, lib = Path(tmp) / "wrapper.c", Path(tmp) / "filter.so"
    source.write_text(WRAPPER)
    subprocess.run(["cc", "-std=c11", "-O2", "-shared", "-fPIC", "-I", str(SRC),
                    str(source), str(SRC / "heading_filter.c"), str(SRC / "mahony_filter.c"),
                    "-lm", "-o", str(lib)], check=True)
    fn = ct.CDLL(str(lib)).replay
    array = np.ctypeslib.ndpointer(np.float32, flags="C_CONTIGUOUS")
    fn.argtypes = [ct.c_int, array, array, ct.POINTER(ct.c_float)]
    fn.restype = None

    def replay(x, settings=None):
        out = np.empty((len(x), 3), dtype=np.float32)
        params = None if settings is None else (ct.c_float * 4)(*settings)
        fn(len(x), x, out, params)
        return out
    return replay


def scenario(seed, disturbance=True):
    rng = np.random.default_rng(seed)
    t = np.arange(0, 40, 0.01)
    motor = np.select([(t >= 6) & (t < 12), (t >= 15) & (t < 22),
                       (t >= 25) & (t < 32)], [-70, 52, -45], 0)
    # Independent plant, uncertain traction and asymmetric acceleration.
    gain = rng.uniform(0.31, 0.47)
    w = np.zeros_like(t)
    for i in range(1, len(t)):
        target = -gain * motor[i] * (0.25 if 27 <= t[i] < 30 else 1)
        tau = 0.85 if abs(target) > abs(w[i-1]) else 0.26
        w[i] = target + (w[i-1] - target) * np.exp(-0.01 / tau)
    w[(t >= 34) & (t < 37)] = 14  # external rotation with idle motor
    angle = 348 + np.cumsum(w) * 0.01
    yaw = np.radians(angle)
    # Synthetic local field in gauss. Ideal calibration, no geographic claim.
    horizontal = rng.uniform(0.17, 0.26)
    z = 0.43
    gait = 2*np.pi*rng.uniform(1.05, 1.50)*t
    roll = 0.021*np.sin(gait)
    pitch = 0.013*np.cos(gait)
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    x, y = horizontal*np.cos(yaw), -horizontal*np.sin(yaw)
    mag = np.column_stack((cp*x-sp*z, sr*sp*x+cr*y+sr*cp*z, cr*sp*x-sr*y+cr*cp*z))
    acc = np.column_stack((-sp+0.035*np.cos(gait), sr*cp+0.05*np.sin(gait), cr*cp))
    if disturbance:
        mag[(t >= 19.0) & (t < 19.2)] += [0.20, -0.07, 0.26]
        acc[(t >= 11) & (t < 11.1), 0] += 1.2
    acc += rng.normal(0, ACC_NOISE_G, acc.shape)
    mag += rng.normal(0, MAG_NOISE_GAUSS, mag.shape)
    acc = G * ACC_STEP_G * np.round(acc / ACC_STEP_G)
    mag = MAG_STEP_GAUSS * np.round(mag / MAG_STEP_GAUSS)
    data = np.column_stack((np.round(t*1000), motor, acc, mag))
    return np.ascontiguousarray(data[::5], dtype=np.float32), np.column_stack((angle % 360, w))[::5]


def old_filter(data):
    """0db7ac6 at 10 Hz. P10 stays zero. Evaluate with a 20 Hz zero-order hold."""
    u = data[::2].astype(float)
    ref = u[:, 2:5].copy()
    ref /= np.linalg.norm(ref, axis=1)[:, None]
    for i in range(1, len(ref)):
        ref[i] = ref[i-1]*0.95 + 0.05*ref[i]
        ref[i] /= np.linalg.norm(ref[i])
    gx, gy, gz = ref.T
    r, p = np.arctan2(gy, gz), np.arctan2(-gx, np.hypot(gy, gz))
    x, y, z = u[:, 5:].T
    mx = x*np.cos(p) + np.sin(p)*(np.sin(r)*y + np.cos(r)*z)
    my = y*np.cos(r) - z*np.sin(r)
    obs = np.degrees(np.arctan2(-my, mx)) % 360
    theta, omega, var = obs[0], 0, 10
    result = [(theta, omega)]
    for measurement, motor in zip(obs[1:], u[1:, 1]):
        theta += 0.1*omega
        omega = (2*omega - 0.4*motor) / 3
        var += 0.5
        gain = var/(var+3)
        theta = (theta + gain*((measurement-theta+180) % 360 - 180)) % 360
        var *= 1-gain
        result.append((theta, omega))
    return np.repeat(result, 2, axis=0)


def errors(est, truth):
    err = est[:, :2] - truth
    err[:, 0] = (err[:, 0] + 180) % 360 - 180
    return err


def metrics(traces, predict):
    e = np.vstack([errors(predict(x), truth) for x, truth in traces])
    heading, rate = np.sqrt(np.mean(e**2, axis=0))
    return np.array([heading, rate, np.percentile(abs(e[:, 0]), 95)])


def optimize(replay):
    train = [scenario(i, i % 2 == 0) for i in range(8)]
    def score(params):
        values = metrics(train, lambda x: replay(x, params))
        return values @ [1, 0.45, 0.1]  # weights in 1, seconds, 1
    grid = product([0.1, 0.5, 1, 2, 5], [10, 30, 60, 120, 240, 480, 960], [2, 4, 6, 10, 16], [0.30, 0.45, 0.6, 0.85, 1.0, 1.3])
    best = min(grid, key=score)
    print("Trainingsraster (Q Winkel, Q Rate, R, tau):", best)
    return best


def plot(path, x, truth, old, new):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = x[:, 0]/1000
    fig, axes = plt.subplots(2, 1, figsize=(11, 6.4), sharex=True)
    fig.subplots_adjust(left=.095, right=.97, top=.78, bottom=.14, hspace=.17)
    fig.text(.095, .92, "Wie gut erkennt Proxi eine Drehung?", fontsize=19, weight="bold")
    fig.text(.095, .868, "Simulierter LSM303AGR  /  Testlauf 101  /  Keine Messfahrt",
             color="#455469", fontsize=11)
    for ax in axes:
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.grid(axis="y", alpha=.2)
        ax.axvspan(19, 19.2, color="#eabc50", alpha=.45)
        ax.axvspan(34, 37, color="#55b5ad", alpha=.13)
        ax.set_xlim(0, 40)
    for data, name, color in [(old, "Ausgangsstand", "#ba5522"), (new, "Neuer Filter", "#05766f")]:
        axes[0].plot(t, errors(data, truth)[:, 0], label=name, color=color, lw=1.6)
        axes[1].plot(t, data[:, 1], color=color, lw=1.6)
    axes[1].plot(t, truth[:, 1], "--", color="#222e46", lw=1.2, label="Vorgegebene Drehrate")
    axes[0].set_ylabel("Kursfehler (°)")
    axes[1].set_ylabel("Drehrate (°/s)")
    axes[1].set_xlabel("Zeit (s)")
    lines = [*axes[0].lines, axes[1].lines[-1]]
    fig.legend(lines, [l.get_label() for l in lines], loc="upper left",
               bbox_to_anchor=(.085, .852), ncol=3, frameon=False)
    fig.text(.095, .034, "19 s   Magnetische Störung     /     27–30 s   Schlupf     /     34–37 s   Drehung ohne Motorbefehl", fontsize=10)
    fig.savefig(path, dpi=155)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--optimize", action="store_true")
    parser.add_argument("--plot", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        replay = compile_filter(tmp)
        if args.optimize:
            optimize(replay)
        for disturbed in (False, True):
            traces = [scenario(i, disturbed) for i in range(100, 120)]
            print("Mit Störung" if disturbed else "Ohne Störung")
            for name, predict in [("Alt", old_filter), ("Firmware", replay)]:
                h, r, p = metrics(traces, predict)
                print(f"{name:10s} Kurs-RMSE {h:.3f}°   Drehraten-RMSE {r:.3f}°/s   P95 Kurs {p:.3f}°")
        if args.plot:
            x, truth = scenario(101)
            plot(args.plot, x, truth, old_filter(x), replay(x))


if __name__ == "__main__":
    main()
