#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Proxi P12. Sprungantwort und synchrone IR-Messung am weißen Karton bei 25 cm."""
import argparse
import asyncio
import csv
import json
import math
import struct
import time
from collections import defaultdict
from contextlib import asynccontextmanager
from datetime import datetime
from pathlib import Path
import native

import numpy as np
from display_text import Message, render
from ir_compare import FULL_SCALE, RX, TX

ROOT = native.DATA / "messungen" / "ir"
HELLO = b"IRP1:P12:4:2000"
HEADER = struct.Struct("<BBHBBHH")
HALVES = (2000, 1064, 794, 500, 333, 250, 200, 150, 125, 100)
PLAN = (0, 1, *HALVES)
TARGET, EMPTY = "weiss_25cm", "frei"
SIDES = ("L", "R")
LIGHTS = ("gedaempft", "hell")
# The 40 µs trace uses the same acquisition time as the frequency sweep.
# The shorter 10 µs acquisition is an independent bandwidth diagnostic.
STEPS = {0: (40, 50, 40), 1: (100, 20, 10)}  # samples/phase, spacing, acquisition µs


def length(code):
    return 3 * STEPS[code][0] if code in STEPS else 9


def hz(code):
    return 500000 / code


class Probe:
    def __init__(self, client):
        self.client = client
        self.queue = asyncio.Queue()
        self.seq = 0

    def notify(self, _sender, data):
        if data == HELLO or data[:1] == b"\xd5":
            self.queue.put_nowait(bytes(data))

    async def handshake(self):
        await asyncio.wait_for(self.client.write_gatt_char(RX, b"IRP?", response=True), 4)
        try:
            if await asyncio.wait_for(self.queue.get(), 3) == HELLO:
                return
        except asyncio.TimeoutError:
            pass
        raise RuntimeError("Kein Messmodus. Neue Firmware prüfen und Proxi mit gedrückter Taste A einschalten.")

    async def trace(self, side, gain, code):
        for attempt in range(3):
            self.seq = self.seq % 65535 + 1
            ch = SIDES.index(side)
            request = struct.pack("<4sHBBH", b"IRP1", self.seq, ch, gain, code)
            await asyncio.wait_for(self.client.write_gatt_char(RX, request, response=True), 4)
            values = []
            deadline = time.monotonic() + 5
            try:
                while len(values) < length(code):
                    packet = await asyncio.wait_for(self.queue.get(), deadline - time.monotonic())
                    if len(packet) < HEADER.size:
                        continue
                    magic, error, seq, channel, level, mode, start = HEADER.unpack_from(packet)
                    if magic != 0xd5 or seq != self.seq:
                        continue
                    if error:
                        raise RuntimeError(Message("Firmwarefehler {} bei Kanal {}, Messcode {}.", error, side, code))
                    body = packet[HEADER.size:]
                    if ((channel, level, mode, start) != (ch, gain, code, len(values))
                            or not body or len(body) % 2):
                        break
                    values.extend(v[0] for v in struct.iter_unpack("<h", body))
                if len(values) == length(code):
                    return values
            except asyncio.TimeoutError:
                pass
            print(f"  Unvollständige Übertragung {attempt+1}/3, Kanal {side}.")
        raise RuntimeError("Keine vollständige Rohdatenfolge. BLE-Verbindung prüfen.")


@asynccontextmanager
async def connect(address):
    from bleak import BleakClient, BleakScanner
    device = address or await BleakScanner.find_device_by_name("Ozzy", timeout=12)
    if not device:
        raise RuntimeError("Ozzy nicht gefunden. Dashboard schließen und Proxi mit A starten.")
    async with BleakClient(device, timeout=15) as client:
        probe = Probe(client)
        await client.start_notify(TX, probe.notify)
        await probe.handshake()
        yield probe


def clipped(values):
    return max(values) >= 4090 or min(values) < -32


async def choose_gain(probe, side):
    # Gain stays fixed across target, empty scene and all frequencies of one light.
    for gain in range(len(FULL_SCALE)):
        values = await probe.trace(side, gain, 0)
        if max(values) < 3800 and not clipped(values):
            return gain
    raise RuntimeError(Message("Kein nutzbarer ADC-Bereich für {}. Licht und Aufbau prüfen.", side))


async def record_block(probe, folder, light, scene, gains, repeats, progress=None, on_step=None):
    target = folder / f"{light}-{scene}.jsonl"
    tmp = target.with_suffix(".partial")
    with tmp.open("w", encoding="utf-8") as stream:
        for i in range(repeats):
            # Alternate the order to reduce drift bias across channels and frequencies.
            order = PLAN if i % 2 == 0 else PLAN[::-1]
            for code in order:
                for side in SIDES if i % 2 == 0 else SIDES[::-1]:
                    gain = gains[side]
                    values = await probe.trace(side, gain, code)
                    if code == 0 and on_step:
                        on_step(side, gain, values)
                    row = dict(light=light, scene=scene, repeat=i, code=code, side=side,
                               gain=gain, clipped=clipped(values), adc=values)
                    stream.write(json.dumps(row, separators=(",", ":"))+"\n")
            stream.flush()
            if progress:
                progress(i+1, repeats)
            else:
                print(f"  {light} · {scene} · {i+1}/{repeats} Durchläufe", flush=True)
    tmp.replace(target)


async def measure(probe, folder, repeats, ask=input):
    for light in LIGHTS:
        if (folder / f"{light}-{EMPTY}.jsonl").exists():
            continue
        if light == "hell":
            reply = await asyncio.to_thread(ask, "Vergleich bei hellerem Licht aufnehmen? [j/N] ")
            if reply.lower().strip() != "j":
                break
        print("\n" + ("Licht gedämpft einstellen." if light == "gedaempft" else "Licht erhöhen."))
        print("Beleuchtung und Position des Proxi für beide Aufnahmen beibehalten.")
        target = folder / f"{light}-{TARGET}.jsonl"
        if not target.exists():
            reply = await asyncio.to_thread(ask, "Matte weiße Karte bei 25 cm ab Visier, Hände weg. [Enter/q] ")
            if reply.strip().lower() == "q":
                return
            gains = {s: await choose_gain(probe, s) for s in SIDES}
            print(f"ADC-Endwerte links {FULL_SCALE[gains['L']]} mV, rechts {FULL_SCALE[gains['R']]} mV.")
            await record_block(probe, folder, light, TARGET, gains, repeats)
        else:
            gains = {}
            with target.open() as stream:
                for line in stream:
                    row = json.loads(line)
                    gains[row["side"]] = row["gain"]
        reply = await asyncio.to_thread(ask, "Karte ganz entfernen, freie Sicht herstellen. [Enter/q] ")
        if reply.strip().lower() == "q":
            return
        await record_block(probe, folder, light, EMPTY, gains, repeats)


def read_data(folder, light, repeats):
    data = defaultdict(list)
    gains = {}
    seen = set()
    for scene in (TARGET, EMPTY):
        with (folder / f"{light}-{scene}.jsonl").open() as stream:
            for line in stream:
                r = json.loads(line)
                side, level, code, rep = r["side"], r["gain"], r["code"], r["repeat"]
                key = scene, side, code, rep
                if (r["light"] != light or r["scene"] != scene or key in seen or
                        side not in SIDES or code not in PLAN or not 0 <= rep < repeats or
                        not 0 <= level < len(FULL_SCALE) or len(r["adc"]) != length(code)
                        or gains.setdefault(side, level) != level):
                    raise ValueError(Message("Widersprüchliche Daten bei {}.", key))
                seen.add(key)
                if not clipped(r["adc"]):
                    data[scene, side, code].append(np.array(r["adc"]) * FULL_SCALE[level] / 4096)
    if len(seen) != 4 * len(PLAN) * repeats:
        raise ValueError("Unvollständige Messreihe.")
    return data, gains


def settling(y, end_us, goal):
    # Require the entire remaining tail to stay within ±5% for >=20% of the phase.
    outside = np.flatnonzero(np.abs(y-goal) > .05)
    index = int(outside[-1]+1) if outside.size else 0
    return int(end_us[index]) if index <= len(y)*.8 else None


def step_metrics(target, empty, code, lsb, minimum):
    n, tick, tacq = STEPS[code]
    times = np.arange(n)*tick + 2 + tacq
    info = dict(anstieg_us=None, abfall_us=None, hub_mv=None, status="Zu viele ungültige Spuren")
    if min(len(target), len(empty)) < minimum:
        return info, None
    curves = []
    for group in (target, empty):
        traces = np.array(group).reshape((-1, 3, n))
        baseline = np.median(traces[:, 0, n//2:], axis=1)
        curves.append(np.median(traces - baseline[:, None, None], axis=0))
    net = curves[0] - curves[1]
    plateau = float(np.median(net[1, -n//5:]))
    info["hub_mv"] = plateau
    noise = max(lsb, float(np.std(net[0, n//2:])))
    if plateau < 8 * noise:
        info["status"] = "Signal zu schwach"
    else:
        normalized = net / plateau
        rise = settling(normalized[1], times, 1.0)
        fall = settling(normalized[2], times, 0.0)
        info.update(anstieg_us=rise, abfall_us=fall,
                    status="OK" if rise and fall else "Keine stabile 5-Prozent-Zone in 2 ms")
    return info, (times, net)


def demodulate(values):
    # Symmetric dark subtraction, four active windows surrounded by five dark ones.
    traces = np.asarray(values)
    return (traces[:, 1::2] - .5*(traces[:, :-1:2]+traces[:, 2::2])).mean(axis=1)


def frequency_metrics(target, empty, half, step, lsb, minimum):
    info = dict(halbperiode_us=half, hz=hz(half), gueltig_karte=len(target),
                gueltig_frei=len(empty), signal_mv=None, rauschen_mv=None, snr_db=None,
                anteil=None, status="Zu viele ungültige Spuren")
    if min(len(target), len(empty)) < minimum:
        return info
    a, b = demodulate(target), demodulate(empty)
    signal = float(a.mean() - b.mean())
    sigma = max(math.hypot(a.std(ddof=1), b.std(ddof=1)), lsb/math.sqrt(12))
    snr = 20 * math.log10(signal/sigma) if signal > 0 else None
    amp = step["hub_mv"]
    ratio = signal/amp if amp and amp > 0 else None
    if step["status"] != "OK":
        status = "Sprungantwort unklar"
    elif half - 48 < max(step["anstieg_us"], step["abfall_us"]):
        status = "Messfenster beginnt zu früh"
    elif ratio is None or not .80 <= ratio <= 1.20:
        status = "Signal weicht vom Plateau ab"
    elif snr is None or snr < 12:
        status = "Signal-Rausch-Abstand zu gering"
    else:
        status = "OK"
    info.update(signal_mv=signal, rauschen_mv=sigma, snr_db=snr, anteil=ratio, status=status)
    return info


def recommend(rows, lights):
    scores = {}
    expected = {(light, side) for light in lights for side in SIDES}
    for half in HALVES:
        batch = [r for r in rows if r["halbperiode_us"] == half]
        if (len(batch) == len(expected) and {(r["licht"], r["seite"]) for r in batch} == expected
                and batch and all(r["status"] == "OK" for r in batch)):
            scores[half] = min(r["snr_db"] for r in batch)
    if not scores:
        return None
    # Prefer shorter illumination if the worst-case SNR is within 1 dB of best.
    fastest = min(k for k in scores if scores[k] >= max(scores.values()) - 1)
    return fastest, scores[fastest]


def csv_table(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def analyze(folder):
    meta = json.loads((folder/"session.json").read_text())
    if meta["protocol"] != HELLO.decode():
        raise ValueError("Andere Firmware-Protokollversion.")
    repeats = meta["repeats"]
    minimum = max(4, math.ceil(.8*repeats))
    lights = [l for l in LIGHTS if (folder/f"{l}-{EMPTY}.jsonl").exists()]
    if not lights:
        print("Noch kein vollständiges Paar aus Karte und freier Sicht.")
        return
    steps, freqs, plots = [], [], {}
    report = ["SIMULATION · keine Hardwaremessung" if meta["demo"] else "Proxi · IR-Messung an P12",
              Message("Ziel 25 cm, {} Wiederholungen je Seite und Lichtstufe.", repeats)]
    for light in lights:
        data, gains = read_data(folder, light, repeats)
        for side in SIDES:
            fs = FULL_SCALE[gains[side]]
            tag = dict(licht=light, seite=side, bereich_mv=fs)
            for code in STEPS:
                step, wave = step_metrics(data[TARGET, side, code], data[EMPTY, side, code],
                                          code, fs/4096, minimum)
                steps.append(dict(**tag, taktraster_us=STEPS[code][1], adc_us=STEPS[code][2], **step))
                if code == 0:
                    ref = step
                    plots[light, side] = wave
                    text = step["status"]
                    if text == "OK":
                        text = Message("Anstieg {} µs, Abfall {} µs", step['anstieg_us'], step['abfall_us'])
                    report.append(Message("{} · {} · {}", 'Gedämpft' if light == LIGHTS[0] else 'Hell', side, text))
                elif ref["hub_mv"] and step["hub_mv"] and abs(step["hub_mv"]/ref["hub_mv"]-1) > .1:
                    report.append(Message("  {} · Hub bei 10 und 40 µs Erfassungszeit weicht um über 10 % ab.", side))
            for half in HALVES:
                row = frequency_metrics(data[TARGET, side, half], data[EMPTY, side, half],
                                        half, ref, fs/4096, minimum)
                freqs.append(dict(**tag, **row))
    choice = recommend(freqs, lights)
    if choice:
        half, score = choice
        report.append(Message("Gemeinsamer Kandidat {} Hz · Halbperiode {} µs · schwächster Signal-Rausch-Abstand {} dB.", format(hz(half), ".1f"), half, format(score, ".1f")))
    else:
        report.append("Keine gemeinsame Frequenz erfüllt die Kriterien. Messpunkte prüfen.")
    report.append("Einschwingen im 5-%-Band am Ende des ADC-Fensters, Referenz 40 µs. "
                  "Die Auflösung der Hauptmessung beträgt 50 µs.")
    csv_table(folder/"einschwingen.csv", steps)
    csv_table(folder/"frequenzen.csv", freqs)
    text = "\n".join(report)
    (folder/"ergebnis.txt").write_text(text+"\n", encoding="utf-8")
    print(text)
    english = "\n".join(render(item, "en") for item in report)
    (folder/"ergebnis.en.txt").write_text(english+"\n", encoding="utf-8")
    for language in ("de", "en"):
        plot(folder, lights, plots, freqs, choice, meta["demo"], language)
    return choice


def plot(folder, lights, waves, rows, choice, demo, language="de"):
    def caption(source):
        return render(source, language)

    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.ticker import FixedLocator, FuncFormatter, NullFormatter
    fig = Figure(figsize=(11, 7.3), facecolor="#0b1118")
    FigureCanvasAgg(fig)
    grid = fig.subplots(2, 2, sharex="row", sharey="row")
    fig.subplots_adjust(left=.085, right=.97, top=.79, bottom=.16, hspace=.36, wspace=.10)
    fig.text(.085, .925, caption("Sprungantwort und Modulationsfrequenz"), fontsize=20, weight="bold", color="#edf4fa")
    label = "SIMULATION  /  keine Messdaten" if demo else "Proxi  /  P12  /  25 cm"
    result = Message("Kandidat {} Hz", format(hz(choice[0]), ".1f")) if choice else "Keine gemeinsame Empfehlung"
    fig.text(.085, .873, f"{caption(label)}     ·     {caption(result)}", fontsize=12, color="#a6bbce")
    for j, side in enumerate(SIDES):
        top, bottom = grid[:, j]
        top.set_title(caption(("Links", "Rechts")[j]), loc="left", fontweight="bold", color="#edf4fa")
        top.axvspan(0, 2, color="#1d3c42")
        for light, color, name in zip(lights, ("#5ce2bc", "#ffbf73"), ("Gedämpft", "Hell")):
            wave = waves[light, side]
            if wave:
                t, net = wave
                x = np.concatenate([t-2000, t, t+2000])/1000
                top.plot(x, net.ravel(), lw=1.6, color=color, label=caption(name))
            group = [r for r in rows if r["licht"] == light and r["seite"] == side]
            bottom.plot([p["hz"] for p in group], [p["snr_db"] for p in group],
                        color=color, lw=1.3, label=caption(name))
            for p in group:
                if p["snr_db"] is not None:
                    bottom.plot(p["hz"], p["snr_db"], "o" if p["status"] == "OK" else "x",
                                color=color, ms=6)
        top.set_xlim(-.6, 4)
        top.set_xlabel(caption("Zeit ab Einschalten (ms)"))
        top.text(1, .07, caption("P12 an"), transform=top.get_xaxis_transform(), ha="center", color="#abc6d5")
        bottom.set_xscale("log")
        bottom.xaxis.set_minor_formatter(NullFormatter())
        bottom.xaxis.set_major_locator(FixedLocator([250, 500, 1000, 2000, 3000, 5000]))
        bottom.xaxis.set_major_formatter(FuncFormatter(lambda v, _: str(int(v))))
        bottom.set_xlabel(caption("Frequenz (Hz)"))
        bottom.axhline(12, color="#8f9ea9", lw=1, ls=":")
        if choice:
            bottom.axvline(hz(choice[0]), color="#84c9ff", alpha=.8, lw=1.2, ls="--")
        for ax in (top, bottom):
            ax.set_facecolor("#121e29")
            ax.tick_params(colors="#b4c8d8")
            ax.xaxis.label.set_color("#cfe1ed")
            ax.yaxis.label.set_color("#cfe1ed")
            ax.spines[["left", "bottom"]].set_color("#385263")
            ax.grid(axis="y", color="#86a4be", alpha=.18)
            ax.spines[["top", "right"]].set_visible(False)
    grid[0, 0].set_ylabel(caption("Netto-Reflexion (mV)"))
    grid[1, 0].set_ylabel(caption("Signal-Rausch-Abstand (dB)"))
    grid[1, 1].legend(loc="lower right", frameon=False, labelcolor="#d6e5f2", ncol=2, fontsize=9)
    fig.text(.085, .052, caption("Kreis = zulässig    /    Kreuz = ausgeschlossen    /    Punktlinie = 12 dB    /    Strichlinie = gemeinsame Auswahl"),
             fontsize=10, color="#a6bbce")
    fig.savefig(folder / ("p12.en.png" if language == "en" else "p12.png"), dpi=150)
    fig.clear()


class Demo:
    """Deterministic first-order model to exercise acquisition and analysis offline."""
    def __init__(self):
        self.rng = np.random.default_rng(42)
        self.bright = False
        self.card = True

    async def trace(self, side, gain, code):
        tau = 50 if side == "L" else 82
        level = 1.5 + ((38 if side == "L" else 30) if self.card else 0)
        if code in STEPS:
            n, tick, tacq = STEPS[code]
            times = np.arange(n)*tick + 2 + tacq
            pulse = np.r_[np.zeros(n), 1-np.exp(-times/tau), np.exp(-times/tau)]
            t = np.arange(3*n)*tick
        else:
            pulse, x = [], 0
            for i in range(9):
                pulse.append(i%2 + (x-i%2)*math.exp(-(code-8)/tau))
                x = i%2 + (x-i%2)*math.exp(-code/tau)
            t = np.arange(len(pulse))*code
        ambient = 185 if self.bright else 15
        ripple = (.6 if self.bright else .15) * np.sin(2*np.pi*100*t*1e-6+self.rng.uniform(0, 6.28))
        mv = ambient + ripple + level*np.asarray(pulse) + self.rng.normal(0, .15, size=len(t))
        return np.clip(np.round(mv*4096/FULL_SCALE[gain]), 0, 4095).astype(int).tolist()


async def demo_run(folder, repeats):
    probe = Demo()
    for light in LIGHTS:
        probe.bright, probe.card = light == "hell", True
        gains = {s: await choose_gain(probe, s) for s in SIDES}
        for scene in (TARGET, EMPTY):
            probe.card = scene == TARGET
            await record_block(probe, folder, light, scene, gains, repeats)


def create_session(repeats=8, demo=False, dest=None):
    prefix = "demo" if demo else "p12"
    folder = (dest or ROOT / datetime.now().strftime(prefix+"-%Y%m%d-%H%M%S-%f")).resolve()
    folder.mkdir(parents=True, exist_ok=False)
    meta = dict(protocol=HELLO.decode(), demo=demo, repeats=repeats,
                half_periods_us=HALVES, distance_mm=250, start=datetime.now().isoformat())
    (folder/"session.json").write_text(json.dumps(meta, indent=2)+"\n")
    return folder, meta


async def run(args):
    if args.auswerten:
        analyze(args.auswerten)
        return
    if args.weiter:
        folder = args.weiter.resolve()
        meta = json.loads((folder/"session.json").read_text())
        if meta["demo"] or meta["protocol"] != HELLO.decode():
            raise ValueError("Keine kompatible Hardwaremessung.")
        if (folder/f"hell-{EMPTY}.jsonl").exists():
            analyze(folder)
            return
    else:
        folder, meta = create_session(args.wiederholungen, args.demo, args.ziel)
    print(f"Messordner {folder}")
    if args.demo:
        print("SIMULATION · keine Bluetooth-Verbindung")
        await demo_run(folder, meta["repeats"])
        analyze(folder)
        return
    print("Proxi mit A starten, Dashboard schließen. Nur P12 und die beiden IR-Eingänge werden gemessen.")
    try:
        async with connect(args.address) as probe:
            await measure(probe, folder, meta["repeats"])
    finally:
        if not (folder/f"hell-{EMPTY}.jsonl").exists():
            print(f'Fortsetzen mit ./ir-modulation.command --weiter "{folder}"')
    analyze(folder)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--demo", action="store_true", help="Simulation ohne Bluetooth")
    mode.add_argument("--weiter", type=Path, help="Messordner fortsetzen, angefangene Blöcke neu messen")
    mode.add_argument("--auswerten", type=Path, help="Messordner erneut offline auswerten")
    parser.add_argument("--address", help="BLE-Adresse bzw. CoreBluetooth-UUID von Ozzy")
    parser.add_argument("--wiederholungen", type=int, default=8, help="Pro Einstellung und Seite, 6 bis 40")
    parser.add_argument("--ziel", type=Path, help="Neuer Messordner")
    args = parser.parse_args()
    if not 6 <= args.wiederholungen <= 40:
        parser.error("Bitte 6 bis 40 Wiederholungen wählen.")
    if args.ziel and (args.weiter or args.auswerten):
        parser.error("--ziel nur für neue Messungen verwenden.")
    from bleak.exc import BleakError
    try:
        asyncio.run(run(args))
    except (EOFError, KeyboardInterrupt):
        raise SystemExit("Messung angehalten.")
    except (BleakError, OSError, RuntimeError, ValueError, KeyError) as err:
        raise SystemExit(f"Messung angehalten. {err or type(err).__name__}") from err


if __name__ == "__main__":
    main()
