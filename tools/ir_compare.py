#!/usr/bin/env python3
"""Proxi IR comparison: capture labelled triplets over NUS, then compare medians."""
import argparse
import asyncio
import csv
from collections import defaultdict
from contextlib import asynccontextmanager
from pathlib import Path
from statistics import median
import struct
import time

TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
FRAME = struct.Struct("<BBI2B6H")
FULL_SCALE = (150, 300, 600, 1200, 2400, 3600)
COLUMNS = ("light", "surface", "mm", "angle", "timestamp_ms", "side", "valid",
           "fullscale_mv", "off1", "on", "off2", "ambient_mv", "reflection_mv", "drift_mv")


def decode(data):
    """Report signed, unclamped reflection before bias and distance filtering."""
    if len(data) != FRAME.size or data[0] != 0xAD:
        return []
    _, mask, stamp, l, r, *samples = FRAME.unpack(data)
    if not stamp or max(l, r) >= len(FULL_SCALE) or max(samples) > 4095:
        return []
    rows = []
    for side, level in enumerate((l, r)):
        off1, on, off2 = samples[side::2]
        step = FULL_SCALE[level] / 4096
        ambient = (off1 + off2) / 2
        rows.append((stamp, "LR"[side], (mask >> side) & 1, FULL_SCALE[level],
                     off1, on, off2, ambient*step, (on-ambient)*step, (off2-off1)*step))
    return rows


@asynccontextmanager
async def ir_connection(address=None):
    """Reuse the BLE link between positions. Only request IRADC snapshots."""
    from bleak import BleakClient, BleakScanner
    device = address or await BleakScanner.find_device_by_name("Ozzy", timeout=10)
    if not device:
        raise SystemExit("Ozzy nicht gefunden. Proxi einschalten und Dashboard schließen.")
    queue = asyncio.Queue()

    def received(_, data):
        rows = decode(data)
        if rows:
            queue.put_nowait(rows)

    async with BleakClient(device, timeout=15) as client:
        await client.start_notify(TX, received)

        async def sample(count):
            frames = {}
            while not queue.empty():
                queue.get_nowait()
            deadline = time.monotonic() + 3 + count * 0.4
            while len(frames) < count and time.monotonic() < deadline:
                await asyncio.wait_for(client.write_gatt_char(RX, b"IRADC", response=True), 3)
                try:
                    rows = await asyncio.wait_for(queue.get(), 1)
                except asyncio.TimeoutError:
                    if not frames:
                        raise SystemExit("Keine IRADC-Antwort. Firmware und Verbindung prüfen.")
                    continue
                frames[rows[0][0]] = rows
                if len(frames) < count:
                    await asyncio.sleep(.06)
            if len(frames) != count:
                raise SystemExit(f"Nur {len(frames)} von {count} Messpaaren erhalten.")
            return [row for rows in frames.values() for row in rows]

        yield sample


async def capture(args):
    async with ir_connection(args.address) as sample:
        with args.csv.open("a+", newline="", encoding="utf-8") as file:
            file.seek(0)
            header = next(csv.reader(file), None)
            if header and header != list(COLUMNS):
                raise SystemExit("CSV hat ein anderes Format. Neue Datei wählen.")
            file.seek(0, 2)
            rows = await sample(args.count)
            writer = csv.writer(file)
            if not header:
                writer.writerow(COLUMNS)
            for row in rows:
                writer.writerow((args.light, args.surface, args.mm, args.angle, *row))
    print(f"{args.count} Messpaare in {args.csv}")


def summarize(path):
    groups = defaultdict(list)
    with path.open(newline="", encoding="utf-8") as file:
        for row in csv.DictReader(file):
            key = row["surface"], int(row["mm"]), int(row["angle"]), row["side"], row["light"]
            groups[key].append(row)
    print("Oberfläche  mm  Grad Seite Licht   gültig  Umgebung  Reflexion  MAD   Drift | alle Spannungen in mV")
    values = {}
    for key, rows in sorted(groups.items()):
        valid = [row for row in rows if row["valid"] == "1"]
        print(*key, f"{len(valid)}/{len(rows)}", end="   ")
        if not valid:
            print("keine gültige Messung")
            continue
        ambient = median(float(r["ambient_mv"]) for r in valid)
        delta = [float(r["reflection_mv"]) for r in valid]
        signal = median(delta)
        mad = median(abs(v - signal) for v in delta)
        drift = median(abs(float(r["drift_mv"])) for r in valid)
        values[key] = signal
        print(f"{ambient:8.2f} {signal:9.3f} {mad:6.3f} {drift:6.3f}")
    for key, signal in values.items():
        dark = values.get((*key[:-1], "dunkel"))
        if key[-1] == "hell" and dark is not None:
            print("Differenz hell − dunkel", *key[:-1], f"{signal-dark:+.3f} mV")


def simulate(plot_path):
    """Compare fixed and automatic range at constant reflection using the C reducer."""
    import ctypes as ct
    import subprocess
    import tempfile

    class Range(ct.Structure):
        _fields_ = [("level", ct.c_uint8), ("quiet", ct.c_uint8)]

    def adc(mv, fs):
        return min(4095, max(0, round(mv * 4096 / fs)))

    x, fixed, auto, ranges = [], [], [], []
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(__file__).resolve().parents[1] / "imu_orientation/firmware/src/ir_range.c"
        lib = Path(tmp) / "ir.so"
        subprocess.run(["cc", "-O2", "-shared", "-fPIC", str(src), "-o", str(lib)], check=True)
        reduce = ct.CDLL(str(lib)).ir_reduce
        reduce.argtypes = [ct.POINTER(Range), ct.c_uint16, ct.c_uint16,
                           ct.c_uint16, ct.POINTER(ct.c_int16)]
        reduce.restype = ct.c_bool
        state = Range()
        output = ct.c_int16()
        for background in range(2901):
            # Let hysteresis settle at each ambient value.
            for attempt in range(18):
                fs = FULL_SCALE[state.level]
                off = adc(background, fs)
                on = adc(background + 60, fs)
                valid = reduce(ct.byref(state), off, on, off, ct.byref(output))
            if not valid:
                raise RuntimeError(f"No valid sample at {background} mV")
            x.append(background)
            fixed.append((adc(background+60, 150)-adc(background, 150))*150/4096)
            auto.append(output.value*150/4096)
            ranges.append(fs)
    print("Simulation mit 60 mV Reflexion, alle Werte in mV")
    print("Umgebung    Fest 4×    Automatisch    Messbereich")
    for i in [10, 120, 200, 500, 1000, 2000, 2900]:
        print(f"{i:8d} {fixed[i]:10.2f} {auto[i]:14.2f} {ranges[i]:14d}")
    print(f"Maximaler Absolutfehler der Automatik {max(abs(y-60) for y in auto):.3f} mV")
    if plot_path:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(10.5, 5))
        fig.subplots_adjust(left=.1, right=.95, top=.73, bottom=.22)
        fig.text(.10, .89, "Wie viel Reflexion bleibt bei hellem Licht messbar?", fontsize=18, weight="bold")
        fig.text(.10, .81, "ADC-Simulation   /   60 mV Reflexion   /   idealer, linearer Empfänger", color="#455469", fontsize=11)
        ax.plot(x[:301], fixed[:301], color="#ba5522", lw=3, label="Feste Verstärkung 4×")
        ax.plot(x[:301], auto[:301], color="#05766f", lw=2.5, label="Automatische Bereichswahl")
        ax.scatter([120,120], [auto[120], fixed[120]], color=["#05766f","#ba5522"], zorder=4)
        ax.annotate("60 mV", (120,auto[120]), (130,64), color="#05766f")
        ax.annotate("30 mV", (120,fixed[120]), (130,32), color="#ba5522")
        ax.legend(loc="center right", frameon=False)
        ax.set(xlim=(0,300), ylim=(-4,72), xlabel="Umgebungsanteil am ADC-Eingang (mV)",
               ylabel="Erkannte Reflexion (mV)")
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.grid(axis="y", alpha=.2)
        fig.text(.10,.045,"Bei 150 mV ist der feste Bereich ausgeschöpft. Eine Sättigung im Empfänger selbst ist hier nicht modelliert.",fontsize=9.5)
        fig.savefig(plot_path, dpi=150)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    cmd = parser.add_subparsers(dest="action", required=True)
    record = cmd.add_parser("capture")
    record.add_argument("csv", type=Path)
    record.add_argument("--light", choices=["hell", "dunkel"], required=True)
    record.add_argument("--surface", required=True)
    record.add_argument("--mm", type=int, required=True)
    record.add_argument("--angle", type=int, default=0)
    record.add_argument("--count", type=int, default=60)
    record.add_argument("--address")
    cmd.add_parser("summary").add_argument("csv", type=Path)
    cmd.add_parser("simulate").add_argument("--plot", type=Path)
    args = parser.parse_args()
    if args.action == "capture":
        if args.mm < 0 or args.count <= 0:
            parser.error("Distanz muss ≥ 0 und Anzahl > 0 sein.")
        asyncio.run(capture(args))
    elif args.action == "simulate":
        simulate(args.plot)
    else:
        summarize(args.csv)


if __name__ == "__main__":
    main()
