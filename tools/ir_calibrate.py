#!/usr/bin/env python3
"""Geführte Messreihe für beide Proxi-Sensoren. Keine Änderungen am Gerät."""
import argparse
import asyncio
import csv
from datetime import datetime
import math
from pathlib import Path
from statistics import median

from ir_compare import COLUMNS, ir_connection

ROOT = Path(__file__).resolve().parents[1] / "messungen" / "ir"
TRAIN = (100, 180, 200, 250, 350, 450, 550)
CHECK = (500, 400, 300, 150)
STEPS = (0, *TRAIN, *CHECK, 0)
LIGHTS = ("dunkel", "hell")
COUNT = 60


def block_path(folder, light, number):
    return folder / f"{light}-{number:02d}.csv"


def write_table(path, fields, rows):
    # A completed file is also the resume marker. Never publish partial data.
    tmp = path.with_suffix(".tmp")
    with tmp.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    tmp.replace(path)


def read_block(path, light, mm, surface):
    with path.open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    stamps = {side: set() for side in "LR"}
    for row in rows:
        if (row["light"] != light or int(row["mm"]) != mm or int(row["angle"]) != 0
                or row["surface"] != (surface if mm else "frei") or row["side"] not in stamps):
            raise ValueError(f"{path} passt nicht zum Messplan.")
        stamps[row["side"]].add(row["timestamp_ms"])
    if len(rows) != 2 * COUNT or len(stamps["L"]) != COUNT or stamps["L"] != stamps["R"]:
        raise ValueError(f"Unvollständige Messpaare in {path}.")
    return rows


def stats(rows, side):
    samples = [r for r in rows if r["side"] == side and int(r["valid"])
               and max(int(r[k]) for k in ("off1", "on", "off2")) < 4095]
    result = {"n": len(samples), "signal_mv": math.nan, "mad_mv": math.nan,
              "umgebung_mv": math.nan, "drift_mv": math.nan, "schritt_mv": math.nan}
    if samples:
        signal = [float(r["reflection_mv"]) for r in samples]
        center = median(signal)
        result.update(signal_mv=center, mad_mv=median(abs(x - center) for x in signal),
                      umgebung_mv=median(float(r["ambient_mv"]) for r in samples),
                      drift_mv=median(abs(float(r["drift_mv"])) for r in samples),
                      schritt_mv=median(float(r["fullscale_mv"]) / 4096 for r in samples))
    return result


def noise(point):
    # Robust within-position scatter with a one-count floor for quantized data.
    return max(1.4826 * point["mad_mv"], point["schritt_mv"])


def select_curve(points):
    """Keep only distinguishable, strictly falling, consecutive training points."""
    first, last = points[0], points[-1]
    if min(first["n"], last["n"]) < 0.9 * COUNT:
        return [], "Zu wenige gültige Leerwerte."
    zero = (first["signal_mv"] + last["signal_mv"]) / 2
    shift = abs(first["signal_mv"] - last["signal_mv"])
    floor = max(noise(first), noise(last))
    for p in points:
        p["netto_mv"] = p["signal_mv"] - zero
        if p["n"] < 0.9 * COUNT:
            p["status"] = "zu wenig gültige Werte"
        elif not p["mm"]:
            p["status"] = "Leermessung"
        elif p["netto_mv"] <= 3 * max(noise(p), floor) + shift / 2:
            p["status"] = "zu nahe am Leerwert"
        else:
            p["status"] = "ok"

    runs, run = [], []
    for p in points[1:1+len(TRAIN)]:
        if p["status"] != "ok":
            run = []
            continue
        if run and run[-1]["netto_mv"] - p["netto_mv"] <= max(noise(run[-1]), noise(p)):
            run = []
        if not run:
            runs.append(run)
        run.append(p)
    candidates = [r for r in runs if len(r) >= 3]
    curve = max(candidates, key=lambda r: (r[-1]["mm"] - r[0]["mm"], len(r)), default=[])
    for p in points[1:1+len(TRAIN)]:
        if p["status"] == "ok":
            p["status"] = "Stützpunkt" if p in curve else "außerhalb des eindeutigen Abschnitts"
    message = f"Leerwert {zero:.3f} mV, Änderung {shift:.3f} mV."
    if shift > 3 * floor:
        message += " Leerwert instabil, Aufbau kontrollieren und wiederholen."
    if not curve:
        message += " Kein eindeutig fallender Abschnitt mit mindestens drei Stützpunkten."
    return curve, message


def estimate(curve, signal):
    for near, far in zip(curve, curve[1:]):
        if far["netto_mv"] <= signal <= near["netto_mv"]:
            t = (near["netto_mv"] - signal) / (near["netto_mv"] - far["netto_mv"])
            return near["mm"] + t * (far["mm"] - near["mm"])
    return None


def analyze(folder):
    surface = (folder / "oberflaeche.txt").read_text().strip()
    raw, summary, nodes, checks, series = [], [], [], [], []
    for light in LIGHTS:
        files = [block_path(folder, light, i) for i in range(1, len(STEPS)+1)]
        if not all(f.exists() for f in files):
            if any(f.exists() for f in files):
                print(f"{light} noch unvollständig. Einzeldateien bleiben erhalten.")
            continue
        blocks = [read_block(f, light, mm, surface) for f, mm in zip(files, STEPS)]
        raw.extend(row for rows in blocks for row in rows)
        for side in "LR":
            points = [dict(licht=light, seite=side, nr=i, mm=mm, **stats(rows, side),
                           netto_mv=math.nan, status="Leermessung fehlt")
                      for i, (mm, rows) in enumerate(zip(STEPS, blocks), 1)]
            curve, message = select_curve(points)
            summary.extend(points)
            series.append((light, side, points, curve))
            print(f"\n{light} · {side}   {message}")
            nodes.extend(dict(licht=light, seite=side, netto_mv=p["netto_mv"], mm=p["mm"])
                         for p in reversed(curve))
            errors = []
            for p in points[1+len(TRAIN):-1]:
                if curve and p["status"] == "ok" and not curve[0]["mm"] <= p["mm"] <= curve[-1]["mm"]:
                    p["status"] = "Prüfabstand außerhalb der Kennlinie"
                predicted = estimate(curve, p["netto_mv"]) if p["status"] == "ok" else None
                if predicted is None and p["status"] == "ok":
                    p["status"] = "keine Interpolation möglich"
                error = None if predicted is None else predicted-p["mm"]
                if error is not None:
                    errors.append(abs(error))
                checks.append(dict(licht=light, seite=side, ist_mm=p["mm"],
                                   geschaetzt_mm=predicted, fehler_mm=error, status=p["status"]))
            if curve:
                print(f"  Bereich {curve[0]['mm']} bis {curve[-1]['mm']} mm, "
                      f"{len(errors)}/{len(CHECK)} Prüfpunkte auswertbar.")
                if errors:
                    print(f"  Mittlerer absoluter Fehler {sum(errors)/len(errors):.1f} mm, "
                          f"größter Fehler {max(errors):.1f} mm.")
    if not series:
        return
    write_table(folder / "rohdaten.csv", COLUMNS, raw)
    write_table(folder / "messpunkte.csv", summary[0].keys(), summary)
    write_table(folder / "kennlinien.csv", ("licht", "seite", "netto_mv", "mm"), nodes)
    write_table(folder / "pruefung.csv", checks[0].keys(), checks)
    if len(series) == 4:
        comparison = []
        dark = {(p["seite"], p["nr"]): p for p in summary if p["licht"] == "dunkel"}
        for bright in summary:
            if bright["licht"] != "hell":
                continue
            dim = dark[bright["seite"], bright["nr"]]
            usable = min(bright["n"], dim["n"]) >= .9 * COUNT
            comparison.append(dict(seite=bright["seite"], nr=bright["nr"], mm=bright["mm"],
                                   umgebung_delta_mv=bright["umgebung_mv"]-dim["umgebung_mv"] if usable else None,
                                   reflexion_delta_mv=bright["signal_mv"]-dim["signal_mv"] if usable else None,
                                   netto_delta_mv=bright["netto_mv"]-dim["netto_mv"] if usable else None))
        write_table(folder / "hell_dunkel.csv", comparison[0].keys(), comparison)
    draw(folder, surface, series)
    print(f"Auswertung in {folder}")


def draw(folder, surface, series):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, sharey=True, figsize=(11, 5))
    fig.subplots_adjust(left=.09, right=.97, top=.75, bottom=.22, wspace=.12)
    fig.text(.09, .90, "IR-Reflexion nach Abstand", weight="bold", fontsize=18)
    fig.text(.09, .83, f"Oberfläche {surface}   /   60 Messpaare je Position   /   Median nach Leerwertabzug")
    for light, side, points, curve in series:
        ax = axes[0 if side == "L" else 1]
        color = "#006c68" if light == "dunkel" else "#b54b1b"
        ax.set_title("Links" if side == "L" else "Rechts", loc="left")
        ax.plot([p["mm"]/10 for p in curve], [p["netto_mv"] for p in curve],
                color=color, marker="o", label=light)
        for p in points[1:-1]:
            if p["status"] == "Stützpunkt" or not math.isfinite(p["netto_mv"]):
                continue
            marker = "D" if p["status"] == "ok" else "x"
            ax.plot(p["mm"]/10, p["netto_mv"], marker=marker, mfc="white", color=color)
    for ax in axes:
        ax.set_xlabel("Abstand ab Visier (cm)")
        ax.grid(axis="y", alpha=.2)
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(frameon=False)
    axes[0].set_ylabel("Reflexion (mV)")
    fig.text(.09, .05, "Kreise = Stützpunkte     /     Rauten = unabhängige Prüfung     /     Kreuze = ausgeschlossen")
    fig.savefig(folder / "kennlinien.png", dpi=150)
    plt.close(fig)


async def measure(folder, surface, ask=input):
    print(f"Messordner {folder}")
    print("Proxi im Leerlauf, Controller aus, Dashboard geschlossen. Ab Visier messen.")
    print("Enter startet den Messpunkt. Mit q pausieren. Während der Aufnahme Hände weg.")
    async with ir_connection() as sample:
        await sample(2)  # Verify the command and changing timestamps before starting.
        for light in LIGHTS:
            if all(block_path(folder, light, i).exists() for i in range(1, len(STEPS)+1)):
                continue
            if light == "hell":
                reply = await asyncio.to_thread(ask, "Helle Vergleichsreihe aufnehmen? [j/N] ")
                if reply.lower().strip() != "j":
                    return
            print(f"\nLicht {light}, Oberfläche {surface}. Beleuchtung jetzt einstellen und beibehalten.")
            for number, mm in enumerate(STEPS, 1):
                dest = block_path(folder, light, number)
                if dest.exists():
                    read_block(dest, light, mm, surface)
                    continue
                target = f"Karte bei {mm//10} cm" if mm else "Freie Sicht, Karte entfernen"
                while True:
                    reply = await asyncio.to_thread(ask, f"[{number:02d}/{len(STEPS)}] {target}  [Enter/q] ")
                    if reply.strip().lower() == "q":
                        return
                    await asyncio.sleep(.8)
                    print("  Aufnahme läuft …", flush=True)
                    samples = await sample(COUNT)
                    rows = [dict(zip(COLUMNS, (light, surface if mm else "frei", mm, 0, *row)))
                            for row in samples]
                    values = [stats(rows, side) for side in "LR"]
                    print("  " + "   ".join(f"{side} {v['signal_mv']:.2f} mV ({v['n']}/{COUNT} gültig)"
                                             for side, v in zip("LR", values)))
                    if any(v["n"] < .9 * COUNT for v in values):
                        choice = await asyncio.to_thread(ask, "Viele Ausfälle. Enter wiederholt, s speichert trotzdem, q pausiert. ")
                        if choice.strip().lower() == "q":
                            return
                        if choice.strip().lower() != "s":
                            continue
                    write_table(dest, COLUMNS, rows)
                    break


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--weiter", type=Path, help="Vorhandenen Messordner fortsetzen")
    mode.add_argument("--auswerten", type=Path, help="Messordner offline neu auswerten")
    mode.add_argument("--oberflaeche", choices=["weiss", "grau", "schwarz"], default="weiss")
    args = parser.parse_args()
    if args.auswerten:
        analyze(args.auswerten)
        return
    folder = args.weiter or ROOT / datetime.now().strftime("%Y%m%d-%H%M%S")
    if args.weiter:
        surface = (folder / "oberflaeche.txt").read_text().strip()
    else:
        surface = args.oberflaeche
        folder.mkdir(parents=True)
        (folder / "oberflaeche.txt").write_text(surface + "\n")
    try:
        asyncio.run(measure(folder, surface))
    except (KeyboardInterrupt, EOFError):
        print("Messung angehalten.")
    finally:
        if not block_path(folder, "hell", len(STEPS)).exists():
            print(f'Fortsetzen mit ./ir-messreihe.command --weiter "{folder}"')
        analyze(folder)


if __name__ == "__main__":
    main()
