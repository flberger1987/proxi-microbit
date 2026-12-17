"""Decode the firmware's local polar map. Angle 0 is the scan axis, +20° is left."""

import csv
from datetime import datetime
import json
from pathlib import Path
import struct

MAP = struct.Struct("<BBIHHH6B18B")
DETAIL = struct.Struct("<BBIHHhh4B18B")
SIZES = {0xB3: MAP.size, 0xB4: DETAIL.size}
ROOT = Path(__file__).resolve().parents[1] / "messungen" / "radar"
NAV_STATES = dict(
    enumerate(
        (
            "DISABLED",
            "HEADING_HOLD",
            "TURNING",
            "SCANNING",
            "CHECKING",
            "SETTLING",
            "VERIFYING",
            "PROBING",
            "BLOCKED",
            "SURVEYED",
        )
    )
)
STATES = (
    "Manuell",
    "Kurs halten",
    "Ausrichten",
    "Scannen",
    "Prüfen",
    "Messen",
    "Freigabe prüfen",
    "Probeschritt",
    "Blockiert",
    "Rundscan beendet",
)
REASONS = (
    "Manuelle Steuerung",
    "Startbereich prüfen",
    "Hindernis erkannt",
    "Beide Seiten abtasten",
    "Suchbereich auf 360° erweitert",
    "Zur Mitte des Korridors drehen",
    "Kurs per Steuerkreuz gewählt",
    "Fahrtrichtung bestätigt",
    "Kursregelung aktiv",
    "Kurzer Halt zur Sichtprüfung",
    "Letzte Richtung vorübergehend meiden",
    "Kein ausreichend breiter Durchgang",
    "Infrarotmessung fehlt oder ist veraltet",
    "Kompasswert fehlt oder ist unplausibel",
    "Keine bestätigte Drehbewegung",
    "Zeitlimit für die Drehung",
    "Zeitlimit für den Scan",
    "Keine stabile Messung im Stillstand",
    "Drei erfolglose Ausweichversuche",
    "Zu nah für eine Drehung",
    "Kursabweichung über 25°",
    "Antrieb oder Messmodus nicht bereit",
    "Rundscan ohne Vorwärtsfahrt",
    "Zur Startachse zurückgekehrt",
    "Manuell übernommen",
    "Angehalten",
)


def signed(angle):
    return (angle + 180) % 360 - 180


def distance(value):
    return "—" if not value else "≥55*" if value >= 55 else str(value)


def degrees(value):
    return None if value == 65535 else value / 10


def decode(primary, detail):
    if len(primary) != MAP.size or len(detail) != DETAIL.size:
        return None
    m, d = MAP.unpack(primary), DETAIL.unpack(detail)
    if m[:2] != (0xB3, 1) or d[:2] != (0xB4, 1) or m[2] != d[2]:
        return None
    _, _, ms, heading, origin, target, state, reason, flags, chosen, left, right, *cells = m
    _, _, _, preferred, scan, remaining, yaw, cursor, first, width, samples, *ages = d
    if (
        state not in NAV_STATES
        or reason >= len(REASONS)
        or origin >= 3600
        or any(a >= 3600 and a != 65535 for a in (heading, target, preferred))
        or any(a >= 18 and a != 255 for a in (chosen, cursor, first))
        or width > 18
        or samples > 4
        or (width and (first == 255 or chosen == 255 or (chosen - first) % 18 >= width))
        or max(left, right) > 55
        or any((v & 63) > 55 or bool(v & 63) != (a != 255) for v, a in zip(cells, ages))
    ):
        return None
    return dict(
        ms=ms,
        heading=degrees(heading),
        origin=degrees(origin),
        target=degrees(target),
        state=state,
        reason=reason,
        flags=flags,
        chosen=chosen,
        left=left,
        right=right,
        preferred=degrees(preferred),
        scan=scan,
        remaining=remaining / 10,
        yaw=yaw / 10,
        cursor=cursor,
        first=first,
        width=width,
        samples=samples,
        cells=cells,
        ages=ages,
        wire=(primary + detail).hex(),
    )


class RadarDecoder:
    def __init__(self):
        self.pending = {}
        self.last = None

    def feed(self, packet):
        if len(packet) != 36 or packet[0] not in SIZES or packet[1] != 1:
            return None
        stamp = struct.unpack_from("<I", packet, 2)[0]
        if self.last is not None and (stamp - self.last) & 0xFFFFFFFF >= 0x80000000:
            return None
        if stamp == self.last:
            return None
        pair = self.pending.setdefault(stamp, {})
        pair[packet[0]] = packet
        while len(self.pending) > 4:
            self.pending.pop(next(iter(self.pending)))
        if len(pair) != 2:
            return None
        self.pending.pop(stamp)
        frame = decode(pair[0xB3], pair[0xB4])
        if frame:
            self.last = stamp
        return frame


def save_frames(frames, simulation, folder=None):
    if not frames:
        raise ValueError("Keine Radardaten")
    folder = folder or ROOT / datetime.now().strftime(
        ("demo-" if simulation else "proxi-") + "%Y%m%d-%H%M%S-%f"
    )
    folder.mkdir(parents=True, exist_ok=False)
    (folder / "radar.json").write_text(
        json.dumps(dict(version=1, simulation=simulation, frames=[f["wire"] for f in frames])),
        encoding="utf-8",
    )
    with (folder / "sektoren.csv").open("w", newline="", encoding="utf-8") as file:
        w = csv.writer(file)
        w.writerow(
            [
                "ms",
                "scan",
                "state",
                "reason",
                "heading_deg",
                "origin_deg",
                "target_deg",
                "left_cm",
                "right_cm",
                "relative_deg",
                "range_cm",
                "age_s",
                "unstable",
                "avoided",
                "in_gap",
                "selected",
                "historical",
                "simulation",
            ]
        )
        for f in frames:
            for j, (value, age) in enumerate(zip(f["cells"], f["ages"])):
                w.writerow(
                    [
                        f["ms"],
                        f["scan"],
                        NAV_STATES[f["state"]],
                        REASONS[f["reason"]],
                        f["heading"],
                        f["origin"],
                        f["target"],
                        f["left"] or "",
                        f["right"] or "",
                        signed(j * 20),
                        value & 63 or "",
                        age if age != 255 else "",
                        bool(value & 64),
                        bool(value & 128),
                        (j - f["first"]) % 18 < f["width"],
                        j == f["chosen"],
                        bool(f["flags"] & 16),
                        simulation,
                    ]
                )
    return folder


def load_frames(path):
    meta = json.loads(Path(path).read_text(encoding="utf-8"))
    if meta["version"] != 1 or not 1 <= len(meta["frames"]) <= 2000:
        raise ValueError("Unbekannte oder leere Radaraufnahme")
    result = []
    for item in meta["frames"]:
        raw = bytes.fromhex(item)
        frame = decode(raw[:36], raw[36:])
        if frame is None:
            raise ValueError("Ungültiges Radarpaket")
        result.append(frame)
    return result, bool(meta["simulation"])
