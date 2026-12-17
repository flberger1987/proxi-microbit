"""Magnetometer service v1. Field units in the UI are µT, firmware wire units mG."""

import struct
from enum import IntEnum

from display_text import Message

SAMPLE = struct.Struct("<BBI9hbbHBBBBHH")
PARAMS = struct.Struct("<BB3h3H2HBB")
MODEL = struct.Struct("<BB12hHHBB")
SIZES = {0xAE: SAMPLE.size, 0xAF: PARAMS.size, 0xB0: MODEL.size}
FACES = ("Display oben", "Display unten", "B oben", "A oben", "USB oben", "USB unten")
WINDOW = 12
DIRECTIONS = ("Vorwärts", "Rückwärts", "Rechts", "Links")


class State(IntEnum):
    (
        IDLE,
        CAL,
        SAVED,
        COVERAGE,
        SHAPE,
        FLASH,
        TIMEOUT,
        CANCELLED,
        TRAIN,
        READY,
        REJECTED,
        APPLIED,
        MOVED,
        INTERRUPTED,
        SENSOR_ERROR,
        DISABLED,
        BUSY,
    ) = range(17)


def decode_mag(packet):
    if len(packet) < 2 or len(packet) != SIZES.get(packet[0]) or packet[1] != 1:
        return None

    def ut(values):
        return tuple(v / 10 for v in values)

    def percent(v):
        return v / 10 if v != 65535 else None

    if packet[0] == 0xAE:
        v = SAMPLE.unpack(packet)
        if v[16] not in State._value2member_map_ or max(abs(v[12]), abs(v[13])) > 100:
            return None
        return dict(
            kind="sample",
            ms=v[2],
            raw=ut(v[3:6]),
            corrected=ut(v[6:9]),
            accel=v[9:12],
            walk=v[12],
            turn=v[13],
            progress=v[14],
            mask=v[15] & 63,
            retry=v[15] >> 6 if v[16] == State.TRAIN else 0,
            state=State(v[16]),
            flags=v[17],
            epoch=v[18],
            before=percent(v[19]),
            after=percent(v[20]),
        )
    if packet[0] == 0xAF:
        v = PARAMS.unpack(packet)
        return dict(
            kind="parameters",
            offsets=ut(v[2:5]),
            scales=tuple(k / 10000 for k in v[5:8]),
            before=percent(v[8]),
            after=percent(v[9]),
            flags=v[10],
            epoch=v[11],
        )
    v = MODEL.unpack(packet)
    if v[16] > 3:
        return None
    return dict(
        kind="model",
        effects=[ut(v[i : i + 3]) for i in range(2, 14, 3)],
        before=v[14] / 100,
        after=v[15] / 100,
        mode=v[16],
        epoch=v[17],
    )


def instruction(progress, retry=0):
    step, count = divmod(progress, WINDOW)
    if step >= 17:
        return "Prüfung abgeschlossen"
    if retry and not step % 2:
        reason = (
            "",
            "Ruhefeld beruhigt sich",
            "Ruhefeld verändert",
            "Lage oder Vibration geändert",
        )[retry]
        note = (
            "Ruhefeld nachmessen" if retry == 1 else "Danach diese Richtung wiederholen"
        )
        return Message(
            "{} · {}/17\nSticks und Trigger loslassen\n{}", reason, step + 1, note
        )
    task = "Sticks und Trigger loslassen"
    if step % 2:
        direction = DIRECTIONS[(step // 2) % 4]
        control = ("Stick ↑", "Stick ↓", "RT", "LT")[(step // 2) % 4]
        band = "75–100" if step < 9 else "40–65"
        task = Message("{} · {} · {} % PWM", direction, control, band)
    return Message(
        "{}  ·  {}/17\n{}\nStabil halten   {}/{}",
        "Lernen" if step < 9 else "Gegenprobe",
        step + 1,
        task,
        count,
        WINDOW,
    )


def export_rows(samples, parameters):
    """Keep live data and the final static recalculation distinguishable."""
    valid = parameters and (parameters["flags"] & 1)
    for s in samples:
        post = [""] * 3
        if valid and s["epoch"] == parameters["epoch"]:
            post = [
                round((v - o) * k, 4)
                for v, o, k in zip(
                    s["raw"], parameters["offsets"], parameters["scales"]
                )
            ]
        yield [
            s["ms"],
            s["epoch"],
            s["state"].name,
            s["progress"],
            s["mask"],
            s["flags"],
            s["walk"],
            s["turn"],
            *s["raw"],
            *s["corrected"],
            *post,
            *s["accel"],
        ]


CSV_HEADER = (
    "ms,epoch,state,progress,coverage,flags,walk_pct,turn_pct,"
    "raw_x_uT,raw_y_uT,raw_z_uT,used_x_uT,used_y_uT,used_z_uT,"
    "static_x_uT,static_y_uT,static_z_uT,ax_mg,ay_mg,az_mg"
).split(",")
