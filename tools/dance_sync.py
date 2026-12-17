"""Music time is derived from the Proxi clock, including across uptime wrap."""

import csv
import ctypes
from datetime import datetime
from pathlib import Path
from statistics import median

from display_text import Message, joined
from proxi_sounds import library
from PyQt6.QtCore import QUrl
from PyQt6.QtMultimedia import QAudioOutput, QMediaPlayer

ROOT = Path(__file__).resolve().parents[1]
TITLES = ("Freilauf", "Kehrtwende", "Zielkurs")
DURATIONS = (73150, 32500, 16000)
LEAD = 1000
OUT = ROOT / "messungen" / "tanz"


def bars(index):
    source = (ctypes.c_int8 * 52).in_dll(library(), "dance_floor")
    return source[:36] if index == 3 else source[36:] if index == 4 else [0] * 8


def delta(to, current):
    return (to - current + 180) % 360 - 180


def duty(value):
    return (
        0
        if abs(value) <= 15
        else (1 if value > 0 else -1) * (20 + abs(value) * 80 // 100)
    )


def message(text):
    if not text.startswith("DANCE:"):
        return None
    try:
        index, state, ms, ok, *extra = map(int, text[6:].split(","))
    except ValueError:
        return None
    if index not in range(6) or state not in range(15) or ok not in (0, 1):
        return None
    if index < 3:
        if extra or not 0 <= ms <= 21000:
            return None
        return index, state, ms, ok, 0, 0
    if (
        len(extra) != 2
        or not 0 <= extra[0] <= 0xFFFFFFFF
        or not 0 <= extra[1] < (720 if index == 5 else 2)
    ):
        return None
    if not 0 <= ms <= DURATIONS[index - 3] + LEAD + 250:
        return None
    return index, state, ms, ok, *extra


def command(index, quiet, goal):
    if index < 3:
        return f"DANCE:{index}"
    if index not in (3, 4, 5) or not 0 <= goal <= 359:
        raise ValueError("Ungültiger Kurs")
    return (
        "DANCE:"
        + ("F", "R", "H")[index - 3]
        + str(int(quiet))
        + (f"{goal:03d}" if index == 5 else "")
    )


def elapsed_ms(stamp, start):
    return ((stamp - start + 2**31) % 2**32) - 2**31 - LEAD


class Take:
    """Store only device telemetry, never mic, ambient audio or gamepad data."""

    def __init__(self, index, origin, config, virtual):
        self.index = index
        self.origin = origin
        self.config = config
        self.virtual = virtual
        self.rows = []
        self.errors = {}
        self.audio_errors = []

    def append(self, p, position=None):
        ms = elapsed_ms(p["timestamp_ms"], self.origin)
        if not -LEAD <= ms <= DURATIONS[self.index - 3] + 200:
            return
        if self.rows and ms <= self.rows[-1]["ms"]:
            return
        valid = not p["heading_stale"]
        heading = p["heading"] if valid else None
        target = p["target_heading"]
        err = (
            delta(target, heading)
            if heading is not None and target is not None
            else None
        )
        bar = min((36, 16, 8)[self.index - 3], ms // 2000 + 1) if ms >= 0 else 0
        if ms >= 0 and ms % 2000 >= 1850 and err is not None:
            self.errors[bar] = abs(err)
        drift = None if position is None or ms < 0 else round(position - ms)
        if drift is not None and ms >= 500:
            self.audio_errors.append(abs(drift))
        self.rows.append(
            {
                "ms": ms,
                "takt": bar,
                "zeit_proxi_ms": p["timestamp_ms"],
                "ist_grad": heading,
                "soll_grad": target,
                "fehler_grad": round(err, 2) if err is not None else None,
                "drehgeschwindigkeit": p["yaw_rate"],
                "beschleunigung_mg": round(
                    sum(x * x for x in p.get("raw_accel", ())) ** 0.5
                )
                if p.get("raw_accel")
                else None,
                "kompass_alt": int(p["heading_stale"]),
                "gehen_pwm": duty(p["motor_linear"]),
                "drehen_pwm": duty(p["motor_angular"]),
                "links_mm": p["ir_left_mm"],
                "rechts_mm": p["ir_right_mm"],
                "ir_alt": int(p["ir_stale"]),
                "musik_ms": position,
                "player_minus_proxi_ms": drift,
                "profil": "Sanft" if self.config & 1 else "Normal",
                "quelle": "Simulation" if self.virtual else "Proxi",
            }
        )

    def save(self, reason, directory=None):
        directory = Path(directory or OUT)
        if not self.rows:
            return None, "Keine Messdaten"
        directory.mkdir(parents=True, exist_ok=True)
        name = (
            ("Sim-" if self.virtual else "")
            + TITLES[self.index - 3]
            + datetime.now().strftime("-%Y%m%d-%H%M%S-%f.csv")
        )
        with (directory / name).open("x", encoding="utf-8-sig", newline="") as f:
            writer = csv.DictWriter(
                f, fieldnames=[*self.rows[0], "ende"], delimiter=";"
            )
            writer.writeheader()
            for r in self.rows:
                writer.writerow(dict(r, ende=reason))
        summary = [Message("{} Werte", len(self.rows))]
        if self.index == 5:
            last = next(
                (
                    x["fehler_grad"]
                    for x in reversed(self.rows)
                    if x["fehler_grad"] is not None
                ),
                None,
            )
            if last is not None:
                summary.append(Message("Restfehler {}°", format(last, "+.1f")))
        elif self.errors:
            summary.append(
                Message(
                    "Abweichung am Taktende Ø {}°",
                    format(sum(self.errors.values()) / len(self.errors), ".1f"),
                )
            )
        if self.audio_errors:
            summary.append(
                Message(
                    "Player-Versatz (Median) {} ms",
                    format(median(self.audio_errors), ".0f"),
                )
            )
        return directory / name, joined(" · ", summary)


class Music:
    """Preload locally. Never start, resume or retime motors from the audio path."""

    def __init__(self, parent):
        self.output = QAudioOutput(parent)
        self.output.setVolume(0.75)
        self.player = QMediaPlayer(parent)
        self.player.setAudioOutput(self.output)
        self.track = None
        self.started = False
        self.last_seek = -1
        self.offset = 0
        self.history = []

    def load(self, index):
        if self.track == index:
            return
        self.stop()
        self.track = index
        if index in (3, 4):
            path = ROOT / "tools" / "assets" / "dance" / (TITLES[index - 3] + ".mp3")
            self.player.setSource(QUrl.fromLocalFile(str(path)))

    def failed(self):
        return self.track in (3, 4) and (
            self.player.error() != QMediaPlayer.Error.NoError
            or self.output.device().isNull()
        )

    def ready(self):
        return self.track not in (3, 4) or (
            not self.failed() and self.player.duration() > 0
        )

    def sync(self, ms, paused=False):
        if self.track not in (3, 4) or ms < 0 or ms >= DURATIONS[self.track - 3]:
            return
        if paused:
            self.player.pause()
            return
        if not self.started:
            self.player.setPosition(max(0, round(ms)))
            self.started = True
            self.last_seek = ms
            self.player.play()
        elif self.player.mediaStatus() != QMediaPlayer.MediaStatus.EndOfMedia:
            if self.player.playbackState() == QMediaPlayer.PlaybackState.PausedState:
                self.player.play()
            self.offset = self.player.position() - ms
            # Smooth small persistent decoder delays without chopping the beat.
            # Ignore a single late frame. Never retime motor commands.
            self.history.append(self.offset)
            if len(self.history) >= 12:
                lag = median(self.history)
                self.history.clear()
                rate = 1.0 if abs(lag) < 15 else min(1.015, max(0.985, 1 - lag / 2400))
                if abs(rate - self.player.playbackRate()) > 0.002:
                    self.player.setPlaybackRate(rate)
            if abs(self.offset) > 130 and ms - self.last_seek > 900:
                self.player.setPosition(round(ms))
                self.last_seek = ms

    def stop(self):
        self.started = False
        self.player.stop()
        self.history.clear()
        self.player.setPlaybackRate(1.0)
        self.offset = 0


class Clock:
    def __init__(self):
        self.samples = []
        self.at = 0
        self.ms = 0

    def update(self, ms, sent, received):
        self.at = received
        self.ms = ms
        rtt = max(0, received - sent)
        if rtt < 0.24:
            self.samples.append((rtt, (sent + received) * 0.5 - ms / 1000))
            self.samples = self.samples[-12:]

    def read(self, now):
        if not self.samples:
            return self.ms + min(300, 1000 * (now - self.at))
        start = median(x[1] for x in sorted(self.samples)[:4])
        return (now - start) * 1000
