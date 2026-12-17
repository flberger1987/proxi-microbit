"""Per-device active IR procedure, paired measurements and safe curve transfer."""

import asyncio
import json
import statistics
import time
from collections import deque
from datetime import datetime

import ir_modulation as ir
import numpy as np
import pyqtgraph as pg
from display_text import Message, Reading
from PyQt6.QtCore import QTimer, pyqtSignal
from PyQt6.QtWidgets import QGridLayout, QHBoxLayout, QProgressBar, QVBoxLayout, QWidget

from ..i18n import Combo, Plot, tooltip
from .magnetometer import AMBER, DIM, GREEN, button, label

WHITE = "#edf6ff"

MODES = (
    "Einzelpuls · 200 µs",
    "Einzelpuls · 800 µs",
    "Vier Pulse · 200 µs",
    "Vier Pulse · 800 µs",
)
POINTS = (0, 100, 180, 250, 350, 450, 550, 300, 0)
MV = 150 / 4096
N = 16


def summarize(samples):
    if len(samples) != N or len({pair[0][0] for pair in samples}) != N:
        raise ValueError("Zu wenige verschiedene Messungen")
    pair = []
    for i in range(2):
        values = [
            p[i][8] * 4096 / 150 for p in samples if p[i][2] and max(p[i][4:7]) < 4095
        ]
        if len(values) < N - 1 or not np.isfinite(values).all():
            raise ValueError("Ungültige IR-Werte")
        median = statistics.median(values)
        dev = statistics.median(abs(v - median) for v in values)
        # Keep the entire autoranged signal, including measurements beyond
        # the 150 mV domain of the embedded distance table.
        pair.append((round(median), max(1, 1.4826 * dev)))
    return pair


def coefficients(points):
    if len(points) != len(POINTS):
        raise ValueError("Messreihe unvollständig")
    result = []
    for i, name in enumerate(("Links", "Rechts")):
        (zero, n0), (end, n1) = points[0][i], points[-1][i]
        if abs(zero - end) > max(6, 4 * max(n0, n1)):
            raise ValueError(
                Message("{}{}", name, " · Leerwert driftet. Licht und Aufbau prüfen.")
            )
        values = [p[i][0] for p in points[1:7]]
        if max(values[1:]) > 4095:
            raise ValueError(
                Message(
                    "{} · Über 150 mV ab 18 cm. Rohdaten als JSON auf dem Mac gespeichert.",
                    name,
                )
            )
        values[0] = min(4095, values[0])
        if values[0] - values[-1] < 100:
            raise ValueError(
                Message("{} · Zu wenig Änderung zwischen 10 und 55 cm.", name)
            )
        if values[-1] <= max(zero, end) + 3 * max(n0, n1, points[6][i][1]):
            raise ValueError(
                Message(
                    "{} · 55 cm nicht trennbar. Echo {} mV zum Leerwert. Freie Abstände unter Live-Signal messen.",
                    name,
                    format((values[-1] - max(zero, end)) * MV, "+.2f"),
                )
            )
        for j in range(5):
            if values[j] - values[j + 1] < max(
                3, 2 * max(points[j + 1][i][1], points[j + 2][i][1])
            ):
                raise ValueError(
                    Message(
                        "{} · {} und {} cm nicht trennbar.",
                        name,
                        POINTS[j + 1] // 10,
                        POINTS[j + 2] // 10,
                    )
                )
        check = points[7][i][0]
        predicted = np.interp(check, values[::-1], POINTS[1:7][::-1])
        if abs(predicted - 300) > 35:
            raise ValueError(
                Message(
                    "{} · Gegenprobe bei 30 cm ergibt {} cm.",
                    name,
                    format(predicted / 10, ".1f"),
                )
            )
        result.extend(values)
    return result


class IRModeBar(QWidget):
    """Two views share one confirmed mode, ADC stream and per-mode references."""

    def __init__(self, setup):
        super().__init__()
        self.setup = setup
        setup.live_views.append(self)
        root = QVBoxLayout(self)
        root.setContentsMargins(5, 5, 5, 2)
        root.setSpacing(4)
        switches = QHBoxLayout()
        switches.setSpacing(6)
        root.addLayout(switches)
        switches.addWidget(label("IR · P12", WHITE, 14, True))
        self.buttons = []
        for i, title in enumerate(
            ("1 × 200 µs", "1 × 800 µs", "4 × 200 µs", "4 × 800 µs")
        ):
            b = button(title, lambda _, n=i: setup.choose(n))
            b.setCheckable(True)
            tooltip(
                b, Message("{}{}", MODES[i], " je Phase · Beide IR-Sender · Nur im RAM")
            )
            b.setMinimumHeight(30)
            b.setStyleSheet(
                "QPushButton{color:#d5e7f2;background:#20313d;border:1px solid #354d5e;"
                "border-radius:5px;font-weight:600;font-size:13px;padding:4px;}"
                "QPushButton:hover{background:#385665;}"
                "QPushButton:disabled{background:#182128;color:#85949c;}"
                "QPushButton:checked{background:#174534;border:1px solid #55dfad;color:#88f5cb;}"
            )
            switches.addWidget(b, 1)
            self.buttons.append(b)
        self.reference = button("Leerwert merken", setup.reference)
        tooltip(
            self.reference,
            "Pro Modus die letzten fünf Messpaare bei freier Sicht merken. Nur für die Anzeige.",
        )
        switches.addWidget(self.reference)
        values = QHBoxLayout()
        root.addLayout(values)
        self.levels = [label("", c, 13, True) for c in (GREEN, AMBER)]
        for field in self.levels:
            tooltip(
                field,
                "Reflexion in mV und gefilterter Abstand vom Proxi. "
                "Ein Stern kennzeichnet die Messgrenze. Ein schwaches Echo kann auch eine dunkle Fläche sein.",
            )
            values.addWidget(field, 4)
        self.note = label("", DIM, 12)
        values.addWidget(self.note, 3)
        self.refresh()

    def refresh(self):
        c = self.setup
        now = time.monotonic()
        known = c.connected and c.mode is not None and now - c.received < 5
        fresh = (
            known
            and c.pending is None
            and not c.fit_busy
            and now - c.raw_time < 1
            and c.latest is not None
        )
        enabled = (
            known
            and c.idle()
            and not c.pending
            and c.samples is None
            and not c.fit_busy
        )
        for i, b in enumerate(self.buttons):
            b.setChecked(known and c.mode == i)
            b.setEnabled(enabled and c.mode != i)
        self.reference.setEnabled(bool(enabled and fresh and len(c.recent) == 5))
        ref = c.references.get(c.mode)
        for i, (side, field) in enumerate(zip(("Links", "Rechts"), self.levels)):
            text = "—"
            if fresh:
                r = c.latest[i]
                if not r[2] or max(r[4:7]) >= 4095:
                    text = "ADC prüfen"
                else:
                    text = c.readout(i, r[8])
                    if ref is not None:
                        text += Message("\nΔ {} mV", Reading(f"{r[8] - ref[i]:+.2f}"))
            field.setText(Message("{}  {}", side, text))
        if not c.connected:
            note = "Keine Live-Verbindung"
        elif c.pending or c.fit_busy:
            note = "Warte auf Bestätigung …"
        elif c.live_error:
            note = c.live_error
        elif not known:
            note = "Lese IR-Modus …"
        elif not c.idle():
            note = "Wechsel nur im Stillstand"
        elif c.samples is not None:
            note = "Messpunkt läuft"
        else:
            profile = "Eigene Kurve" if c.custom else "Werkskurve"
            if c.fit_signature and c.fit_span:
                profile = c.fit_span
            note = Message("{}{}", profile, " · RAM" if c.dirty else " · Gespeichert")
            if ref is not None:
                note += " · Δ zum Leerwert"
        self.note.setText(note)


class IRSetup(QWidget):
    changed = pyqtSignal()

    def __init__(self, rx):
        super().__init__()
        self.rx = rx
        self.live_views = []
        self.fit_busy = False
        self.recent = deque(maxlen=5)
        self.latest = None
        self.raw_time = self.last_poll = 0
        self.mode = None
        self.samples = None
        self.history = []
        self.data = []
        self.generation = None
        self.connected = False
        self.still = False
        self.last_motion = 0
        self.pending = None
        self.received = 0
        self.task = None
        root = QVBoxLayout(self)
        root.setContentsMargins(10, 12, 10, 6)
        root.setSpacing(10)
        head = QHBoxLayout()
        self.select = Combo()
        self.select.setStyleSheet(
            "background:#233946;color:#eff8ff;padding:6px;border-radius:4px"
        )
        self.select.addItems(MODES)
        head.addWidget(self.select, 1)
        self.apply = button(
            "Verfahren aktivieren",
            lambda: self.send("IRMODE:" + str(self.select.currentIndex())),
        )
        head.addWidget(self.apply)
        root.addLayout(head)
        self.state = label("Warte auf Gerätestatus", GREEN, 14, True)
        root.addWidget(self.state)
        root.addWidget(
            label(
                "Nur für die feste Entfernungstabelle der Firmware. Frei gewählte Abstände und Fits unter „Live-Signal“ erfassen.",
                DIM,
                12,
            )
        )
        self.plot = Plot(background="#101c26")
        self.plot.setMinimumHeight(115)
        self.plot.setLabel("left", "Reflexion", units="mV")
        self.plot.getAxis("left").enableAutoSIPrefix(False)
        self.plot.setLabel("bottom", "Abstand", units="cm")
        self.plot.addLegend()
        self.plot.showGrid(x=True, y=True, alpha=0.16)
        self.plot.setXRange(6, 60)
        self.curves = [
            self.plot.plot(
                pen=pg.mkPen(color, width=2), symbol="o", symbolBrush=color, name=name
            )
            for name, color in (("Links", GREEN), ("Rechts", AMBER))
        ]
        root.addWidget(self.plot, 1)
        self.step = label("", WHITE, 15, True)
        self.message = label(
            "Matte weiße Karte mittig aufstellen. Ab Visier messen. Beleuchtung unverändert lassen.",
            DIM,
        )
        root.addWidget(self.step)
        root.addWidget(self.message)
        self.bar = QProgressBar()
        self.bar.setRange(0, N)
        self.bar.setMaximumHeight(12)
        self.bar.setTextVisible(False)
        root.addWidget(self.bar)
        self.measure = button("Messpunkt aufnehmen", self.collect, True)
        self.undo = button("Zurück", self.back)
        self.clear = button("Neue Reihe", self.reset)
        self.transfer = button("Kurven testen", self.upload)
        self.persist = button("Auf Proxi speichern", lambda: self.send("IRSAVE"))
        self.factory = button("Werkskurve testen", lambda: self.send("IRRESET"))
        actions = QGridLayout()
        for i, b in enumerate(
            (
                self.measure,
                self.undo,
                self.clear,
                self.transfer,
                self.persist,
                self.factory,
            )
        ):
            actions.addWidget(b, i // 3, i % 3)
        root.addLayout(actions)
        rx.text_received.connect(self.response)
        rx.packet_received.connect(self.motion)
        rx.ir_received.connect(self.raw)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)
        self.enable(False)

    def enable(self, connected):
        self.connected = connected
        if self.task and not self.task.done():
            self.task.cancel()
        self.references = {}
        self.drafts = {}
        self.live_error = ""
        self.custom = False
        self.fit_busy = self.ask_fit = False
        self.fit_signature = self.fit_span = None
        self.max_mm = 550
        self.clear_raw()
        self.received = 0
        self.mode = None
        self.generation = None
        self.pending = None
        self.dirty = False
        self.last_query = 0
        self.still = False
        self.reset()
        self.state.setText("Lese Verfahren …" if connected else "Keine Live-Verbindung")

    def clear_raw(self):
        self.distances = (None, None)
        self.latest = None
        self.raw_time = 0
        self.recent.clear()
        self.changed.emit()

    def choose(self, mode):
        if (
            mode in range(4)
            and self.connected
            and self.samples is None
            and not self.fit_busy
            and self.mode != mode
            and time.monotonic() - self.received < 5
        ):
            self.send(f"IRMODE:{mode}")
        self.update_buttons()

    def reference(self):
        if (
            len(self.recent) == 5
            and self.idle()
            and self.mode is not None
            and not self.pending
        ):
            self.references[self.mode] = [
                statistics.median(v) for v in zip(*self.recent)
            ]
            self.update_buttons()

    def readout(self, index, reflection):
        # The ADC triplet is unfiltered. Keep the same filtered distance as
        # the drive controller and radar, including the selected device curve.
        mm = self.distances[index]
        cm = "—"
        if (
            self.connected
            and self.mode is not None
            and not self.pending
            and not self.fit_busy
            and time.monotonic() - self.last_motion < 1
            and mm is not None
            and 100 <= mm <= self.max_mm
        ):
            cm = f"{mm / 10:.1f}"
            if mm in (100, self.max_mm):
                cm += " cm*"
            else:
                cm += " cm"
        return Message("{} mV · {}", Reading(f"{reflection:.2f}"), Reading(cm))

    def motion(self, p):
        self.last_motion = time.monotonic()
        if p.get("ir_stale") or self.pending or self.fit_busy or not self.connected:
            self.distances = (None, None)
        else:
            self.distances = (p.get("ir_left_mm"), p.get("ir_right_mm"))
        self.still = not (
            p["motor_linear"] or p["motor_angular"] or p["autonav_enabled"]
        )
        if not self.still:
            self.recent.clear()
        if not self.still and self.samples is not None:
            self.abort("Bewegung erkannt. Messpunkt wiederholen.")

    def idle(self):
        return self.still and time.monotonic() - self.last_motion < 1

    def abort(self, text):
        self.samples = None
        self.message.setText(text)
        self.update_buttons()

    def reset(self):
        self.samples = None
        self.history = []
        self.data = []
        self.file = None
        self.valid = None
        self.message.setText(
            "Matte weiße Karte mittig ausrichten. Abstand ab Visier messen."
        )
        self.draw()

    def back(self):
        if self.samples is not None:
            self.abort("Messpunkt abgebrochen.")
        elif self.history:
            self.history.pop()
            self.data.pop()
            self.valid = None
            self.message.setText("Messpunkt erneut aufnehmen.")
            self.draw()

    def update_buttons(self):
        for view in self.live_views:
            view.refresh()
        ready = (
            self.mode is not None
            and self.connected
            and self.pending is None
            and not self.fit_busy
            and self.idle()
        )
        busy = self.samples is not None
        self.measure.setEnabled(ready and not busy and len(self.history) < len(POINTS))
        self.undo.setEnabled(busy or bool(self.history))
        self.undo.setText("Abbrechen" if busy else "Zurück")
        self.clear.setEnabled(not busy and bool(self.history))
        self.apply.setEnabled(
            ready
            and not busy
            and not self.history
            and self.select.currentIndex() != self.mode
        )
        self.select.setEnabled(not busy and not self.history)
        self.transfer.setEnabled(ready and not busy and bool(self.valid))
        self.persist.setEnabled(ready and not busy and self.dirty)
        self.factory.setEnabled(ready and not busy)

    def draw(self):
        for i, curve in enumerate(self.curves):
            points = self.history[1:7]
            curve.setData(
                [d / 10 for d in POINTS[1 : 1 + len(points)]],
                [p[i][0] * 150 / 4096 for p in points],
            )
        j = len(self.history)
        self.bar.setValue(0 if j < len(POINTS) else N)
        text = "Kennlinien prüfen"
        if j < len(POINTS):
            mm = POINTS[j]
            text = (
                "Freie Sicht · Karte entfernen"
                if not mm
                else ("Gegenprobe" if j == 7 else "Weiße Karte")
                + Message(" bei {} cm", mm // 10)
            )
            text = Message("{} / {}   ·   ", j + 1, len(POINTS)) + text
        self.step.setText(text)
        self.update_buttons()

    def collect(self):
        if (
            not self.idle()
            or self.mode is None
            or self.pending
            or len(self.history) >= len(POINTS)
        ):
            return
        self.samples = []
        self.started = time.monotonic()
        self.message.setText("Aufnahme läuft. Karte und Proxi ruhig halten.")
        self.update_buttons()

    def raw(self, rows):
        if (
            not self.connected
            or self.pending
            or self.mode is None
            or len(rows) != 2
            or rows[0][0] != rows[1][0]
        ):
            return
        if self.latest is not None and rows[0][0] == self.latest[0][0]:
            return
        now = time.monotonic()
        if now - self.raw_time > 1 or (self.latest and rows[0][0] < self.latest[0][0]):
            self.recent.clear()
        self.latest, self.raw_time = rows, now
        if self.idle() and all(r[2] and max(r[4:7]) < 4095 for r in rows):
            self.recent.append(tuple(r[8] for r in rows))
        else:
            self.recent.clear()
        if self.samples is None:
            return
        if not self.idle():
            self.abort("Kein bestätigter Stillstand.")
            return
        if (
            not rows
            or len(rows) != 2
            or rows[0][0] != rows[1][0]
            or any(rows[0][0] == p[0][0] for p in self.samples)
        ):
            return
        self.samples.append(rows)
        self.bar.setValue(len(self.samples))
        if len(self.samples) != N:
            return
        samples, self.samples = self.samples, None
        try:
            point = summarize(samples)
            self.history.append(point)
            self.data.append(samples)
            self.message.setText(
                Message(
                    "Links {} mV    ·    Rechts {} mV",
                    format(point[0][0] * 150 / 4096, ".2f"),
                    format(point[1][0] * 150 / 4096, ".2f"),
                )
            )
            if len(self.history) == len(POINTS):
                ir.ROOT.mkdir(parents=True, exist_ok=True)
                name = (
                    "demo-" if getattr(self.rx, "virtual", False) else ""
                ) + datetime.now().strftime("profil-%Y%m%d-%H%M%S-%f.json")
                self.file = ir.ROOT / name
                self.file.write_text(
                    json.dumps(
                        dict(
                            version=1,
                            simulation=getattr(self.rx, "virtual", False),
                            mode=self.mode,
                            distances=POINTS,
                            measurements=self.data,
                        )
                    ),
                    encoding="utf-8",
                )
                self.valid = coefficients(self.history)
                self.message.setText(
                    "Gegenprobe bestanden. Kurven erst im RAM testen, dann dauerhaft speichern."
                )
        except (ValueError, OSError) as exc:
            self.message.setText(exc)
        self.draw()

    def upload(self):
        if self.valid:
            self.send(f"IRSET:{self.mode}," + ",".join(map(str, self.valid)))

    def send(self, cmd):
        if (
            not self.connected
            or self.pending
            or self.fit_busy
            or not self.idle()
            or self.mode is None
            or self.samples is not None
        ):
            return
        self.live_error = ""
        self.pending = (cmd, time.monotonic())
        self.update_buttons()
        self.task = asyncio.ensure_future(self.rx.send_command(cmd))

    def response(self, text):
        if not self.connected:
            return
        if text.startswith("IRFIT:"):
            try:
                mode, lo, hi, crc, dirty = text[6:].split(",")
                mode, lo, hi, dirty = map(int, (mode, lo, hi, dirty))
                int(crc, 16)
            except ValueError:
                return
            if (
                mode in range(4)
                and len(crc) == 8
                and lo == 100
                and 400 <= hi <= 550
                and dirty in (0, 1)
                and (mode == self.mode or self.fit_busy)
            ):
                self.max_mm = hi
                self.fit_signature = crc
                self.fit_span = f"Fit {lo / 10:g}–{hi / 10:g} cm"
                self.dirty = bool(dirty)
            return
        if text.startswith("IRERR:"):
            self.pending = None
            self.live_error = (
                "Proxi belegt · Messungen prüfen"
                if text == "IRERR:BUSY"
                else "IR-Befehl abgelehnt"
            )
            self.message.setText(
                {
                    "BUSY": "Proxi muss stillstehen. Automatik und andere Messungen beenden.",
                    "CURVE": "Kennlinien abgelehnt.",
                    "FLASH": "Speichern fehlgeschlagen.",
                }.get(text[6:], "Verfahren nicht verfügbar.")
            )
            self.update_buttons()
        if self.fit_busy or not text.startswith("IRCFG:"):
            return
        try:
            mode, mask, dirty, epoch = map(int, text[6:].split(","))
        except ValueError:
            return
        if mode not in range(4) or mask not in range(16) or dirty not in (0, 1):
            return
        if (
            self.pending
            and self.pending[0].startswith("IRMODE:")
            and self.pending[0] != f"IRMODE:{mode}"
        ):
            return  # A previous IRCFG? response may still be in flight.
        if self.mode != mode or self.generation != epoch:
            self.max_mm = 550
            self.fit_signature = self.fit_span = None
            self.ask_fit = bool(mask & (1 << mode))
            self.clear_raw()
        if self.mode != mode:
            if self.mode is not None:
                self.drafts[self.mode] = self.history, self.data, self.file, self.valid
            self.select.setCurrentIndex(mode)
            self.reset()
            if mode in self.drafts:
                self.history, self.data, self.file, self.valid = self.drafts.pop(mode)
                self.draw()
        elif self.generation != epoch and self.samples is not None:
            self.abort("Verfahren geändert. Messpunkt wiederholen.")
        self.mode = mode
        self.custom = bool(mask & (1 << mode))
        self.generation = epoch
        self.received = time.monotonic()
        if self.live_error.startswith("Keine Bestätigung"):
            self.live_error = ""
        self.dirty = bool(dirty)
        self.state.setText(
            Message(
                "{}  ·  {}  ·  {}",
                MODES[mode],
                "Eigene Kurven" if mask & (1 << mode) else "Werkskurve",
                "RAM" if dirty else "Gespeichert",
            )
        )
        if self.pending:
            cmd = self.pending[0]
            self.message.setText(
                "Einstellungen dauerhaft gespeichert."
                if cmd == "IRSAVE" and not dirty
                else "Aktiver Stand vom Proxi bestätigt. Speichern übernimmt alle geänderten Profile."
            )
        self.pending = None
        self.update_buttons()

    def mode_unknown(self):
        self.received = self.last_query = 0
        self.clear_raw()

    def tick(self):
        if not self.connected:
            return
        now = time.monotonic()
        if self.pending and now - self.pending[1] > 3:
            self.pending = None
            self.mode_unknown()
            self.live_error = "Keine Bestätigung · lese Modus neu"
            self.message.setText("Antwort fehlt. Gerätestatus wird neu gelesen.")
        if self.samples is not None and (
            not self.isVisible() or now - self.started > 8
        ):
            self.abort("Aufnahme unterbrochen. Messpunkt wiederholen.")
        live = any(view.isVisible() for view in self.live_views)
        if not live and not self.isVisible():
            return
        self.update_buttons()
        if self.fit_busy or self.pending or self.task and not self.task.done():
            return
        cmd = "IRADC"
        if self.samples is None:
            if now - self.last_query >= 2:
                if self.mode is None:
                    self.state.setText(
                        "Warte auf IR-Konfiguration · Firmware ab Build 27"
                    )
                self.last_query = now
                cmd = "IRCFG?"
            elif self.ask_fit:
                self.ask_fit = False
                cmd = "IRFIT?"
            elif now - self.last_poll < 0.19:
                return
        self.last_poll = now
        self.task = asyncio.ensure_future(self.rx.send_command(cmd))
