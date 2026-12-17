"""Dance monitor, score selector and local preview. Two-step confirmation for a live start."""

import asyncio
import re
import subprocess
import tempfile
import time
from pathlib import Path

import dance_sync as sync
import proxi_sounds as audio
from display_text import Message, Reading
from PyQt6.QtCore import QProcess, QRectF, Qt, QTimer
from PyQt6.QtGui import QColor, QFont, QPainter
from PyQt6.QtWidgets import QHBoxLayout, QSpinBox, QVBoxLayout, QWidget

from ..i18n import Button, tooltip, tr
from .magnetometer import button, label

NAMES = ("Pendel", "Doppelbeat", "Orbit", *sync.TITLES)
CAPTIONS = (
    "Auf der Stelle · 19,2 s",
    "2× vor und zurück · 20,0 s",
    "2× vor und zurück · 20,2 s",
    "Proxi · 73,2 s",
    "Proxi · 32,5 s",
    "Einzeldrehung",
)
SECTIONS = (
    ("Auftakt", "Antwort", "Motor-Solo", "Finale"),
    ("Bass", "Doppelimpuls", "Drum-Break", "Gegenlauf", "Finale"),
    ("Aufstieg", "Umlauf", "Gegenlauf", "Motor-Solo", "Sternspur", "Finale"),
)
COLORS = ("#5de4be", "#ffae6c", "#b89bff", "#cdf882", "#ff8b79", "#65caff")
MESSAGES = (
    "Ausgewählt",
    "Tanz läuft",
    "Tanz beendet",
    "Gestoppt · Steuerung loslassen",
    "Zu wenig Platz · vor beiden Sensoren mehr als 25 cm freihalten.",
    "Gestoppt · IR-Werte fehlen oder sind veraltet.",
    "Proxi belegt · anhalten und andere Messungen beenden.",
    "Xbox-Verbindung unterbrochen.",
    "Zu wenig Platz · vorne mindestens 40 cm freihalten.",
    "Gestoppt · kein aktueller Kompasswert.",
    "Gestoppt · der Zeittakt wurde unterbrochen.",
    "Mac fehlt · Folge erneut auswählen und im Reiter Tanz bleiben.",
    "Zielkurs verfehlt · Untergrund und Kompass prüfen.",
    "Drehung blockiert · keine gemessene Kursänderung.",
    "Gestoppt · starke oder anhaltende Erschütterung.",
)


class Stage(QWidget):
    """5×5 display and a beat-by-beat view of the same compiled C score."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(420, 215)
        self.index = self.elapsed = 0
        self.running = False
        self.score = None
        self.packet = {}
        self.goal = 0
        self.slow = True

    def frame(self, index, ms, running):
        self.index, self.elapsed, self.running = index, int(ms), running
        self.score = audio.scores()[index] if index < 3 else sync.bars(index)
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor("#101e29"))
        if self.score is None:
            return
        s = self.score
        if self.index < 3:
            idx = min(s.count - 1, self.elapsed // s.period)
            offset = self.elapsed % s.period
            step = s.beat[idx]
            icon = step.icon
            half = int(offset * 2 >= s.period)
        else:
            idx = min(len(s) - 1, max(0, self.elapsed // 2000))
            cue = s[idx]
            half = (self.elapsed // 250) % 2
            icon = 9 if self.elapsed // 500 % 2 else 6
            if self.elapsed < 0:
                icon = 18
            elif self.elapsed >= len(s) * 2000:
                icon = 5
            elif cue == 100 and self.elapsed % 1000 < (400 if self.slow else 300):
                icon = 7 if self.elapsed % 2000 < 1000 else 8
            elif cue < 100:
                pkt = self.packet
                goal = pkt.get("target_heading")
                diff = sync.delta(goal, pkt["heading"]) if goal is not None else cue
                icon = 5 if abs(diff) < 3 else 1 if diff > 0 else 2
        leds = audio.library().dance_lights(icon, half)
        color = QColor(COLORS[self.index])
        w, h = self.width(), self.height()
        side = min(h - 44, w * 0.34, 246)
        cell = side / 5
        x0, y0 = (w * 0.38 - side) / 2, (h - side) / 2
        p.setPen(Qt.PenStyle.NoPen)
        for k in range(25):
            p.setBrush(color if leds & (1 << (24 - k)) else QColor("#293e4d"))
            p.drawRoundedRect(
                QRectF(
                    x0 + (k % 5 + 0.1) * cell,
                    y0 + (k // 5 + 0.1) * cell,
                    cell * 0.8,
                    cell * 0.8,
                ),
                cell * 0.2,
                cell * 0.2,
            )
        left = w * 0.395
        width = w - left - 24

        def text(box, value, size, tint="#deeaf4", center=False):
            f = QFont(self.font())
            f.setPixelSize(int(size))
            f.setBold(True)
            p.setFont(f)
            p.setPen(QColor(tint))
            p.drawText(
                box,
                Qt.AlignmentFlag.AlignVCenter
                | (
                    Qt.AlignmentFlag.AlignHCenter
                    if center
                    else Qt.AlignmentFlag.AlignLeft
                ),
                tr(self, value),
            )

        top = h / 2 - 88
        if self.index >= 3:
            c = self.index == 5
            dur = sync.DURATIONS[self.index - 3]
            title = (
                Message("Zielkurs {}°", self.goal)
                if c
                else Message("{}    ·    120 BPM", NAMES[self.index])
            )
            text(QRectF(left, top, width, 28), title, 20, color)

            def name(v):
                if v == 100:
                    return "↑   ↓"
                if v == 101:
                    return "·"
                return f"{v:+}°" if v else "0°"

            if self.elapsed < 0:
                line = Message(
                    "{}  {} s", "Vorlauf  ·", Reading(f"{-self.elapsed / 1000:.1f}")
                )
            elif c:
                line = "Kürzester Drehweg · danach Stillstand"
            elif cue == 100:
                line = "Schrittpaar · vor und zurück"
            elif cue == 101:
                line = "Pause"
            else:
                line = Message("Kurs zur Startrichtung   {}", name(cue))
            text(QRectF(left, top + 34, width, 26), line, 15)
            if c:
                now = self.packet.get("heading")
                diff = sync.delta(self.goal, now) if now is not None else None
                text(
                    QRectF(left, top + 68, width, 46),
                    Message("Restwinkel {}°", format(diff, "+.1f"))
                    if diff is not None
                    else "Warte auf Kurs",
                    22,
                )
            else:
                start = (idx // 4) * 4
                dx = width / 4
                for j, v in enumerate(s[start : start + 4]):
                    r = QRectF(left + j * dx, top + 72, dx - 4, 46)
                    active = self.running and self.elapsed >= 0 and idx == start + j
                    p.setPen(Qt.PenStyle.NoPen)
                    p.setBrush(color if active else QColor("#243a49"))
                    p.drawRoundedRect(r, 5, 5)
                    text(r, name(v), 18, "#10212c" if active else "#e2edf7", True)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor("#243a49"))
            p.drawRoundedRect(QRectF(left, top + 131, width, 5), 2, 2)
            p.setBrush(color)
            p.drawRoundedRect(
                QRectF(left, top + 131, width * min(1, max(0, self.elapsed / dur)), 5),
                2,
                2,
            )
            info = "Zeitlimit" if c else Message("Takt {} / {}", idx + 1, len(s))
            text(
                QRectF(left, top + 144, width, 30),
                Message(
                    "{}    ·    {} / {} s",
                    info,
                    Reading(format(max(0, self.elapsed) / 1000, ".1f")),
                    Reading(format(dur / 1000, ".1f")),
                ),
                13,
                "#abc4d6",
            )
            return
        text(
            QRectF(left, top, width, 28),
            Message("{}    ·    {} BPM", NAMES[self.index], round(60000 / s.period)),
            19,
            color,
        )
        active = self.running and offset < step.ms
        title = (
            (
                "Vorwärts"
                if step.forward
                else "Rückwärts"
                if step.backward
                else "Links"
                if step.pulse < 0
                else "Rechts"
            )
            if active
            else "Pause"
        )
        part = idx // 8
        line = (
            Message("{}    ·    {}", SECTIONS[self.index][part], title)
            if self.running
            else CAPTIONS[self.index]
        )
        text(QRectF(left, top + 34, width, 26), line, 15)
        dx = width / 8
        for column in range(8):
            j = part * 8 + column
            x = left + column * dx
            r = QRectF(x, top + 72, dx - 3, 46)
            p.setPen(Qt.PenStyle.NoPen)
            high = self.running and j == idx
            p.setBrush(color if high else QColor("#243a49"))
            p.drawRoundedRect(r, 4, 4)
            text(
                r,
                s.beat[j].arrow,
                min(22, dx * 0.68),
                "#10212c" if high else "#e2edf7",
                True,
            )
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#243a49"))
        p.drawRoundedRect(QRectF(left, top + 131, width, 5), 2, 2)
        p.setBrush(color)
        p.drawRoundedRect(
            QRectF(left, top + 131, width * min(1, self.elapsed / s.duration), 5), 2, 2
        )
        info = (
            Message("Schlag {} / {}", idx + 1, s.count)
            if self.running
            else Message("{} Schläge", s.count)
        )
        text(
            QRectF(left, top + 144, width, 30),
            Message(
                "{}    ·    {} / {} s",
                info,
                Reading(format(self.elapsed / 1000, ".1f")),
                Reading(format(s.duration / 1000, ".1f")),
            ),
            13,
            "#abc4d6",
        )


class DanceWidget(QWidget):
    def __init__(self, rx):
        super().__init__()
        self.rx = rx
        self.index = self.state = self.ms = 0
        self.online = self.supported = self.previewing = False
        self.updated = self.queried = 0
        self.request = self.work = None
        self.confirm_at = 0
        self.pending_at = 0
        self.remote = False
        self.stage_config = 0
        self.start_error = ""
        self.take = None
        self.expected = None
        self.clock = sync.Clock()
        self.music = sync.Music(self)
        self.position = 0
        self.last_packet = 0
        self.saved = None
        self.player = QProcess(self)
        self.player.errorOccurred.connect(self.silent)
        self.player.started.connect(self.started)
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.setInterval(25)
        self.timer.timeout.connect(self.tick)
        root = QVBoxLayout(self)
        root.setContentsMargins(23, 16, 23, 14)
        root.setSpacing(12)
        top = QHBoxLayout()
        top.addWidget(label("Tanzmodus", "#eff8ff", 23, True))
        self.info = label("", "#94cce9", 14, True)
        top.addWidget(self.info, 1)
        root.addLayout(top)
        cards = QHBoxLayout()
        self.buttons = []
        for i, name in enumerate(NAMES[:5]):
            b = Button(
                (Message("{}   ", i + 1) if i < 3 else "")
                + Message("{}\n{}", name, CAPTIONS[i])
            )
            b.setCheckable(True)
            b.setMinimumHeight(62)
            b.setStyleSheet(
                "QPushButton{font-size:14px;color:#c5dbea;border:1px solid #354d5e;border-radius:8px;background:#172b3b;}"
                "QPushButton:hover{background:#203c50;}"
                f"QPushButton:checked{{color:{COLORS[i]};border:2px solid {COLORS[i]};font-weight:bold;}}"
            )
            b.clicked.connect(lambda _, n=i: self.select(n))
            cards.addWidget(b, 1)
            self.buttons.append(b)
        root.addLayout(cards)
        line = QHBoxLayout()
        line.addWidget(label("Zielkurs", "#bbd0df", 14, True))
        self.goal = QSpinBox()
        self.goal.setRange(0, 359)
        self.goal.setWrapping(True)
        self.goal.setSuffix("°")
        self.goal.valueChanged.connect(self.goal_changed)
        self.goal.setMinimumWidth(84)
        self.goal.setStyleSheet(
            "font-size:15px; padding:4px; color:white;background:#24323d;"
        )
        line.addWidget(self.goal)
        self.face = button("Kurs wählen", lambda: self.select(5))
        self.face.setCheckable(True)
        self.buttons.append(self.face)
        line.addWidget(self.face)
        self.slow = button("Sanft · 68 %", self.profile)
        self.slow.setCheckable(True)
        self.slow.setChecked(True)
        tooltip(
            self.slow,
            "Nur für die beiden langen Stücke und den Zielkurs. Zum Vergleich ausschalten.",
        )
        line.addWidget(self.slow)
        self.actual = label("Ist  —    ·    Soll  —", "#bde2eb", 14, True)
        line.addStretch()
        self.actual.setWordWrap(False)
        line.addWidget(self.actual)
        root.addLayout(line)
        self.stage = Stage()
        root.addWidget(self.stage, 1)
        self.hint = label(
            "← → Drehen     ↑ Vorwärts     ↓ Rückwärts     · Pause", "#aec3d3"
        )
        root.addWidget(self.hint)
        self.summary = label("", "#a4dbbe", 13, True)
        root.addWidget(self.summary)
        self.summary.hide()
        controls = QHBoxLayout()
        self.preview = button("Vorschau am Mac", self.play_preview)
        self.start_robot = button("Am Proxi starten", self.live_start, True)
        tooltip(
            self.start_robot,
            "Nach der Bestätigung bewegt sich der echte Proxi. Zum Abbruch B am micro:bit oder Menü auf der Xbox drücken.",
        )
        self.motor_mix = button("Motorgeräusche an", self.mix_changed)
        self.motor_mix.setCheckable(True)
        self.motor_mix.setChecked(True)
        tooltip(
            self.motor_mix,
            "Nur für die lokale Vorschau. Aufnahmen vom aufgebockten Proxi.",
        )
        self.simulate = button("Virtuell starten", self.virtual_start)
        self.stop = button("Tanz stoppen", self.halt)
        self.stop.setStyleSheet(
            self.stop.styleSheet()
            + "QPushButton:enabled{background:#833a3b;color:white;}"
        )
        for b in (
            self.preview,
            self.motor_mix,
            self.simulate,
            self.start_robot,
            self.stop,
        ):
            controls.addWidget(b)
        root.addLayout(controls)
        root.addWidget(
            label(
                "Auf freier Bodenfläche starten. Vorne mindestens 40 cm Platz lassen. Hinten fehlen Sensoren. Abstand zu Kanten halten. Xbox verbunden und in Ruhe lassen. Menü oder B am micro:bit stoppt. Alternativ zweimal Menü in 0,6 s zum Starten.",
                "#d8e6ef",
                13,
            )
        )
        self.rx.text_received.connect(self.response)
        self.rx.packet_received.connect(self.record)
        self.connected(False)

    def connected(self, enabled):
        self.reset_start()
        self.start_error = ""
        self.start_robot.setVisible(not getattr(self.rx, "virtual", False))
        self.finish("Verbindung beendet")
        self.expected = None
        self.stage.packet = {}
        self.last_packet = 0
        self.online = enabled
        self.supported = False
        self.state = self.ms = self.updated = self.queried = 0
        self.simulate.setVisible(bool(getattr(self.rx, "virtual", False)))
        self.info.setText(
            "Lese Tanzstatus …" if enabled else "Offline · lokale Vorschau"
        )
        self.controls()

    def mix_changed(self):
        self.motor_mix.setText(
            "Motorgeräusche an" if self.motor_mix.isChecked() else "Motorgeräusche aus"
        )

    def goal_changed(self):
        if self.index == 5 and not self.take:
            self.expected = None
            self.info.setText("Kurs mit „Kurs wählen“ bestätigen")

    def profile(self):
        self.slow.setText(
            "Sanft · 68 %" if self.slow.isChecked() else "Normal · 84–88 %"
        )
        if self.index >= 3:
            self.select(self.index)

    def reset_start(self):
        self.confirm_at = self.pending_at = 0
        self.remote = False
        self.start_robot.setText("Am Proxi starten")

    def live_block(self):
        if (
            not self.online
            or not self.supported
            or not self.isVisible()
            or getattr(self.rx, "virtual", False)
        ):
            return "Telemetrie verbinden"
        if self.state == 1 or self.previewing:
            return "Erst stoppen"
        p = self.stage.packet
        if time.monotonic() - self.last_packet > 0.45 or not p or p.get("ir_stale"):
            return "Aktuelle Sensorwerte fehlen"
        if not p.get("motors_enabled"):
            return "Xbox verbinden und grüne A-Taste kurz antippen"
        if p.get("autonav_enabled") or p.get("motor_linear") or p.get("motor_angular"):
            return "Proxi anhalten"
        if min(p["ir_left_mm"], p["ir_right_mm"]) < (251 if self.index == 0 else 400):
            return "Mehr Platz vor beiden Sensoren nötig"
        if self.index >= 3 and (
            not self.ready() or self.expected != (self.index, self.stage_config)
        ):
            return "Stück oder Zielkurs erneut wählen"
        return ""

    def live_start(self):
        if self.live_block() or self.pending_at or self.remote:
            return
        now = time.monotonic()
        if not self.confirm_at or now - self.confirm_at > 8:
            self.start_error = ""
            self.confirm_at = now
            self.start_robot.setText("Fläche frei · Start bestätigen")
            self.controls()
            self.draw()
            return
        if now - self.confirm_at < 0.4:
            return
        self.confirm_at = 0
        self.pending_at = now
        self.start_robot.setText("Prüfe Start …")
        self.controls()
        self.send(f"DANCE:ARM{self.index}")

    def ticket(self, text):
        if not self.pending_at:
            return
        m = re.fullmatch(r"DARM:([0-5]),([0-9]{1,3}),([0-9]{4})", text)
        if (
            not m
            or time.monotonic() - self.pending_at > 0.75
            or self.live_block()
            or (int(m[1]), int(m[2])) != (self.index, self.stage_config)
        ):
            self.reset_start()
            self.start_error = "Start verworfen · Auswahl und Verbindung prüfen"
            return
        self.pending_at = 0
        self.remote = True
        self.start_robot.setText("Am Proxi starten")
        self.send("DANCE:GO" + m[3])

    def controls(self):
        for i, b in enumerate(self.buttons):
            b.setEnabled(self.state != 1 and not self.previewing)
            b.setChecked(i == self.index)
        available = (
            self.state != 1
            and not self.previewing
            and not self.pending_at
            and not self.remote
        )
        self.start_robot.setEnabled(bool(available and not self.live_block()))
        self.preview.setEnabled(available and self.index != 5)
        self.slow.setEnabled(available and self.index >= 3)
        self.goal.setEnabled(available)
        self.motor_mix.setVisible(self.index < 3)
        self.motor_mix.setEnabled(self.state != 1 and not self.previewing)
        self.simulate.setEnabled(
            self.supported and available and (self.index < 3 or self.ready())
        )
        self.stop.setEnabled(self.previewing or self.online)

    def send(self, cmd):
        if not self.online:
            return
        self.queried = time.monotonic()
        self.request = asyncio.ensure_future(self.rx.send_command(cmd))

    def select(self, index):
        if self.state == 1 or self.previewing or self.pending_at or self.remote:
            return
        self.reset_start()
        self.start_error = ""
        self.expected = None
        self.summary.hide()
        if index >= 3:
            config = int(self.slow.isChecked()) + (
                self.goal.value() * 2 if index == 5 else 0
            )
            if getattr(self.rx, "virtual", False):
                self.music.load(index)
            self.expected = (index, config)
        if self.online and self.supported:
            self.send(sync.command(index, self.slow.isChecked(), self.goal.value()))
        else:
            self.index = index
            self.controls()
            self.draw()

    def virtual_start(self):
        from virtual_proxi import Robot

        bot = self.rx.client
        if (
            getattr(self.rx, "virtual", False)
            and isinstance(bot, Robot)
            and self.supported
        ):
            if self.index >= 3:
                if not self.ready():
                    return
                vp = getattr(self.window(), "virtual_panel", None)
                if vp is not None:
                    vp.speed.setCurrentIndex(0)
                    vp.speed.setEnabled(False)
                bot.nus("DANCE:K")
            for _ in range(2):
                bot.hid(buttons=0x800)
                bot.step(65)
                bot.hid()
                bot.step(60)
            self.send("DANCE?")

    def record(self, p):
        self.last_packet = time.monotonic()
        self.stage.packet = p if not p.get("heading_stale") else {}
        if self.take:
            if self.take.virtual:
                self.music.sync(
                    sync.elapsed_ms(p["timestamp_ms"], self.take.origin),
                    getattr(self.rx, "paused", False),
                )
            self.take.append(
                p,
                self.music.player.position()
                if self.take.virtual and self.music.started
                else None,
            )
        if self.isVisible():
            target = p.get("target_heading")
            current = "—" if p.get("heading_stale") else f"{p['heading']:.1f}°"
            aim = "—" if target is None else f"{target:.1f}°"
            self.actual.setText(Message("Ist  {}    ·    Soll  {}", current, aim))

    def ready(self):
        return bool(
            self.expected
            and self.expected[0] == self.index
            and (not getattr(self.rx, "virtual", False) or self.music.ready())
            and self.isVisible()
            and time.monotonic() - self.last_packet < 0.45
        )

    def finish(self, reason):
        vp = getattr(self.window(), "virtual_panel", None)
        if vp is not None:
            vp.speed.setEnabled(True)
        if self.take:
            self.music.stop()
            try:
                self.saved, summary = self.take.save(reason)
                self.summary.setText(
                    summary + ("  ·  CSV in messungen/tanz" if self.saved else "")
                )
                tooltip(self.summary, str(self.saved or ""))
            except OSError as e:
                self.summary.setText(Message("Speichern fehlgeschlagen · {}", e))
            self.summary.show()
            self.take = None

    def response(self, text):
        if text.startswith("DARM:"):
            self.ticket(text)
            return
        if text == "ERR:UNKNOWN" and self.isVisible() and not self.supported:
            self.info.setText("Für die Xbox-Steuerung wird Build 36 benötigt.")
        fields = sync.message(text)
        if not self.online or fields is None:
            return
        index, state, ms, ok, origin, config = fields
        now = time.monotonic()
        self.supported = True
        self.updated = now
        if self.previewing and state != 1:
            return
        if self.previewing:
            self.end_preview()
        virtual = bool(getattr(self.rx, "virtual", False))
        requested = self.expected
        if self.pending_at and (not ok or state not in (0, 1)):
            self.reset_start()
            self.start_error = (
                MESSAGES[state] if ok else "Start per Dashboard benötigt Build 40."
            )
        if self.confirm_at and (
            index != self.index or state == 1 or config != self.stage_config
        ):
            self.reset_start()
        if self.remote and state != 1:
            self.reset_start()
        self.stage_config = config
        if self.take and (
            index != self.take.index or origin != self.take.origin or state != 1
        ):
            self.finish(MESSAGES[state])
        if not ok or index < 3 or self.expected != (index, config):
            self.expected = None
        self.index, self.state, self.ms = index, state, ms
        if state != 1 and virtual:
            vp = getattr(self.window(), "virtual_panel", None)
            if vp is not None:
                vp.speed.setEnabled(True)
        if index >= 3:
            self.stage.goal = config // 2
            self.stage.slow = bool(config & 1)
            if self.expected and state == 1:
                if self.take is None:
                    self.summary.hide()
                    self.take = sync.Take(index, origin, config, virtual)
                    self.clock = sync.Clock()
                self.clock.update(ms, self.queried, now)
            if state not in (0, 1):
                self.expected = None
        detail = (
            MESSAGES[state]
            if ok
            else (
                "Bitte Build 43 verwenden und den Proxi anhalten."
                if requested
                else "Auswahl gesperrt · erst anhalten"
            )
        )
        if ok and index >= 3 and state == 0:
            detail = (
                (
                    (
                        "Bereit · Virtuell starten"
                        if virtual
                        else "Bereit · Start am Mac oder über Xbox"
                    )
                    if self.ready()
                    else "Warte auf Freigabe und Messdaten …"
                )
                if self.expected
                else "Für den Start erneut auswählen"
            )
        if not virtual and ok and state == 0 and self.live_block():
            detail = "Start gesperrt"
        if index >= 3 and state == 1:
            detail = (
                "Vorlauf"
                if ms < sync.LEAD
                else "Kursregelung"
                if index == 5
                else "Musik am Mac · Messung läuft"
                if virtual
                else "Ton am Proxi · Messung läuft"
            )
        if virtual and state in (4, 8):
            detail = "Zu wenig Platz · im Simulator „Freie Fläche“ wählen."
        self.info.setText(
            Message("{} · {}", "Simulator" if virtual else "Proxi", detail)
        )
        self.controls()
        self.draw()

    def showEvent(self, event):
        super().showEvent(event)
        self.timer.start()
        self.queried = 0
        self.tick()

    def hideEvent(self, event):
        if self.online and (
            self.remote or self.pending_at or self.index >= 3 and self.state == 1
        ):
            self.send("DANCE:STOP")
        self.expected = None
        self.reset_start()
        self.finish("Ansicht geschlossen")
        self.timer.stop()
        self.end_preview()
        super().hideEvent(event)

    def tick(self):
        now = time.monotonic()
        if self.confirm_at and (now - self.confirm_at > 8 or self.live_block()):
            self.reset_start()
        if self.pending_at:
            if now - self.pending_at <= 0.8:
                return
            self.reset_start()
            self.start_error = "Startzeit abgelaufen · Build 40 und Verbindung prüfen"
        if self.remote and (now - self.updated > 0.52 or now - self.last_packet > 0.45):
            self.halt()
            return
        if (
            self.index >= 3
            and not self.previewing
            and self.take
            and (
                now - self.updated > 0.52
                or not self.ready()
                or (self.take.virtual and self.music.failed())
            )
        ):
            self.halt()
            self.info.setText("Stopp · Verbindung, Musik oder Telemetrie fehlt")
            return
        self.controls()
        if (
            self.online
            and now - self.queried > (0.1 if self.state == 1 or self.expected else 0.35)
            and (not self.request or self.request.done())
        ):
            self.send(
                "DANCE:K"
                if (self.remote or self.ready()) and not self.previewing
                else "DANCE?"
            )
        if self.online and self.supported and now - self.updated > 1.5:
            self.supported = False
            self.info.setText("Status fehlt · Stopp am micro:bit mit B")
            self.controls()
        self.draw()

    def draw_sync(self):
        dur = sync.DURATIONS[self.index - 3]
        elapsed = 0
        if self.previewing:
            elapsed = self.music.player.position()
            if (
                self.music.failed()
                or self.music.player.mediaStatus()
                == sync.QMediaPlayer.MediaStatus.EndOfMedia
            ):
                self.end_preview()
                self.info.setText(
                    "Vorschau beendet"
                    if not self.music.failed()
                    else "Audioausgabe fehlt"
                )
        elif self.take:
            virtual = getattr(self.rx, "virtual", False)
            elapsed = (
                self.ms if virtual else self.clock.read(time.monotonic())
            ) - sync.LEAD
            if virtual and self.take.rows:
                elapsed = self.take.rows[-1]["ms"]
                if getattr(self.rx, "paused", False):
                    self.music.sync(elapsed, True)
            # On real hardware PWM1 owns the soundtrack. The Mac is silent.
        elif self.state == 2:
            elapsed = self.position if self.index == 5 else dur
        self.position = elapsed
        self.stage.frame(
            self.index, min(elapsed, dur), bool(self.take or self.previewing)
        )
        if self.previewing:
            detail = "Lokale Musikvorschau · Sollbewegungen ohne Antrieb"
        elif self.take:
            detail = "CSV-Aufnahme läuft · Bei einem Tabwechsel stoppt der Proxi."
            if self.take.virtual and self.music.started:
                detail += Message("    Player {} ms", format(self.music.offset, "+.0f"))
        elif (
            getattr(self.rx, "virtual", False)
            and self.music.failed()
            and self.index != 5
        ):
            detail = "Musikdatei oder Audiogerät fehlt · Start gesperrt."
        elif self.index == 5:
            detail = "Absoluter Kompasskurs · Winkel einstellen und mit „Kurs wählen“ übernehmen. Der Proxi dreht bis zum Ziel und hält an."
        else:
            detail = "Winkel ab Start · ↑ ↓ Schrittpaar · Echter Start mit Ton am Proxi. Die Stereofassung läuft nur in der Vorschau oder Simulation."
        self.hint.setText(detail)

    def draw(self):
        self.draw_stage()
        if self.confirm_at:
            self.hint.setText(
                "Start bestätigen, wenn die Fläche vorne und hinten frei ist und kein Kabel spannt. Die Bestätigung gilt 8 Sekunden."
            )
        elif (
            self.online
            and not getattr(self.rx, "virtual", False)
            and self.state != 1
            and not self.previewing
        ):
            reason = self.live_block()
            if self.start_error:
                self.hint.setText(self.start_error)
            elif reason:
                self.hint.setText(reason)

    def draw_stage(self):
        try:
            if self.index >= 3:
                self.draw_sync()
                return
            score = audio.scores()[self.index]
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
            self.hint.setText(Message("Vorschau nicht verfügbar · {}", exc))
            return
        active = self.previewing or (self.state == 1 and self.supported)
        elapsed = 0
        if self.previewing:
            elapsed = max(0, int(1000 * (time.monotonic() - self.origin)))
            if elapsed >= score.duration:
                self.end_preview()
                self.info.setText("Vorschau beendet")
                active = False
        elif active:
            elapsed = self.ms
            if not getattr(self.rx, "virtual", False):
                elapsed += min(250, int((time.monotonic() - self.updated) * 1000))
        elif self.state == 2:
            elapsed = score.duration
        self.stage.frame(self.index, min(elapsed, score.duration), active)
        if active:
            self.hint.setText(
                (
                    "Vorschau · Originalmotoren und Melodie"
                    if self.motor_mix.isChecked()
                    else "Vorschau · nur Melodie"
                )
                if self.previewing
                else "Stick, Trigger oder Steuerkreuz stoppt den Tanz. Menü und B am Gerät stoppen ebenfalls."
            )
        else:
            self.hint.setText(
                "← → Drehen     ↑ Vorwärts     ↓ Rückwärts     · Pause     |     Pendel bleibt auf der Stelle. Sonst vorne 40 cm und hinten freie Fläche lassen. Hinten gibt es keine Sensoren."
            )

    def play_preview(self):
        if self.state == 1 or self.previewing or self.pending_at or self.remote:
            return
        self.reset_start()
        if self.index >= 3:
            if self.index == 5:
                return
            self.music.load(self.index)
            self.previewing = True
            self.controls()
            self.info.setText("Vorschau am Mac")
            self.music.sync(0)
            return
        if self.work is None:
            self.work = tempfile.TemporaryDirectory()
        motors = self.motor_mix.isChecked()
        path = Path(self.work.name) / f"dance-{self.index}-{int(motors)}.wav"
        try:
            if not path.exists():
                audio.write_dance(path, self.index, motors=motors)
        except (ValueError, RuntimeError, subprocess.SubprocessError, OSError) as exc:
            self.info.setText(Message("Vorschau fehlgeschlagen · {}", exc))
            return
        self.previewing = True
        self.origin = time.monotonic()
        self.controls()
        self.info.setText("Vorschau am Mac")
        self.player.start("/usr/bin/afplay", [str(path)])

    def silent(self, *args):
        if self.previewing:
            self.info.setText("Vorschau ohne Ton · afplay nicht verfügbar")

    def started(self):
        if self.previewing:
            self.origin = time.monotonic()

    def end_preview(self):
        if self.previewing:
            self.music.stop()
        if self.player.state() != QProcess.ProcessState.NotRunning:
            self.player.terminate()
        self.previewing = False
        self.controls()

    def halt(self):
        self.reset_start()
        self.expected = None
        self.finish("Stopp")
        self.end_preview()
        if self.online:
            self.send("DANCE:STOP")
        else:
            self.info.setText("Vorschau gestoppt")
        self.draw()

    def cleanup(self):
        self.reset_start()
        self.expected = None
        self.finish("Dashboard geschlossen")
        self.timer.stop()
        self.end_preview()
        if self.player.state() != QProcess.ProcessState.NotRunning:
            self.player.waitForFinished(500)
        if self.work:
            self.work.cleanup()
            self.work = None
