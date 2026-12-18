"""Read-only, scan-relative polar IR map with firmware decisions and timed replay."""

import asyncio
import math
import time
from collections import deque

import radar_protocol as rp
from display_text import Message, joined
from PyQt6.QtCore import QPointF, QRectF, Qt, QTimer, QUrl
from PyQt6.QtGui import (
    QColor,
    QDesktopServices,
    QFont,
    QPainter,
    QPainterPath,
    QPen,
    QPolygonF,
    QRadialGradient,
)
from PyQt6.QtWidgets import (
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QProgressBar,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from ..i18n import CheckBox, Combo, tr
from .magnetometer import button, label

MINT = "#51e4af"
BLUE = "#70caff"
AMBER = "#ffc16b"
RED = "#ff757d"
DIM = "#a0b6c8"
WHITE = "#edf6ff"
GREY = "#536b7d"
PINK = "#e2a5ff"


def point(angle, radius):
    a = math.radians(angle)
    return QPointF(-math.sin(a) * radius, -math.cos(a) * radius)


def wedge(angle, span, inner, outer):
    path = QPainterPath()
    path.moveTo(point(angle - span / 2, inner))
    path.lineTo(point(angle - span / 2, outer))
    path.arcTo(
        QRectF(-outer, -outer, 2 * outer, 2 * outer), 90 + angle - span / 2, span
    )
    path.lineTo(point(angle + span / 2, inner))
    if inner:
        path.arcTo(
            QRectF(-inner, -inner, 2 * inner, 2 * inner), 90 + angle + span / 2, -span
        )
    path.closeSubpath()
    return path


def text_at(p, x, y, text, color, size=12, bold=False):
    font = QFont(p.font())
    font.setPixelSize(size)
    font.setBold(bold)
    p.setFont(font)
    p.setPen(QColor(color))
    p.drawText(
        QRectF(x - 72, y - 11, 144, 22),
        Qt.AlignmentFlag.AlignCenter,
        tr(p.device(), text),
    )


def tint(color, alpha):
    c = QColor(color)
    c.setAlpha(int(alpha))
    return c


def rel(angle, base):
    if angle is None or base is None:
        return "—"
    value = rp.signed(angle - base)
    return (
        Message("{}° ", format(abs(value), ".0f"))
        + ("links" if value > 0 else "rechts")
        if abs(value) >= 0.5
        else "geradeaus"
    )


def quality(v):
    cm = v & 63
    if not cm:
        return "Unbekannt", GREY
    if v & 64:
        return "Unruhig", PINK
    if cm <= 25:
        return "Nah", RED
    if cm < 40:
        return "Vorsicht", AMBER
    if cm >= 55:
        return "Messgrenze", MINT
    return "Freier Sektor", MINT


class PolarView(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(380, 365)
        self.setMouseTracking(True)
        self.frame = None
        self.stale = False
        self.follow = False
        self.selected = None

    def geometry_for_plot(self):
        return (
            self.width() / 2,
            self.height() / 2,
            min(self.width() - 98, self.height() - 94) / 2,
        )

    def base(self):
        f = self.frame
        return f["heading"] if self.follow and f["heading"] is not None else f["origin"]

    def mouseMoveEvent(self, event):
        self.selected = None
        if self.frame:
            x, y, r = self.geometry_for_plot()
            pos = event.position() - QPointF(x, y)
            if 20 < math.hypot(pos.x(), pos.y()) < r * 1.10:
                angle = math.degrees(math.atan2(-pos.x(), -pos.y()))
                self.selected = (
                    round((angle + self.base() - self.frame["origin"]) / 20) % 18
                )
        self.update()

    def leaveEvent(self, event):
        self.selected = None
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        f = self.frame
        x, y, r = self.geometry_for_plot()
        p.fillRect(self.rect(), QColor("#0d1721"))
        p.translate(x, y)
        g = QRadialGradient(0, 0, r)
        g.setColorAt(0, QColor("#173142"))
        g.setColorAt(1, QColor("#101e2b"))
        p.setBrush(g)
        p.setPen(Qt.PenStyle.NoPen)
        p.drawEllipse(QPointF(0, 0), r, r)
        if self.stale:
            p.setOpacity(0.35)
        base = self.base() if f else 0
        offset = rp.signed(f["origin"] - base) if f else 0
        for j in range(18):
            a = offset + j * 20
            p.setPen(QPen(QColor("#263b4c"), 1))
            p.drawLine(point(a - 10, 15), point(a - 10, r))
            if not f:
                continue
            val = f["cells"][j]
            cm = val & 63
            age = f["ages"][j]
            if cm:
                color = quality(val)[1]
                dim = (0.42 if f["flags"] & 16 else 1) * max(0.48, 1 - age / 120)
                end = r * cm / 55
                p.fillPath(wedge(a, 18.3, 14, end), tint(color, 56 * dim))
                p.fillPath(wedge(a, 18.3, end - 3, end), tint(color, 233 * dim))
                p.setPen(QPen(tint(color, 245 * dim), 1.6))
                p.setBrush(QColor("#0d1721") if cm == 55 else tint(color, 225 * dim))
                p.drawEllipse(point(a, end - 1.5), 3.7, 3.7)
            if val & 128:
                p.fillPath(wedge(a, 18.6, r + 0.5, r + 5), QColor(PINK))
            if self.selected == j:
                p.fillPath(wedge(a, 19, 17, r), tint(WHITE, 32))
        p.setBrush(Qt.BrushStyle.NoBrush)
        for cm in (10, 25, 40, 55):
            d = r * cm / 55
            p.setPen(QPen(QColor("#415669" if cm == 55 else "#334859"), 1))
            p.drawEllipse(QPointF(), d, d)
        for j in range(36):
            a = j * 10
            p.setPen(QPen(QColor("#728fa3" if j % 2 == 0 else "#425c70"), 1))
            p.drawLine(point(a, r + 7), point(a, r + (12 if j % 2 == 0 else 9)))
            if j % 2 == 0:
                v = point(a, r + 25)
                angle = int(rp.signed(a))
                name = (
                    f"{angle:+d}°"
                    if angle not in (0, -180)
                    else ("0°" if not angle else "180°")
                )
                text_at(
                    p, v.x(), v.y(), name, WHITE if not angle else DIM, 11, not angle
                )
        for cm in (10, 25, 40, 55):
            d = r * cm / 55
            text_at(p, d - 3, 9, str(cm), DIM, 10)
        if f:
            if f["width"] and f["first"] != 255 and any(v & 63 for v in f["cells"]):
                middle = offset + (f["first"] + (f["width"] - 1) / 2) * 20
                p.fillPath(
                    wedge(middle, min(f["width"] * 20 - 1, 359), r + 1, r + 5),
                    tint(MINT, 80 if f["flags"] & 16 else 245),
                )
            if f["cursor"] != 255:
                a = offset + 20 * f["cursor"]
                p.fillPath(wedge(a, 19, 18, r), tint(BLUE, 32))
                p.setPen(QPen(QColor(BLUE), 1.3, Qt.PenStyle.DotLine))
                p.drawLine(point(a, 22), point(a, r))
            if f["chosen"] != 255 and f["cells"][f["chosen"]] & 63:
                a = offset + 20 * f["chosen"]
                p.setPen(
                    QPen(
                        tint(MINT, 95 if f["flags"] & 16 else 255),
                        2,
                        Qt.PenStyle.DashLine,
                    )
                )
                p.drawLine(point(a, 18), point(a, r + 3))
                p.setBrush(QColor(MINT))
                p.setPen(Qt.PenStyle.NoPen)
                p.drawPolygon(
                    QPolygonF(
                        [
                            point(a, r - 11),
                            point(a - 2.4, r - 23),
                            point(a + 2.4, r - 23),
                        ]
                    )
                )
            if f["heading"] is not None:
                a = rp.signed(f["heading"] - base)
                p.setPen(QPen(QColor(BLUE), 1.8))
                p.drawLine(point(a, 14), point(a, r - 1))
                if f["flags"] & 2:
                    # Side-by-side symbols share one bearing. Sensor field of view is unknown.
                    for k, mm in enumerate((f["left"], f["right"])):
                        v = point(a, r * mm / 55) + point(
                            a + (90 if k == 0 else -90), 5
                        )
                        p.setPen(QPen(QColor(WHITE), 1.3))
                        p.setBrush(QColor(quality(mm)[1]))
                        p.drawRoundedRect(
                            QRectF(v.x() - 3.4, v.y() - 3.4, 6.8, 6.8), 1, 1
                        )
                p.save()
                p.rotate(-a)
                p.setBrush(QColor("#112332"))
                p.setPen(QPen(QColor(BLUE), 1.6))
                p.drawEllipse(QPointF(), 17, 17)
                p.setBrush(QColor(BLUE))
                p.drawPolygon(
                    QPolygonF(
                        [QPointF(0, -12), QPointF(-8, 8), QPointF(0, 4), QPointF(8, 8)]
                    )
                )
                p.restore()
        p.resetTransform()
        p.setOpacity(1)
        p.setPen(QColor(DIM))
        p.drawText(14, 22, "IR  /  cm")
        if f and self.selected is not None:
            j = self.selected
            val = f["cells"][j]
            age = f["ages"][j]
            desc = quality(val)[0]
            if val & 128:
                desc = Message("{}{}", desc, " · gemieden")
            age_text = Message("   ·   {} s alt", age) if age < 255 else ""
            info = Message(
                "{}° ab Scanachse   ·   {} cm   ·   {}{}",
                format(int(rp.signed(j * 20)), "+d"),
                rp.distance(val & 63),
                desc,
                age_text,
            )
            p.fillRect(
                QRectF(8, self.height() - 34, self.width() - 16, 27), QColor("#102635")
            )
            p.drawText(
                QRectF(10, self.height() - 34, self.width() - 20, 27),
                Qt.AlignmentFlag.AlignCenter,
                tr(self, info),
            )
        if not f or self.stale:
            p.fillRect(QRectF(0, y - 23, self.width(), 46), tint("#0d1721", 230))
            p.setPen(QColor(AMBER if self.stale else DIM))
            p.drawText(
                QRectF(0, y - 22, self.width(), 44),
                Qt.AlignmentFlag.AlignCenter,
                tr(
                    self,
                    "Keine aktuellen Messwerte"
                    if self.stale
                    else "Warte auf Radardaten",
                ),
            )
        p.end()


class RadarWidget(QWidget):
    def __init__(self, rx):
        super().__init__()
        self.rx = rx
        self.online = False
        self.demo = False
        self.replay = False
        self.virtual = False
        self.history = deque(maxlen=1500)
        self.recording = []
        self.frame = None
        self.last_frame = self.last_query = 0
        self.query_task = None
        self.playing = False
        self.position = 0
        self.setup()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)
        rx.radar_received.connect(self.receive)
        rx.text_received.connect(self.response)
        self.connected(False)

    def setup(self):
        self.setStyleSheet("""
            QComboBox {background:#223341; color:#e7f2f7; border-radius:4px; padding:7px;min-width:165px;}
            QCheckBox {color:#b7cfe0; font-size:12px;}
            QProgressBar {background:#263442; height:7px; border:none; border-radius:3px;}
            QProgressBar::chunk {background:#51e4af; border-radius:3px;}
            QSlider::groove:horizontal {background:#344959; height:5px;border-radius:2px;}
            QSlider::handle:horizontal {background:#71cffc; width:13px; margin:-5px 0; border-radius:6px;}
        """)
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(10)
        top = QHBoxLayout()
        self.mode = label("", MINT, 13, True)
        top.addWidget(self.mode, 1)
        self.follow = CheckBox("Fahrtrichtung oben")
        self.follow.toggled.connect(self.orient)
        top.addWidget(self.follow)
        self.live = button("Live", self.return_live)
        top.addWidget(self.live)
        top.addWidget(button("Laden", self.open_recording))
        self.export = button("Exportieren", self.save)
        top.addWidget(self.export)
        root.addLayout(top)
        content = QHBoxLayout()
        content.setSpacing(14)
        root.addLayout(content, 1)
        self.view = PolarView()
        content.addWidget(self.view, 5)
        panel = QFrame()
        panel.setStyleSheet("QFrame#radarPanel {background:#121c26;border-radius:8px;}")
        panel.setObjectName("radarPanel")
        content.addWidget(panel, 3)
        info = QVBoxLayout(panel)
        info.setContentsMargins(16, 16, 16, 16)
        info.setSpacing(8)
        self.title = label("Bereit", WHITE, 20, True)
        self.why = label("Mit Ozzy verbinden und Proxi normal starten.", DIM, 14)
        info.addWidget(self.title)
        info.addWidget(self.why)
        self.bar = QProgressBar()
        self.bar.setTextVisible(False)
        self.bar.setRange(0, 18)
        self.bar.setValue(0)
        info.addWidget(self.bar)
        self.count = label("")
        info.addWidget(self.count)
        measures = QGridLayout()
        self.numbers = []
        for i, name in enumerate(("IR LINKS", "IR RECHTS", "KURS", "ZIELKURS")):
            row, col = divmod(i, 2)
            measures.addWidget(label(name, DIM, 11, True), row * 2, col)
            value = label("—", WHITE, 20, True)
            measures.addWidget(value, row * 2 + 1, col)
            self.numbers.append(value)
        info.addLayout(measures)
        self.selection = label("Noch keine Ausweichrichtung", MINT, 15, True)
        self.choice = label("")
        self.alert = label("", AMBER, 12)
        self.events = label("", DIM, 12)
        info.addWidget(self.selection)
        info.addWidget(self.choice)
        info.addWidget(self.alert)
        info.addStretch()
        info.addWidget(self.events)
        info.addStretch()
        self.instructions = label(
            "↑ Automatik starten oder erneut prüfen\nView + ↑ nur Rundscan · B am Gerät stoppt",
            DIM,
            12,
        )
        info.addWidget(self.instructions)
        self.message = label(
            "Radar ist eine Darstellung der beiden IR-Sensoren.", DIM, 11
        )
        info.addWidget(self.message)
        legend = QHBoxLayout()
        for name, color in (
            ("●  Nah bis 25", RED),
            ("●  Vorsicht", AMBER),
            ("●  Ab 40", MINT),
            ("○  Unbekannt", DIM),
            ("◆  Instabil / meiden", PINK),
            ("▲  Proxi", BLUE),
        ):
            legend.addWidget(label(name, color, 12, True))
        root.addLayout(legend)
        self.controls = QWidget()
        controls = QHBoxLayout(self.controls)
        controls.setContentsMargins(0, 0, 0, 0)
        self.scene = Combo()
        self.scene.currentIndexChanged.connect(self.change_scene)
        controls.addWidget(self.scene)
        self.play = button("Start", self.play_pause)
        controls.addWidget(self.play)
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.sliderPressed.connect(self.pause)
        self.slider.valueChanged.connect(self.seek)
        controls.addWidget(self.slider, 1)
        self.jump = button("Entscheidung", self.decision)
        controls.addWidget(self.jump)
        self.clock = label("")
        self.clock.setMinimumWidth(92)
        controls.addWidget(self.clock)
        self.speed = Combo()
        self.speed.setStyleSheet("min-width:44px")
        self.speed.addItems(["1×", "4×", "8×", "16×"])
        self.speed.setCurrentIndex(2)
        controls.addWidget(self.speed)
        root.addWidget(self.controls)
        self.controls.hide()

    def connected(self, enabled):
        self.online = enabled
        self.last_query = 0
        self.last_frame = 0
        if self.replay:
            self.live.setVisible(self.online or self.demo)
            return
        if enabled:
            self.history.clear()
            self.view.frame = self.frame = None
        self.mode.setText("Live · warte" if enabled else "Getrennt")
        self.live.setVisible(False)
        self.playing = False
        if enabled:
            self.title.setText("Warte auf Messdaten")
            self.why.setText("Lesende BLE-Verbindung zu Ozzy")
            self.bar.setValue(0)
            for cell in self.numbers:
                cell.setText("—")
            for text in (
                self.count,
                self.selection,
                self.choice,
                self.alert,
                self.events,
            ):
                text.clear()
        elif self.frame:
            self.alert.setText("Verbindung unterbrochen. Karte eingefroren.")
        self.export.setEnabled(bool(self.history))
        self.view.stale = bool(self.frame)
        self.view.update()

    def response(self, text):
        if self.isVisible() and text == "ERR:UNKNOWN" and not self.last_frame:
            self.why.setText("Radardaten erfordern die neue Firmware ab Build 4.")

    def receive(self, frame):
        if self.replay or not self.online:
            return
        self.last_frame = time.monotonic()
        self.history.append(frame)
        self.export.setEnabled(True)
        self.show_frame(frame)

    def orient(self, value):
        self.view.follow = value
        self.view.update()

    def setup_demo(self):
        from radar_demo import SCENES

        self.demo = True
        self.scene.blockSignals(True)
        self.scene.addItems(SCENES)
        self.scene.blockSignals(False)
        self.scene.show()
        self.change_scene(0)

    def change_scene(self, index):
        if index < 0 or not self.demo:
            return
        from radar_demo import scene

        self.start_replay(scene(index), True, True)
        self.speed.setCurrentIndex(2)

    def start_replay(self, frames, simulation, play=False):
        self.replay = True
        self.simulation = simulation
        self.recording = frames
        self.times = [0]
        for a, b in zip(frames, frames[1:]):
            self.times.append(self.times[-1] + ((b["ms"] - a["ms"]) & 0xFFFFFFFF))
        self.controls.show()
        self.live.setVisible(self.online or self.demo)
        self.live.setText("Demo" if self.demo else "Live")
        self.export.setEnabled(True)
        self.slider.setRange(0, len(frames) - 1)
        self.slider.setValue(0)
        self.seek(0)
        self.pause()
        if play:
            self.play_pause()

    def return_live(self):
        if self.demo:
            self.scene.show()
            self.change_scene(self.scene.currentIndex())
            return
        self.replay = False
        self.pause()
        self.controls.hide()
        self.connected(self.online)

    def pause(self):
        self.playing = False
        self.play.setText("Start")

    def play_pause(self):
        if self.playing:
            self.pause()
        else:
            if self.slider.value() == self.slider.maximum():
                self.slider.setValue(0)
            self.playing = True
            self.play.setText("Pause")
            self.timer_base = time.monotonic()

    def decision(self):
        self.pause()
        position = next(
            (
                k
                for k, f in enumerate(self.recording)
                if f["chosen"] != 255 or f["state"] in (8, 9)
            ),
            len(self.recording) - 1,
        )
        self.slider.setValue(position)

    def seek(self, index):
        if not self.recording:
            return
        self.position = self.times[index]
        self.show_frame(self.recording[index])
        self.clock.setText(
            f"{self.position / 1000:.1f} / {self.times[-1] / 1000:.1f} s"
        )

    def tick(self):
        now = time.monotonic()
        if self.replay:
            if self.playing:
                from bisect import bisect_right

                self.position += (
                    (now - self.timer_base)
                    * 1000
                    * (1, 4, 8, 16)[self.speed.currentIndex()]
                )
                self.timer_base = now
                idx = bisect_right(self.times, self.position) - 1
                pos = self.position
                self.slider.setValue(idx)
                self.position = pos
                if idx == len(self.recording) - 1:
                    self.pause()
            return
        if not self.online or not self.isVisible() or getattr(self.rx, "paused", False):
            return
        if now - self.last_query >= 1.2 and (
            self.query_task is None or self.query_task.done()
        ):
            self.last_query = now
            self.query_task = asyncio.ensure_future(self.rx.send_command("RADAR?"))
        if self.last_frame and now - self.last_frame > 1.0 and not self.view.stale:
            self.view.stale = True
            self.view.update()
            self.mode.setText("Daten veraltet")
            self.alert.setText("Keine aktuelle Freigabe. Letzte Karte eingefroren.")

    def show_frame(self, f):
        self.view.frame = self.frame = f
        self.view.stale = False
        self.view.update()
        state = f["state"]
        flags = f["flags"]
        self.mode.setText(
            ("Simulation" if self.simulation else "Wiedergabe")
            if self.replay
            else ("Simulation" if self.virtual else "Live · BLE")
        )
        self.title.setText(rp.STATES[state])
        self.title.setStyleSheet(
            f"background:transparent;font-size:20px;font-weight:bold;color:{RED if state == 8 else WHITE};"
        )
        self.why.setText(rp.REASONS[f["reason"]])
        total = 18 if flags & 8 else 7
        known = sum(1 for c in f["cells"] if c & 63)
        self.bar.setRange(0, total)
        self.bar.setValue(min(total, known))
        count = (
            Message("Scan {}   ·   {}/{} Sektoren", f["scan"], known, total)
            if known
            else "Aktuelle Frontmessung"
        )
        if state in (4, 5, 6):
            count += Message("   ·   {}/4 Proben", f["samples"])
        elif known:
            count += Message(
                "   ·   bis {} s alt", max(a for a in f["ages"] if a != 255)
            )
        self.count.setText(count)
        self.bar.setVisible(bool(known or state in (4, 5, 6)))
        if not known:
            self.bar.setRange(0, 4)
            self.bar.setValue(f["samples"])
        for j, key in enumerate(("left", "right", "heading", "target")):
            value = f[key]
            self.numbers[j].setText(
                (rp.distance(value) + " cm" if value else "—")
                if j < 2
                else (f"{value:.0f}°" if value is not None else "—")
            )
        if state == 8 and f["reason"] in (2, 12, 13, 19):
            if f["reason"] == 12:
                self.selection.setText("I · Infrarot")
                self.choice.setText("Visier prüfen und auf zwei aktuelle IR-Werte warten.")
            elif f["reason"] == 13:
                self.selection.setText("M · Kompass")
                self.choice.setText("Proxi ruhig halten und Magnetfeld prüfen.")
            else:
                self.selection.setText("! · Abstand prüfen")
                self.choice.setText("LB/RB braucht zum Gehen beidseits mehr als 27 cm.")
        elif f["chosen"] != 255 and known:
            self.selection.setText(
                Message(
                    "Gewählt   ·   {}", rel(f["origin"] + 20 * f["chosen"], f["origin"])
                )
            )
            self.choice.setText(
                Message(
                    "{} zusammenhängende Sektoren  ·  ab Scanachse {}°",
                    f["width"],
                    format(f["origin"], ".0f"),
                )
            )
        elif f["cursor"] != 255 and state in (3, 5):
            self.selection.setText(
                Message(
                    "Messrichtung   ·   {}",
                    rel(f["origin"] + 20 * f["cursor"], f["origin"]),
                )
            )
            self.choice.setText(
                Message(
                    "Scanachse {}°   ·   Restwinkel {}°",
                    format(f["origin"], ".0f"),
                    format(abs(f["remaining"]), ".1f"),
                )
            )
        else:
            self.selection.setText(
                "Nur Karte · kein Vortrieb" if flags & 32 else "Keine Lücke gewählt"
            )
            self.choice.setText(
                "Mindestens drei stabile Nachbarsektoren erforderlich."
                if state == 8
                else "Helle Quadrate zeigen die beiden aktuellen IR-Werte."
            )
        if state == 8:
            warning = "Stopp. Erst Umgebung prüfen, dann erneut steuern."
        elif not flags & 2 or not flags & 4:
            warning = "Sensorwerte fehlen. Keine verlässliche Projektion."
        elif flags & 16 and known:
            warning = "Vorheriger Scan · während der Fahrt nur zur Orientierung."
        elif flags & 128:
            warning = "Tempo reduziert · Abstand prüfen."
        else:
            warning = "* 55 cm ist die Messgrenze. Ein schwaches Echo kann auch eine dunkle Fläche sein."
        self.alert.setText(warning)
        sequence = (
            self.recording[: self.slider.value() + 1] if self.replay else self.history
        )
        entries = []
        last = None
        for item in reversed(sequence):
            tag = item["state"], item["scan"], item["cursor"]
            if last != tag:
                if len(entries) >= 3:
                    break
                last = tag
                entries.append("")
            age = ((f["ms"] - item["ms"]) & 0xFFFFFFFF) / 1000
            name = rp.STATES[item["state"]]
            if item["cursor"] != 255:
                name = Message(
                    "{}   {}°", name, format(rp.signed(item["cursor"] * 20), "+d")
                )
            entries[-1] = Message("vor {} s    {}", format(age, ".1f"), name)
        self.events.setText(
            joined("\n", entries) if state and self.height() >= 580 else ""
        )
        self.instructions.setText(
            "Zeitachse zum Prüfen der einzelnen Entscheidungen verschieben."
            if self.replay
            else "↑ Automatik oder neuer Versuch\nView + ↑ Rundscan · B am Gerät stoppt"
        )
        if self.virtual and not self.replay:
            self.instructions.setText(
                "Virtueller Proxi · Neu setzt Position und Sensoren zurück."
            )
        self.message.setText(
            "IR-Reflexion · kein Kantensensor. Sektoren mit der Maus prüfen."
        )

    def open_recording(self):
        path, _ = QFileDialog.getOpenFileName(
            self,
            tr(self, "Radarfahrt öffnen"),
            str(rp.ROOT),
            tr(self, "Radar (radar.json)"),
        )
        if not path:
            return
        try:
            frames, simulation = rp.load_frames(path)
            self.scene.hide()
            self.speed.setCurrentIndex(0)
            self.start_replay(frames, simulation)
        except (ValueError, TypeError, KeyError, OSError) as exc:
            self.message.setText(Message("Fehler beim Öffnen · {}", exc))

    def save(self):
        try:
            frames = self.recording if self.replay else list(self.history)
            folder = rp.save_frames(
                frames, self.simulation if self.replay else self.virtual
            )
            self.grab().save(str(folder / "ansicht.png"))
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(folder)))
        except (OSError, ValueError) as exc:
            self.message.setText(Message("Export fehlgeschlagen · {}", exc))
