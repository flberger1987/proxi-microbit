"""Magnetometer calibration, rotatable point cloud and motor-field verification."""

import asyncio
import csv
import json
import math
import secrets
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from display_text import Message, joined
from mag_protocol import (
    CSV_HEADER,
    DIRECTIONS,
    FACES,
    WINDOW,
    State,
    export_rows,
    instruction,
)
from PyQt6.QtCore import QPointF, Qt, QTimer, QUrl
from PyQt6.QtGui import QColor, QDesktopServices, QPainter, QPen, QPolygonF
from PyQt6.QtWidgets import (
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QProgressBar,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from ..i18n import Button, CheckBox, Label, Plot, tr
from .bench import BenchSession

GREEN, AMBER, BLUE, DIM = "#55e2ad", "#ffae6c", "#80b9ff", "#9aaebe"
ROOT = Path(__file__).resolve().parents[3] / "messungen" / "magnetometer"
STATES = {
    State.IDLE: "Bereit",
    State.CAL: "Kalibrierung läuft",
    State.SAVED: "Kalibrierung gespeichert",
    State.COVERAGE: "Zu wenige Lagen oder Raumsektoren. Alle Seiten nach oben drehen.",
    State.SHAPE: "Feld zu ungleichmäßig. Abstand zu Metall und Magneten vergrößern.",
    State.FLASH: "Speichern fehlgeschlagen. Bisherige Werte bleiben erhalten.",
    State.TIMEOUT: "Zeit abgelaufen. Messung neu starten.",
    State.CANCELLED: "Abgebrochen",
    State.TRAIN: "Motorfeld wird vermessen",
    State.READY: "Gegenprobe bestanden · noch nicht aktiv",
    State.REJECTED: "Gegenprobe oder Plausibilität unzureichend. Bisheriges Profil bleibt.",
    State.APPLIED: "Motorkorrektur gespeichert und aktiv",
    State.DISABLED: "Motorkorrektur ausgeschaltet",
    State.MOVED: "Lage oder Ruhefeld stark verändert. Aufbau fixieren und neu messen.",
    State.INTERRUPTED: "Messung unterbrochen. Verbindung und Motorfreigabe prüfen.",
    State.SENSOR_ERROR: "Magnetometer nicht verfügbar",
    State.BUSY: "Gerät nicht bereit",
}


def rejection_reason(model):
    """Explain a completed firmware rejection using the same fixed-point limits."""
    if not model or model["mode"] != 3:
        return STATES[State.REJECTED]
    before = round(model["before"] * 100)
    after = round(model["after"] * 100)
    if any(sum(round(x * 10) ** 2 for x in vec) > 200**2 for vec in model["effects"]):
        return "Motorfeld über 20 µT bei voller Leistung. Aufbau prüfen."
    if not any(any(vec) for vec in model["effects"]):
        return "Keine Richtung zeigte eine verlässliche Verbesserung. Kompassprofil bleibt aktiv."
    if before < 80:
        return "Ausgangsfehler unter 0,8 µT. Keine verlässliche Korrektur messbar."
    if 5 * after > 4 * before:
        return "Die Korrektur senkt den Prüffehler um weniger als 20 %."
    return "Gesamtfehler kleiner, aber mindestens eine Richtung ist um mehr als 0,30 µT schlechter."


def label(text="", color=DIM, size=13, bold=False):
    item = Label(text)
    item.setTextFormat(Qt.TextFormat.PlainText)
    item.setStyleSheet(
        f"font-size:{size}px; color:{color}; font-weight:{600 if bold else 400}; background:transparent;"
    )
    item.setWordWrap(True)
    return item


def button(text, fn, primary=False):
    b = Button(text)
    b.setMinimumHeight(33)
    b.setStyleSheet(
        "QPushButton {border-radius:5px; padding: 6px 12px; font-size:13px;"
        + (
            "background:#55e2ad;color:#081c1b;font-weight:bold;"
            if primary
            else "background:#24323d;color:#e1ebf3;"
        )
        + "} QPushButton:hover {background:#387d69;color:white;}"
        "QPushButton:checked {background:#204537;color:#71f7c5;}"
        "QPushButton:disabled {background:#1b222a;color:#788593;}"
    )
    b.clicked.connect(fn)
    return b


class FieldCloud(QWidget):
    """Orthographic XYZ projection with depth shading. No OpenGL dependency."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(320, 238)
        self.yaw, self.pitch, self.zoom = 0.54, 0.38, 1
        self.raw = self.fixed = np.empty((0, 3))
        self.raw_visible = self.fixed_visible = True
        self.drag = None
        self.setCursor(Qt.CursorShape.OpenHandCursor)

    def home(self):
        self.yaw, self.pitch, self.zoom = 0.54, 0.38, 1
        self.update()

    def mousePressEvent(self, e):
        self.drag = e.position()
        self.setCursor(Qt.CursorShape.ClosedHandCursor)

    def mouseMoveEvent(self, e):
        if self.drag is not None:
            d = e.position() - self.drag
            self.drag = e.position()
            self.yaw += d.x() * 0.01
            self.pitch += d.y() * 0.01
            self.update()

    def mouseReleaseEvent(self, e):
        self.drag = None
        self.setCursor(Qt.CursorShape.OpenHandCursor)

    def wheelEvent(self, e):
        self.zoom = min(3, max(0.5, self.zoom * 1.12 ** (e.angleDelta().y() / 120)))
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#101820"))
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        rotation = np.array(
            [[cy, -sy, 0], [sp * sy, sp * cy, -cp], [cp * sy, cp * cy, sp]]
        )
        w, h = self.width(), self.height()
        painter.translate(w / 2, h / 2)
        clouds = [
            (self.raw, AMBER, self.raw_visible),
            (self.fixed, GREEN, self.fixed_visible),
        ]
        size = min(w, h) * 0.40 * self.zoom
        bound = 60
        for data, _, visible in clouds:
            if len(data) and visible:
                bound = max(
                    bound,
                    10
                    * math.ceil(np.percentile(np.linalg.norm(data, axis=1), 99) / 10),
                )
        scale = size / bound
        angles = np.linspace(0, 2 * np.pi, 96)
        ring = np.stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)), axis=1)
        for k in range(3):
            painter.setPen(QPen(QColor("#2b3c4b"), 1))
            for radius in (0.5, 1):
                xy = np.roll(ring, k, axis=1) @ rotation[:2].T * size * radius
                painter.drawPolyline(QPolygonF([QPointF(x, y) for x, y in xy]))
        for name, (x, y) in zip("XYZ", rotation[:2].T * size):
            painter.setPen(QPen(QColor("#52667a"), 1))
            painter.drawLine(QPointF(-x, -y), QPointF(x, y))
            painter.setPen(QColor("#ccdae6"))
            painter.drawText(QPointF(x * 1.07 - 4, y * 1.07 + 4), tr(self, name))
        for values, color, visible in clouds:
            if not len(values) or not visible:
                continue
            points = values @ rotation.T * scale
            painter.setPen(Qt.PenStyle.NoPen)
            for x, y, z in points[np.argsort(points[:, 2])]:
                shade = QColor(color)
                shade.setAlpha(int(np.clip(155 + 95 * z / size, 60, 250)))
                painter.setBrush(shade)
                painter.drawEllipse(QPointF(x, y), 2.25, 2.25)
            painter.setBrush(QColor(color))
            painter.setPen(QPen(QColor("white"), 1))
            painter.drawEllipse(QPointF(*points[-1, :2]), 4.1, 4.1)
        painter.resetTransform()
        painter.setPen(QColor(DIM))
        painter.drawText(
            14, 22, tr(self, Message("±{} µT   ·   {} Punkte", bound, len(self.raw)))
        )
        painter.drawText(
            14, h - 13, tr(self, "Ziehen zum Drehen   /   Scrollen zum Zoomen")
        )
        painter.end()


class MagnetometerWidget(QWidget):
    def __init__(self, receiver):
        super().__init__()
        self.receiver = receiver
        self.bench = BenchSession(self, receiver, "MCANCEL")
        self.can_drive = False
        self.capability_asked = False
        self.online = False
        self.demo = None
        self.latest = self.params = self.model = self.epoch = None
        self.pending = self.polling = None
        self.parked = False
        self.last_rx = self.last_request = 0
        self.history = deque(maxlen=4000)
        self.cloud_points = deque(maxlen=600)
        self.frozen = False
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(12)
        head = QHBoxLayout()
        self.title = label("Magnetometer", "#ebf2fa", 22, True)
        head.addWidget(self.title)
        self.status = label("Warte auf Ozzy")
        head.addWidget(self.status, 1)
        self.export = button("CSV speichern", self.save)
        head.addWidget(self.export)
        layout.addLayout(head)
        body = QHBoxLayout()
        layout.addLayout(body, 1)
        left = QVBoxLayout()
        body.addLayout(left, 5)
        switches = QHBoxLayout()
        self.caltab = button("Kalibrierung", lambda: self.page(0))
        self.motortab = button("Motorfeld", lambda: self.page(1))
        for b in (self.caltab, self.motortab):
            b.setCheckable(True)
            switches.addWidget(b)
        switches.addStretch()
        self.raw_check, self.fixed_check = CheckBox("Roh"), CheckBox("Korrigiert")
        self.home_btn = button("Ansicht zurück", lambda: self.cloud.home())
        self.resume_btn = button("Live", self.resume_cloud)
        switches.addWidget(self.resume_btn)
        for check, color in [(self.raw_check, AMBER), (self.fixed_check, GREEN)]:
            check.setStyleSheet(f"color:{color}; font-size:13px;")
            check.setChecked(True)
            check.toggled.connect(self.visibility)
            switches.addWidget(check)
        switches.addWidget(self.home_btn)
        left.addLayout(switches)
        self.plots = QStackedWidget()
        self.cloud = FieldCloud()
        self.plots.addWidget(self.cloud)
        self.plots.addWidget(self.make_graphs())
        left.addWidget(self.plots, 1)
        table = QGridLayout()
        self.axes = []
        for i, caption in enumerate(
            ("Achse", "Roh · µT", "Korr. · µT", "Offset · µT", "Skalierung")
        ):
            table.addWidget(label(caption), 0, i)
        for j, axis in enumerate("XYZ"):
            table.addWidget(label(axis, "#dce8f1", 14, True), j + 1, 0)
            cells = []
            for i, color in enumerate((AMBER, GREEN, BLUE, "#dce8f1")):
                c = label("—", color, 15, True)
                cells.append(c)
                table.addWidget(c, j + 1, i + 1)
            self.axes.append(cells)
        left.addLayout(table)
        self.panel = QFrame()
        self.panel.setStyleSheet(
            "QFrame#magPanel {background:#121b24; border-radius:9px;}"
        )
        self.panel.setObjectName("magPanel")
        body.addWidget(self.panel, 3)
        info = QVBoxLayout(self.panel)
        info.setContentsMargins(18, 18, 18, 18)
        info.setSpacing(10)
        self.section = label("", "#f1f5f8", 18, True)
        self.hint = label("", "#c1d0de", 14)
        self.progress = QProgressBar()
        self.progress.setTextVisible(False)
        self.progress.setStyleSheet(
            "QProgressBar {background:#283744;border:none;height:9px;border-radius:4px;}"
            "QProgressBar::chunk {background:#55e2ad;border-radius:4px;}"
        )
        self.requirements = label("", "#c3daf3", 13)
        self.stage = label("", "#c3daf3", 14, True)
        for item in (self.section, self.hint, self.progress, self.stage):
            info.addWidget(item)
        info.addWidget(self.requirements)
        self.details = QStackedWidget()
        self.details.setStyleSheet("QStackedWidget {background:transparent;}")
        info.addWidget(self.details, 1)
        self.make_details()
        self.message = label("", AMBER)
        info.addWidget(self.message)
        commands = QHBoxLayout()
        self.action = button("Kalibrierung starten", self.act, True)
        self.cancel = button("Abbrechen", self.cancel_run)
        commands.addWidget(self.action, 1)
        commands.addWidget(self.cancel)
        info.addLayout(commands)
        self.toggle = button("Motorkorrektur ausschalten", self.toggle_model)
        info.addWidget(self.toggle)
        self.page(0)
        receiver.mag_received.connect(self.receive)
        receiver.text_received.connect(self.text_response)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)
        self.connection(False)

    def make_graphs(self):
        container = QWidget()
        layout = QVBoxLayout(container)
        layout.setContentsMargins(0, 0, 0, 0)
        self.lines = []
        for title, unit, names in [
            ("Feldstärke", "µT", ("Nur statisch", "Im Kursfilter")),
            ("Motoransteuerung", "%", ("Gehen", "Drehen")),
        ]:
            plot = Plot(background="#101820")
            plot.addLegend(offset=(8, 6))
            plot.setLabel("left", title, units=unit)
            plot.setLabel("bottom", "Zeit", units="s")
            plot.showGrid(x=True, y=True, alpha=0.16)
            if unit == "%":
                plot.setYRange(-105, 105)
            for name, color in zip(
                names, (AMBER, GREEN) if unit == "µT" else (BLUE, "#c49aff")
            ):
                self.lines.append(plot.plot(pen=pg.mkPen(color, width=2), name=name))
            if unit == "µT":
                self.preview_line = plot.plot(
                    pen=pg.mkPen(BLUE, width=2, style=Qt.PenStyle.DashLine)
                )
            layout.addWidget(plot)
        return container

    def make_details(self):
        cal, motor = QWidget(), QWidget()
        self.details.addWidget(cal)
        self.details.addWidget(motor)
        for tab in (cal, motor):
            tab.setStyleSheet("background:transparent;")
        stack = QVBoxLayout(cal)
        stack.setContentsMargins(0, 0, 0, 0)
        stack.addWidget(label("LAGEN  ·  JEWEILS KURZ HALTEN", DIM, 11, True))
        grid = QGridLayout()
        self.faces = []
        for i, name in enumerate(FACES):
            face = label(name)
            face.setAlignment(Qt.AlignmentFlag.AlignCenter)
            face.setMinimumHeight(32)
            grid.addWidget(face, i // 2, i % 2)
            self.faces.append(face)
        stack.addLayout(grid)
        self.octants = label("")
        stack.addWidget(self.octants)
        stack.addSpacing(6)
        stack.addWidget(label("STREUUNG DES FELDBETRAGS  ·  CV", DIM, 11, True))
        self.quality = label("—", GREEN, 20, True)
        self.quality_note = label("")
        stack.addWidget(self.quality)
        stack.addWidget(self.quality_note)
        stack.addStretch()
        motor_layout = QVBoxLayout(motor)
        motor_layout.setContentsMargins(0, 0, 0, 0)
        self.power = label("", BLUE, 15, True)
        self.effects = label("", "#dce8f1", 13)
        self.effects.setStyleSheet(
            "color:#dce8f1;font-family:Menlo,monospace;font-size:12px;"
        )
        self.motor_quality = label("", GREEN, 14, True)
        # A checkable button gives the entire row a visible, clickable target
        # on macOS, where the native dark checkbox indicator blends into the panel.
        self.armed = Button("Aufbau bestätigen · Proxi fixiert, Beine frei")
        self.armed.setCheckable(True)
        self.armed.setMinimumHeight(36)
        self.armed.setCursor(Qt.CursorShape.PointingHandCursor)
        self.armed.setStyleSheet(
            "QPushButton {color:#ffd38b;background:#332a1b;border:1px solid #e8ad51;"
            "border-radius:5px;font-weight:bold;font-size:13px;padding:5px;}"
            "QPushButton:hover {background:#564629;}"
            "QPushButton:checked {background:#163d34;color:#85f3cb;border-color:#51ddb2;}"
            "QPushButton:disabled {background:#192730;color:#9daeba;border-color:#435661;}"
        )
        self.armed.toggled.connect(self.refresh)
        self.automatic = button("Automatische Motorsteuerung", self.switch_drive)
        self.automatic.setCheckable(True)
        self.automatic.hide()
        motor_layout.addWidget(self.automatic)
        for item in (self.armed, self.power, self.effects, self.motor_quality):
            motor_layout.addWidget(item)
        motor_layout.addStretch()

    def resume_cloud(self):
        self.frozen = False
        self.cloud_points.clear()
        self.refresh()

    def visibility(self):
        self.cloud.raw_visible = self.raw_check.isChecked()
        self.cloud.fixed_visible = self.fixed_check.isChecked()
        self.cloud.update()

    def page(self, index):
        self.plots.setCurrentIndex(index)
        self.details.setCurrentIndex(index)
        self.caltab.setChecked(index == 0)
        self.motortab.setChecked(index == 1)
        for item in (self.raw_check, self.fixed_check, self.home_btn):
            item.setVisible(index == 0)
        self.toggle.setVisible(index == 1)
        self.refresh()

    def cancel_run(self):
        self.bench.finish()
        self.send("MCANCEL")

    def switch_drive(self):
        self.armed.setChecked(False)
        self.refresh()

    def hideEvent(self, event):
        self.bench.stop()
        super().hideEvent(event)

    def connection(self, online):
        self.bench.finish()
        self.can_drive = self.capability_asked = False
        self.automatic.setChecked(False)
        self.automatic.hide()
        self.online = online
        self.parked = False
        if self.polling and not self.polling.done():
            self.polling.cancel()
        self.polling = None
        self.last_rx = self.last_request = 0
        self.pending = None
        self.message.clear()
        if online:
            self.history.clear()
            self.cloud_points.clear()
            self.epoch = self.latest = self.params = self.model = None
            self.frozen = False
            self.armed.setChecked(False)
            for line in self.lines:
                line.clear()
            self.preview_line.clear()
        self.refresh()

    async def request_live(self):
        try:
            ok = await asyncio.wait_for(self.receiver.send_command("MAG?"), 1.8)
            if not ok and self.online:
                self.message.setText("Magnetdaten konnten nicht angefordert werden.")
        except asyncio.TimeoutError:
            self.message.setText("Antwort verzögert. Neue Abfrage läuft.")

    def showEvent(self, event):
        super().showEvent(event)
        self.last_request = 0
        self.refresh()

    def tick(self):
        now = time.monotonic()
        if self.demo and self.online:
            self.demo.motor_page = self.plots.currentIndex() == 1
            for _ in range(8):
                for packet in self.demo.advance():
                    self.receive(packet)
        if (
            self.online
            and (
                self.isVisible()
                or (self.latest and self.latest["state"] in (State.CAL, State.TRAIN))
            )
            and not self.demo
            and now - self.last_request >= 1.0
            and (self.polling is None or self.polling.done())
        ):
            self.last_request = now
            self.polling = asyncio.ensure_future(self.request_live())
            if not self.capability_asked and not self.receiver.probe:
                self.capability_asked = True
                asyncio.ensure_future(self.receiver.send_command("BENCH?"))
            if not self.parked and not self.demo and not self.receiver.probe:
                asyncio.ensure_future(self.receiver.send_command("HID?"))
        if self.pending and now - self.pending[1] > 3:
            self.pending = None
            self.message.setText("Keine Bestätigung. Zustand am Gerät prüfen.")
        if self.isVisible():
            self.refresh()

    def receive(self, packet):
        if not self.online:
            return
        if packet["kind"] != "sample":
            if packet["kind"] == "parameters":
                self.params = packet
            else:
                self.model = packet
            return
        s = packet
        self.last_rx = time.monotonic()
        if s["state"] == State.TRAIN and not s["flags"] & 64:
            self.bench.confirm()
        elif self.bench.confirmed:
            self.bench.finish()
        if self.message.source_text.startswith(
            ("Magnetdaten konnten", "Antwort verzögert")
        ):
            self.message.clear()
        if (
            self.latest
            and self.latest["state"] == State.TRAIN
            and packet["state"] != State.TRAIN
        ):
            self.armed.setChecked(False)
        if self.epoch != s["epoch"]:
            self.epoch = s["epoch"]
            self.history.clear()
            self.cloud_points.clear()
            self.frozen = False
        if self.pending:
            cmd, _, state = self.pending
            if state != s["state"] or (
                cmd in ("CAL", "CALSAFE", "MTRAIN")
                and s["state"] in (State.CAL, State.TRAIN)
            ):
                self.pending = None
                self.message.clear()
        was_calibrating = self.latest and self.latest["state"] == State.CAL
        self.latest = s
        if (s["flags"] & 64) or (self.history and self.history[-1]["ms"] == s["ms"]):
            return
        self.history.append(s)
        if not self.frozen:
            self.cloud_points.append(s)
        if was_calibrating and s["state"] in (State.SAVED, State.COVERAGE, State.SHAPE):
            self.frozen = True

    def text_response(self, text):
        if text == "BENCH:1" and self.online and not self.demo and not self.can_drive:
            self.can_drive = True
            if not self.armed.isChecked():
                self.automatic.setChecked(True)
            self.refresh()
        if text == "BENCH:BUSY" and self.bench.ident is not None:
            self.bench.finish()
            self.pending = None
            self.message.setText(
                "Start gesperrt. Xbox verbinden, alle Tasten und Sticks loslassen."
            )
            self.refresh()
        if text.startswith("HID:"):
            from .inputs import parse_status

            self.parked = parse_status(text) is not None
        if text in ("CAL:BUSY", "MAG:BUSY"):
            self.pending = None
            self.message.setText("Gerät belegt. Motoren und Verbindung prüfen.")

    def send(self, cmd):
        if not self.online or not self.latest or self.pending:
            return
        self.pending = (cmd, time.monotonic(), self.latest["state"])
        self.message.setText("Warte auf Bestätigung …")
        if self.demo:
            self.demo.command(cmd)
        else:
            asyncio.ensure_future(self._send(cmd))
        self.refresh()

    async def _send(self, cmd):
        if not await self.receiver.send_command(cmd):
            self.bench.finish()
            self.pending = None
            self.message.setText("Befehl konnte nicht gesendet werden.")

    def act(self):
        if self.plots.currentIndex() == 0:
            self.send(
                "CALSAFE"
                if self.parked and self.latest and self.latest["flags"] & 32
                else "CAL"
            )
        elif self.latest["state"] == State.READY:
            self.send("MAPPLY")
        elif self.can_drive and self.automatic.isChecked():
            if (
                not self.armed.isChecked()
                or not self.action.isEnabled()
                or not self.isVisible()
            ):
                return
            ident = 1 + secrets.randbelow(9999)
            self.bench.start(ident)
            self.send(f"BENCH:M:{ident:04d}")
        else:
            self.send("MTRAIN")

    def toggle_model(self):
        self.send("MOFF" if self.latest["flags"] & 4 else "MON")

    def save(self):
        if not self.history:
            return
        ROOT.mkdir(parents=True, exist_ok=True)
        name = (
            ("demo" if self.demo or getattr(self.receiver, "virtual", False) else "mag")
            + "-"
            + datetime.now().strftime("%Y%m%d-%H%M%S-%f")
            + ".csv"
        )
        path = ROOT / name
        with path.open("x", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(CSV_HEADER)
            writer.writerows(export_rows(self.history, self.params))
        path.with_suffix(".json").write_text(
            json.dumps(
                {
                    "simulation": self.demo is not None
                    or getattr(self.receiver, "virtual", False),
                    "parameters": self.params,
                    "motor": self.model,
                    "latest": self.latest,
                    "units": "µT",
                },
                indent=2,
                ensure_ascii=False,
            ),
            encoding="utf-8",
        )
        self.message.setText(Message("Gespeichert · {}", name))
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(ROOT)))

    def refresh(self):
        s = self.latest
        motor = self.plots.currentIndex() == 1
        self.export.setEnabled(bool(self.history))
        self.resume_btn.setVisible(self.frozen and not motor)
        good = (
            self.online
            and s
            and not s["flags"] & 64
            and time.monotonic() - self.last_rx < 1.5
        )
        # A transient disable cancels Qt's mouse grab between press and release.
        # Apply the final state exactly once, including while polling at 10 Hz.
        self.requirements.setVisible(motor)
        if not good:
            self.action.setEnabled(False)
            self.armed.setEnabled(False)
            self.toggle.setEnabled(False)
            self.status.setStyleSheet("color:#ffc46c;font-size:14px;")
            self.action.setText(
                "Motorfeld vermessen" if motor else "Kalibrierung starten"
            )
            self.requirements.setText(
                "Kompassprofil, Gamepad und Stillstand noch nicht bestätigt."
            )
            self.status.setText(
                "Keine Verbindung" if not self.online else "Keine aktuellen Magnetdaten"
            )
            self.section.setText(
                "Motorstörung kompensieren" if motor else "Kompass kalibrieren"
            )
            self.hint.setText(
                "Die Freigabe erfordert aktuelle Magnetdaten. Die App fragt automatisch erneut an."
                if self.online
                else "Proxi ohne gedrückte Taste einschalten und Verbindung abwarten."
            )
            self.stage.setText("Warte auf Messwerte …")
            self.progress.setValue(0)
            self.cancel.setEnabled(
                bool(s and self.online and s["state"] in (State.TRAIN, State.CAL))
            )
            return
        flags = s["flags"]
        state = s["state"]
        busy = state in (State.CAL, State.TRAIN)
        candidate = state == State.READY
        free = not self.pending and not busy and not candidate
        self.status.setStyleSheet(
            "font-size:14px;font-weight:bold;color:"
            + ("#55e2ad" if flags & 1 else "#ffc46c")
            + ";"
        )
        self.status.setText(
            Message(
                "{}{}{}",
                "Simulation   ·   " if self.demo else "",
                "Kalibriert" if flags & 1 else "Unkalibriert",
                "   ·   Motorkorrektur aktiv"
                if flags & 4
                else "   ·   Motorkorrektur aus",
            )
        )
        self.cancel.setText("Verwerfen" if candidate else "Abbrechen")
        self.cancel.setEnabled((busy or candidate) and not self.pending)
        self.caltab.setEnabled(not (state == State.TRAIN or candidate))
        self.motortab.setEnabled(state != State.CAL)
        if (state == State.TRAIN or candidate) and not motor:
            self.page(1)
            return
        if state == State.CAL and motor:
            self.page(0)
            return
        cfg = (
            self.params if self.params and self.params["epoch"] == s["epoch"] else None
        )
        valid = cfg and cfg["flags"] & 1
        for i, cells in enumerate(self.axes):
            values = (
                f"{s['raw'][i]:+.1f}",
                f"{s['corrected'][i]:+.1f}" if flags & 1 else "—",
                f"{cfg['offsets'][i]:+.1f}" if valid else "—",
                f"{cfg['scales'][i]:.3f}" if valid else "—",
            )
            for cell, val in zip(cells, values):
                cell.setText(val)
        if motor:
            self.show_motor(s, cfg, free)
        else:
            self.toggle.setEnabled(False)
            self.show_cal(s, cfg, free)

    def show_cal(self, s, cfg, free):
        flags = s["flags"]
        self.section.setText("Kompass kalibrieren")
        self.hint.setText(
            "Über den Knopf unten starten. Alternativ B am micro:bit 3 s halten. Proxi langsam um alle drei Achsen drehen. "
            "Jede Seite kurz nach oben halten, auch die Zwischenlagen durchlaufen. "
            "Bei Erfolg wird die bisherige Motorkorrektur gelöscht."
        )
        if self.demo:
            self.hint.setText(
                "Simulation mit künstlichen Felddaten und dem echten C-Filter. 600 Messungen im vierfachen Zeitraffer. Nach der Kalibrierung lässt sich das Motorfeld vermessen."
            )
        with_pad = bool(self.parked and flags & 32)
        self.action.setText(
            "Antrieb sperren und kalibrieren" if with_pad else "Kalibrierung starten"
        )
        self.action.setEnabled(bool(free and (flags & 16 or with_pad)))
        active = s["state"] == State.CAL
        mask = s["mask"]
        self.progress.setRange(0, 600)
        self.progress.setValue(
            min(600, s["progress"]) if active else (600 if flags & 1 else 0)
        )
        self.stage.setText(
            Message(
                "{}/600  ·  {}/6 Lagen  ·  ca. {} s",
                s["progress"],
                mask.bit_count(),
                (600 - s["progress"] + 19) // 20,
            )
            if active
            else (
                STATES[s["state"]]
                if flags & 16 or with_pad or s["state"] != State.IDLE
                else "Mit Xbox am micro:bit B für 3 s halten."
            )
        )
        for i, face in enumerate(self.faces):
            ok = mask & (1 << i)
            face.setText(Message("{}{}", "✓  " if ok else "○  ", FACES[i]))
            face.setStyleSheet(
                "padding:4px;border-radius:5px; font-size:12px;"
                + (
                    "background:#173e35;color:#72f5bf;"
                    if ok
                    else "background:#22303d;color:#adbecf;"
                )
            )
        pts = list(self.cloud_points)
        self.cloud.raw = np.array([p["raw"] for p in pts]).reshape(-1, 3)
        if cfg and cfg["flags"] & 1 and self.frozen and s["state"] == State.SAVED:
            self.cloud.fixed = (self.cloud.raw - np.array(cfg["offsets"])) * np.array(
                cfg["scales"]
            )
        else:
            self.cloud.fixed = np.array(
                [p["corrected"] for p in pts if p["flags"] & 1]
            ).reshape(-1, 3)
        if len(pts) >= 24 and (active or self.frozen):
            lo, hi = np.percentile(self.cloud.raw, [0.5, 99.5], axis=0)
            octants = (self.cloud.raw > (lo + hi) * 0.5) @ np.array([1, 2, 4])
            visited = np.count_nonzero(np.bincount(octants, minlength=8) >= 3)
            self.octants.setText(
                Message("Magnetfeld · {}/8 Sektoren im Diagramm", visited)
            )
        else:
            self.octants.setText("Auch die Zwischenlagen langsam durchlaufen.")
        self.cloud.update()
        if cfg and cfg["flags"] & 1 and cfg["before"] is not None:
            self.quality.setText(f"{cfg['before']:.1f} %  →  {cfg['after']:.1f} %")
            note = "Gespeicherte Kalibrierung. Kleinere Streuung bedeutet einen gleichmäßigeren Feldbetrag."
        else:
            self.quality.setText("—")
            note = "Die Firmware berechnet die Streuung vor und nach der Anpassung aus allen 600 Werten."
        self.quality_note.setText(note)

    def show_motor(self, s, cfg, free):
        flags, state = s["flags"], s["state"]
        candidate = state == State.READY
        model = self.model if self.model and self.model["epoch"] == s["epoch"] else None
        self.section.setText("Motorstörung kompensieren")
        auto = self.can_drive and self.automatic.isChecked()
        self.automatic.setVisible(
            self.can_drive and not (candidate or state == State.TRAIN)
        )
        self.automatic.setEnabled(free)
        self.automatic.setText(
            "Automatik · Motoren laufen selbst" if auto else "Manuell · Xbox steuert"
        )
        self.armed.setVisible(not (candidate or state == State.TRAIN))
        self.armed.setText(
            "✓  Aufbau bestätigt · Zum Ändern klicken"
            if self.armed.isChecked()
            else "Aufbau bestätigen · Proxi fixiert, Beine frei"
        )
        self.requirements.setVisible(not (candidate or state == State.TRAIN))
        self.requirements.setText(
            joined(
                "\n",
                [
                    Message("{}{}", "✓  " if yes else "○  ", label)
                    for yes, label in [
                        (flags & 1, "Gültiges Kompassprofil"),
                        (flags & 32, "Gamepad freigegeben und Motoren aus"),
                    ]
                ],
            )
        )

        self.hint.setText(
            "Gehäuse verdrehsicher aufbocken, Beine frei lassen. Mit dem Gamepad steuern. "
            "Loslassen stoppt den Antrieb. Abbrechen beendet nur die Messung."
        )
        if auto:
            self.hint.setText(
                "Gehäuse fest aufbocken, Beine frei. Alle vier Richtungen laufen automatisch. Xbox ruhen lassen. Abbrechen oder B am Gerät stoppt."
            )
        if self.demo:
            self.hint.setText(
                "Simulation · Das Gamepad und beide Motoren werden nachgebildet. Erst lernen, dann mit anderen Tastgraden prüfen und den Vorschlag übernehmen."
            )
            self.armed.setText(
                "✓  Prüfstand freigegeben"
                if self.armed.isChecked()
                else "Simulierten Prüfstand freigeben"
            )
        self.progress.setRange(0, 17 * WINDOW)
        self.progress.setValue(
            s["progress"]
            if state in (State.TRAIN, State.REJECTED)
            else (17 * WINDOW if candidate or state == State.APPLIED else 0)
        )
        if state == State.TRAIN:
            stage = instruction(s["progress"], s.get("retry", 0))
            if auto:
                if s.get("retry"):
                    stage = "Automatische Nachmessung · Aufbau ruhig halten"
                else:
                    idx = s["progress"] // WINDOW
                    action = DIRECTIONS[(idx // 2) % 4] if idx % 2 else "Ruhefeld"
                    stage = Message("Automatik · {}/17 · {}", idx + 1, action)
        elif state == State.REJECTED:
            stage = rejection_reason(model)
        elif not flags & 1:
            stage = "Kompassprofil fehlt. Unter Kalibrierung beginnen oder B am Gerät 3 s halten."
        elif candidate:
            stage = (
                "Gegenprobe bestanden. Stillstand zum Übernehmen."
                if not flags & 128
                else STATES[state]
            )
        elif not flags & 32 and state in (State.IDLE, State.SAVED, State.BUSY):
            stage = (
                "Sticks und Trigger loslassen. Beide Motoren müssen stillstehen."
                if s["walk"] or s["turn"]
                else "Xbox verbinden. Sticks und Trigger loslassen, Xbox-A kurz antippen."
            )
        else:
            stage = STATES[state]
        if state in (State.IDLE, State.SAVED) and flags & 1 and flags & 32:
            stage = (
                "Bereit zur Messung."
                if self.armed.isChecked()
                else "Vor dem Start den Aufbau bestätigen."
            )
        if candidate:
            stage = Message(
                "{}\n{}", stage, "Blau gestrichelt · Vorschau der Korrektur"
            )
        self.stage.setText(stage)
        self.power.setText(
            Message(
                "Gehen {} %    Drehen {} %",
                format(s["walk"], "+d"),
                format(s["turn"], "+d"),
            )
        )
        self.armed.setEnabled(not (candidate or state == State.TRAIN))
        self.action.setText(
            "Speichern und aktivieren"
            if candidate
            else "Messung läuft"
            if state == State.TRAIN
            else "Automatik starten · Motoren"
            if auto
            else "Motorfeld vermessen"
        )
        if candidate:
            self.action.setEnabled(
                bool(flags & 128 and not self.pending and model and model["mode"] == 2)
            )
        else:
            self.action.setEnabled(
                bool(free and self.armed.isChecked() and flags & 1 and flags & 32)
            )
        self.toggle.setEnabled(bool(free and flags & 128 and flags & 2))
        self.toggle.setText(
            "Motorkorrektur ausschalten"
            if flags & 4
            else "Gespeichertes Profil aktivieren"
        )
        if model and model["mode"]:
            kind = {1: "Gespeichert", 2: "Vorschlag", 3: "Abgelehnt"}[model["mode"]]
            lines = [
                Message("{} · µT bei 100 % PWM", kind),
                "             X      Y      Z",
            ]
            for name, effect in zip(DIRECTIONS, model["effects"]):
                values = (
                    "".join(f"{n:+7.1f}" for n in effect)
                    if any(effect)
                    else "  ohne Korrektur"
                )
                lines.append(Message("{:<9}{}", name, values))
            self.effects.setText(joined("\n", lines))
            count = sum(any(effect) for effect in model["effects"])
            self.motor_quality.setText(
                Message(
                    "Prüffehler   {} → {} µT   ·   {}/4 Richtungen",
                    format(model["before"], ".2f"),
                    format(model["after"], ".2f"),
                    count,
                )
            )
        else:
            self.effects.setText(
                "Noch kein Motorprofil.\nDie Gegenprobe prüft alle vier Richtungen."
            )
            self.motor_quality.setText(
                "Ziel · 20 % weniger Gesamtfehler, je Richtung höchstens 0,30 µT schlechter."
            )
        pts = list(self.history)[-300:]
        if not pts:
            return
        t = np.array([-((pts[-1]["ms"] - p["ms"]) & 0xFFFFFFFF) / 1000 for p in pts])
        raw = np.array([p["raw"] for p in pts])
        if cfg and flags & 1:
            raw = (raw - np.array(cfg["offsets"])) * np.array(cfg["scales"])
        series = (
            np.linalg.norm(raw, axis=1),
            np.linalg.norm([p["corrected"] for p in pts], axis=1),
            [p["walk"] for p in pts],
            [p["turn"] for p in pts],
        )
        for line, data in zip(self.lines, series):
            line.setData(t, data)
        if candidate and model and model["mode"] == 2 and cfg:
            walk, turn = np.array(series[2:]) / 100
            weight = np.stack(
                (
                    walk.clip(min=0),
                    (-walk).clip(min=0),
                    turn.clip(min=0),
                    (-turn).clip(min=0),
                ),
                axis=1,
            )
            change = weight @ np.array(model["effects"])
            change[np.linalg.norm(change, axis=1) > 20] = 0
            preview = raw - change * np.array(cfg["scales"])
            self.preview_line.setData(t, np.linalg.norm(preview, axis=1))
        else:
            self.preview_line.clear()
