"""Offline test controls. Commands are accepted only by the local simulator."""

import math
from collections import deque

from display_text import Message, Reading
from PyQt6.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt6.QtGui import QColor, QPainter, QPen, QPolygonF
from PyQt6.QtWidgets import QFrame, QHBoxLayout, QVBoxLayout, QWidget
from virtual_proxi import FAULTS, SCENES, Robot

from ..i18n import Button, Combo, Label, refresh, tooltip, tr


class VirtualPanel(QFrame):
    def __init__(self, window, executable):
        super().__init__(window)
        self.window = window
        self.rx = window.ble_receiver
        self.binary = executable
        self.bot = None
        self.rx.virtual = True
        self.field = TestField()
        window.tab_widget.insertTab(2, self.field, "Testfeld")
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.setInterval(50)
        self.elapsed = 0
        self.setObjectName("sim")
        self.setStyleSheet("""
        QFrame#sim{background:#11232c;border:1px solid #234450;border-radius:10px;}
        QLabel{background:transparent;color:#9be8dc;font-size:12px;}
        QComboBox,QPushButton{background:#1c3542;color:#deeff6;font-size:12px;border:0;border-radius:6px;padding:5px 8px;} QPushButton:disabled{background:#172a34;color:#748e9e;}
        QPushButton:hover{background:#306777;} QPushButton:checked{background:#86531e;}
        QPushButton#go{background:#5ce2bc;color:#10252c;font-weight:bold;}
        QPushButton#halt{background:#713442;color:#ffe1e7;font-weight:bold;}
        """)
        wrap = QVBoxLayout(self)
        wrap.setContentsMargins(11, 8, 11, 8)
        wrap.setSpacing(8)
        row = QHBoxLayout()
        wrap.addLayout(row)
        row.setSpacing(8)
        row.addWidget(Label("Szene"))

        def select(options, index=0):
            widget = Combo()
            widget.addItems(options)
            widget.setCurrentIndex(index)
            widget.setSizeAdjustPolicy(
                Combo.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
            )
            widget.setMinimumContentsLength(2)
            row.addWidget(widget)
            return widget

        def button(text, callback, key=""):
            b = Button(text)
            b.setObjectName(key)
            b.clicked.connect(callback)
            row.addWidget(b)
            return b

        self.scene = select(SCENES, 2)
        self.scene.setMinimumWidth(148)
        tooltip(self.scene, "Die Auswahl setzt nur den virtuellen Roboter zurück.")
        row.addSpacing(6)
        self.go = button("Erkunden", lambda: self.start(False), "go")
        self.scan = button("Rundscan", lambda: self.start(True))
        self.stop = button("Stopp", self.halt, "halt")
        row.addStretch()
        self.pause = button("Pause", self.paused)
        self.pause.setCheckable(True)
        self.speed = select(["1×", "2×", "4×", "8×"], 2)
        self.speed.setMinimumWidth(50)
        self.clock = Label("0,0 s")
        self.clock.setMinimumWidth(44)
        row.addWidget(self.clock)
        self.options = button("Testoptionen", self.toggle_options)
        self.options.setCheckable(True)
        self.extras = QWidget()
        wrap.addWidget(self.extras)
        row = QHBoxLayout(self.extras)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(Label("Störung"))
        self.fault = select((*FAULTS, "Controller getrennt", "Telemetrie getrennt"))
        self.fault.setMinimumWidth(224)
        row.addStretch()
        self.single = button("+ 50 ms", lambda: self.advance(50))
        self.single.setEnabled(False)
        self.reset_button = button("Simulation zurücksetzen", self.reset)
        self.extras.hide()
        self.fault.currentIndexChanged.connect(self.inject)
        self.scene.currentIndexChanged.connect(self.reset)
        window.workspace.insertWidget(1, self)
        window.rail.add_virtual(self.field)
        window.tab_widget.setCurrentWidget(window.radar)
        window.logger.virtual = True
        self.reset()
        refresh(self)

    def toggle_options(self, checked):
        self.extras.setVisible(checked)

    def reset(self):
        self.close_robot()
        self.fault.setCurrentIndex(0)
        if self.window.radar.replay:
            self.window.radar.return_live()
        self.bot = Robot(self.binary)
        self.bot.command(f"world {self.scene.currentIndex()}")
        self.field.reset(self.bot.map)
        self.bot.attach()
        self.bot.step(900)
        self.rx.reset_stream()
        self.rx.client = self.bot
        self.bot.notify = self.rx._handle_notification
        self.rx.connection_changed.emit(True, "Virtueller Proxi")
        self.window.conn_label.setText("Simulation · ohne Funk")
        self.window.radar.virtual = True
        self.elapsed = 0
        self.pause.setChecked(False)
        self.paused(False)
        self.advance(100)

    def close_robot(self):
        self.timer.stop()
        if self.bot:
            self.rx.client = None
            self.rx.connection_changed.emit(False, "")
            self.bot.close()
            self.bot = None

    def inject(self, index):
        self.options.setText("Störung aktiv" if index else "Testoptionen")
        if not self.bot:
            return
        self.bot.command(f"fault {index if index < len(FAULTS) else 0}")
        if index == len(FAULTS):
            self.bot.command("pad 0")
        elif not self.bot.state["connected"]:
            self.bot.attach()
        online = index != len(FAULTS) + 1
        if self.bot.is_connected != online:
            self.bot.command(f"link {int(online)}")
            self.bot.is_connected = online
            self.rx.reset_stream()
            self.rx.connection_changed.emit(online, "Virtueller Proxi")
            self.window.conn_label.setText(
                "Simulation · ohne Funk"
                if online
                else "Simulation · Telemetrie getrennt"
            )
            if online:
                self.bot.nus("RADAR?")
        self.advance(0)

    def start(self, survey):
        if self.window.radar.replay:
            self.window.radar.return_live()
        self.bot.start(survey)
        self.pause.setChecked(False)
        self.paused(False)
        self.advance(50)

    def halt(self):
        self.bot.stop()
        self.advance(50)

    def paused(self, checked):
        self.rx.paused = checked
        self.single.setEnabled(checked)
        self.pause.setText("Weiter" if checked else "Pause")
        self.timer.stop() if checked else self.timer.start()

    def tick(self):
        self.advance(50 * (1 << self.speed.currentIndex()))

    def advance(self, ms):
        if not self.bot:
            return
        if self.bot.is_connected and (
            self.elapsed // 1000 != (self.elapsed + ms) // 1000 or not self.elapsed
        ):
            self.bot.nus("RADAR?")
        self.bot.step(ms)
        self.elapsed += ms
        s = self.bot.state
        can_start = s["connected"] and s["nav"] in (0, 8, 9)
        self.go.setEnabled(can_start)
        self.scan.setEnabled(can_start)
        self.field.track(s)
        self.clock.setText(Reading(f"{self.elapsed / 1000:.1f} s"))
        self.window.statusbar.showMessage(
            Message(
                "Modell · Position {} / {} cm    ·    Winkel {}°    ·    PWM Gehen {} %   Drehen {} %    ·    Kontakte {}",
                format(s["x"] / 10, ".1f"),
                format(s["y"] / 10, ".1f"),
                format(s["angle"], "+.1f"),
                s["walk"],
                s["turn"],
                s["collisions"],
            )
        )


class TestField(QWidget):
    """The firmware never receives these model coordinates."""

    def reset(self, geometry):
        self.map = geometry
        self.pose = None
        self.path = deque(maxlen=4000)
        self.update()

    def track(self, state):
        self.pose = state
        p = (state["x"], state["y"])
        if not self.path or math.dist(p, self.path[-1]) >= 2:
            self.path.append(p)
        self.update()

    def paintEvent(self, event):
        s = self.pose
        if not s:
            return
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor("#0d1721"))
        w, h = self.width(), self.height()
        side = 280
        cx = (w - side) / 2
        scale = min((w - side - 56) / 1200, (h - 70) / 1200)
        # Keep the start and the robot on screen while walking.
        scale = min(
            scale, (h - 75) / (abs(s["x"]) + 480), (w - side - 56) / (abs(s["y"]) + 480)
        )
        if self.map["wall"]:
            scale = min(scale, (h - 75) / float(self.map["wall"] + 380))
        cy = h / 2 + max(
            -h / 2 + 215 * scale + 34, min(h / 2 - 215 * scale - 34, s["x"] * scale / 2)
        )
        if self.map["wall"]:
            cy = max(cy, self.map["wall"] * scale + 50)
        cx -= max(
            -cx + 220 * scale + 24, min(cx - 220 * scale - 24, -s["y"] * scale / 2)
        )

        def xy(x, y):
            return QPointF(cx - y * scale, cy - x * scale)

        def label(x, y, t, size=13, color="#adc2d0", bold=False):
            f = p.font()
            f.setPixelSize(size)
            f.setBold(bold)
            p.setFont(f)
            p.setPen(QColor(color))
            p.drawText(int(x), int(y), tr(self, t))

        p.save()
        p.setClipRect(QRectF(0, 0, w - side, h))
        p.setPen(QPen(QColor("#1c3342"), 1))
        interval = 100 if scale > 0.13 else 500
        for vertical, axis, limit in ((True, cx, w - side), (False, cy, h)):
            step = interval * scale
            for i in range(-int(axis / step), int((limit - axis) / step) + 1):
                u = axis + i * step
                if not vertical:
                    p.drawLine(QPointF(0, u), QPointF(w - side, u))
                else:
                    p.drawLine(QPointF(u, 0), QPointF(u, h))
        p.setPen(QPen(QColor("#ff968d"), 1.7))
        p.setBrush(QColor("#59343a"))
        for x, y in self.map["posts"]:
            p.drawEllipse(xy(x, y), 56 * scale, 56 * scale)
        if self.map["wall"]:
            top = xy(self.map["wall"], 0).y()
            p.drawRect(QRectF(0, top - 14, w - side, 14))
        p.setPen(QPen(QColor("#61e6ba"), 3))
        if len(self.path) > 1:
            p.drawPolyline(QPolygonF([xy(x, y) for x, y in self.path]))
        p.setBrush(QColor("#61e6ba"))
        p.drawEllipse(xy(0, 0), 3, 3)
        p.translate(xy(s["x"], s["y"]))
        p.rotate(-s["angle"])
        p.setPen(QPen(QColor("#69c8ff"), 1.2, Qt.PenStyle.DashLine))
        for angle, mm in zip((3, -3), s["fast"]):
            if not s["valid"][0]:
                break
            p.save()
            p.rotate(-angle)
            p.drawLine(QPointF(), QPointF(0, -mm * scale))
            p.drawEllipse(QPointF(0, -mm * scale), 3, 3)
            p.restore()
        p.setPen(QPen(QColor("#ffba74" if s["collisions"] else "#69c8ff"), 2))
        p.setBrush(QColor("#154564"))
        r = max(9.0, 80 * scale)
        p.drawEllipse(QPointF(), r, r)
        p.setBrush(QColor("#86d7ff"))
        p.drawPolygon(
            QPolygonF(
                [
                    QPointF(0, -0.8 * r),
                    QPointF(-0.5 * r, 0.5 * r),
                    QPointF(0, 0.27 * r),
                    QPointF(0.5 * r, 0.5 * r),
                ]
            )
        )
        p.restore()
        label(18, 26, Message("Raster {} cm    ·    Start nach oben", interval // 10))
        x = w - side
        p.fillRect(QRectF(x, 0, side, h), QColor("#142432"))
        x += 19
        label(x, 39, "Virtuelles Testfeld", 20, "#edf6ff", True)
        label(x, 64, "Modellwerte zur Gegenprobe")
        for i, (name, value) in enumerate(
            (
                ("Position X / Y", f"{s['x'] / 10:.1f} / {s['y'] / 10:.1f} cm"),
                ("Winkel im Modell", f"{s['angle']:+.1f}°"),
                ("Kompass", f"{s['heading']:.1f}°" if s["valid"][1] else "Ausgefallen"),
                ("Kontakte", str(s["collisions"])),
            )
        ):
            label(x, 101 + 50 * i, name)
            label(
                x,
                123 + 50 * i,
                value,
                17,
                "#ff9086" if i == 3 and s["collisions"] else "#edf6ff",
                True,
            )
        for i, (name, color) in enumerate(
            (
                ("Hindernis im Modell", "#ff968d"),
                ("Weg seit dem Start", "#61e6ba"),
                ("IR links und rechts", "#69c8ff"),
            )
        ):
            p.fillRect(QRectF(x, h - 134 + i * 23, 14, 4), QColor(color))
            label(x + 23, h - 128 + i * 23, name)
        label(x, h - 45, "Die Firmware kennt nur die")
        label(x, h - 25, "simulierten Sensorwerte.")
        p.end()
