"""Preview on the Mac or send one bounded sound event to the robot."""

import asyncio
import tempfile
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from display_text import Message
from proxi_sounds import EVENTS, notes, write
from .preview_audio import PreviewAudio
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtWidgets import QGridLayout, QHBoxLayout, QSlider, QSizePolicy, QVBoxLayout, QWidget

from ..i18n import Plot
from ..theme import Card
from .magnetometer import AMBER, GREEN, button, label


class SoundsWidget(QWidget):
    def __init__(self, rx):
        super().__init__()
        self.rx = rx
        self.online = False
        self.event = 7
        self.supported = False
        self.player = PreviewAudio(self)
        self.player.errorOccurred.connect(
            lambda *_: self.info.setText(
                "Keine lokale Audiowiedergabe möglich."
            )
        )
        self.work = None
        self.player.finished.connect(self.finished)
        self.rx.text_received.connect(self.response)
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(14)
        self.info = label(
            "Lokale Vorschau ohne Funk. Der Lautsprecher am Roboter klingt anders."
        )
        root.addWidget(self.info)
        content = QHBoxLayout()
        root.addLayout(content, 1)
        library = Card("Klänge", "sound")
        grid = QGridLayout()
        grid.setSpacing(9)
        library.body.addLayout(grid,1)
        content.addWidget(library, 2)
        self.buttons = {}
        for i, (event, (name, control)) in enumerate(EVENTS.items()):
            b = button(
                Message("{}\n{}", name.replace("&", "&&"), control),
                lambda _, v=event: self.select(v),
            )
            b.setCheckable(True)
            b.setMinimumHeight(52)
            b.setSizePolicy(b.sizePolicy().horizontalPolicy(), QSizePolicy.Policy.Expanding)
            grid.addWidget(b, i // 2, i % 2)
            self.buttons[event] = b
        stop = button("Stopp", self.stop)
        stop.setStyleSheet("QPushButton{background:#462832;color:#ffb5b8;border-color:#723f4b;}")
        grid.addWidget(stop, 5, 1)
        editor = Card("", "wave")
        self.title = editor.title
        content.setSpacing(14)
        content.addWidget(editor, 3)
        right = editor.body
        self.graph = Plot(background="#121e29")
        self.graph.setLabel("left", "Tonhöhe", units="Hz")
        self.graph.setLabel("bottom", "Zeit", units="ms")
        self.graph.showGrid(x=True, y=True, alpha=0.16)
        self.graph.setYRange(0, 2800)
        self.line = self.graph.plot(pen=pg.mkPen(GREEN, width=2))
        right.addWidget(self.graph, 1)
        self.level = label("Pegel · 100 %", AMBER, 15, True)
        right.addWidget(self.level)
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, 100)
        self.slider.setValue(100)
        self.slider.setStyleSheet(
            "QSlider::groove:horizontal{background:#334458;height:6px;}"
            "QSlider::handle:horizontal{background:#55e2ad;width:16px;margin:-5px 0;border-radius:8px;}"
        )
        self.slider.valueChanged.connect(self.level_changed)
        right.addWidget(self.slider)
        actions = QHBoxLayout()
        self.local = button("Am Mac anhören", self.preview)
        self.apply = button(
            "Pegel übernehmen", lambda: self.send(f"VOL={self.slider.value()}")
        )
        self.play = button("Auf Proxi spielen", self.play_robot, True)
        for b in (self.local, self.apply, self.play):
            actions.addWidget(b)
        right.addLayout(actions)
        right.addWidget(
            label(
                "Pegel übernehmen ändert alle Klänge bis zum Neustart. 0 % schaltet auch Warnsignale stumm. "
                "Die Vorschau am Mac verwendet den Regler direkt."
            )
        )
        self.synced = None
        self.pending = None
        self.after_volume = None
        self.reply = QTimer(self)
        self.reply.setSingleShot(True)
        self.reply.timeout.connect(self.timeout)
        self.connected(False)

    def connected(self, enabled):
        self.online = enabled
        self.after_volume = None
        self.pending = None
        self.reply.stop()
        self.supported = False
        self.synced = None
        self.level_changed()
        if self.isVisible() and enabled:
            self.send("VOL?")
        elif not enabled:
            self.info.setText(
                "Lokale Vorschau ohne Funk. Der Lautsprecher am Roboter klingt anders."
            )

    def showEvent(self, event):
        super().showEvent(event)
        self.select(self.event)
        if self.online:
            self.send("VOL?")

    def select(self, event):
        self.event = event
        self.level_changed()
        for key, b in self.buttons.items():
            b.setChecked(event == key)
        try:
            values = notes(event)
            freq = values[:, 0].copy()
            freq[freq == 0] = np.nan
            self.line.setData(np.arange(len(freq)) * 5, freq, connect="finite")
            self.graph.setXRange(0, len(freq) * 5)
            self.title.setText(
                Message("{}   ·   {} ms", EVENTS[event][0], len(freq) * 5)
            )
        except Exception as exc:
            self.info.setText(Message("Vorschau nicht verfügbar · {}", exc))

    def level_changed(self):
        value = self.slider.value()
        unit = f"   ·   Proxi {self.synced} %" if self.synced is not None else ""
        self.level.setText(Message("Pegel {} %{}", value, unit))
        ready = self.online and self.supported and self.pending is None
        self.apply.setEnabled(ready and value != self.synced)
        self.play.setEnabled(ready and value > 0)
        self.play.setText(
            Message("{} % übernehmen && spielen", value)
            if self.supported and value and value != self.synced
            else "Auf Proxi spielen"
        )
        if self.supported and not self.pending:
            if value == 0 and self.synced:
                self.info.setText("0 % ist stumm. Zum Spielen den Pegel erhöhen.")
            elif value != self.synced:
                self.info.setText(
                    "Der neue Pegel gilt nach dem Klick für alle Klänge bis zum Neustart."
                )
            elif not value:
                self.info.setText("Proxi ist stumm. Pegel erhöhen und übernehmen.")
            else:
                self.info.setText("Bereit zur Hörprobe. Beide Motoren stillhalten.")

    def play_robot(self):
        if not self.online or self.pending or self.slider.value() == 0:
            return
        if self.slider.value() != self.synced:
            self.after_volume = (self.slider.value(), self.event)
            self.send(f"VOL={self.slider.value()}")
        else:
            self.send(f"SFX:{self.event}")

    def timeout(self):
        self.after_volume = None
        self.pending = None
        self.level_changed()
        self.info.setText(
            "Keine Antwort vom Proxi. Verbindung prüfen und erneut versuchen."
        )
        if self.online and self.isVisible() and not self.supported:
            self.send("VOL?")

    def response(self, text):
        if not text.startswith(("VOL:", "SFX:")):
            return
        if self.pending and not text.startswith(self.pending[:3] + ":"):
            return
        previous = self.pending
        queued, self.after_volume = self.after_volume, None
        self.pending = None
        self.reply.stop()
        if text.startswith("VOL:") and text[4:].isdigit() and 0 <= int(text[4:]) <= 100:
            self.synced = int(text[4:])
            self.supported = True
            if queued is None or self.slider.value() == queued[0]:
                self.slider.setValue(self.synced)
            self.level_changed()
            if (
                queued
                and self.isVisible()
                and self.online
                and self.synced == queued[0]
                and self.slider.value() == self.synced
                and self.event == queued[1]
            ):
                self.send(f"SFX:{self.event}")
            return
        self.level_changed()
        self.info.setText(
            {
                "SFX:OK": "Wiedergabe gestoppt."
                if previous == "SFX:0"
                else "Proxi hat den Klang angenommen.",
                "SFX:MOTION": "Motoren stillsetzen und Automatik beenden.",
                "SFX:MUTED": "Proxi ist stumm. Pegel erhöhen und übernehmen.",
                "SFX:BUSY": "Messung oder Kopplung aktiv. Bei älterer Firmware die Xbox trennen.",
                "SFX:DEVICE": "Lautsprecher am Proxi nicht verfügbar.",
                "SFX:INVALID": "Unbekannter Klang.",
                "VOL:ERR": "Der Proxi hat den Pegel abgelehnt.",
            }.get(text, "Antwort des Proxi prüfen.")
        )

    async def write_command(self, text):
        if not await self.rx.send_command(text) and self.pending == text:
            self.reply.stop()
            self.after_volume = None
            self.pending = None
            self.level_changed()
            self.info.setText("BLE-Schreibfehler. Bitte erneut versuchen.")

    def send(self, text):
        if not self.online or (self.pending and text != "SFX:0"):
            return
        self.pending = text
        self.reply.start(2500)
        self.level_changed()
        self.info.setText("Warte auf Proxi …")
        asyncio.ensure_future(self.write_command(text))

    def stop(self):
        self.after_volume = None
        if self.player.active():
            self.player.release()
        if self.supported:
            self.send("SFX:0")

    def cleanup(self):
        self.after_volume = None
        self.reply.stop()
        if self.player.active():
            self.player.release()
        if self.work is not None:
            self.work.cleanup()
            self.work = None

    def finished(self, *args):
        self.local.setEnabled(True)

    def preview(self):
        if self.player.active():
            return
        try:
            if self.work is None:
                self.work = tempfile.TemporaryDirectory()
            path = Path(self.work.name) / "preview.wav"
            write(path, (self.event,), self.slider.value())
            self.local.setEnabled(False)
            self.player.start(path)
            QTimer.singleShot(1000, self.finished)
        except Exception as exc:
            self.info.setText(Message("Vorschau nicht verfügbar · {}", exc))
