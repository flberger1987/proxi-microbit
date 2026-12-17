"""One NUS connection for normal IRADC diagnostics or P12 bench measurements."""

import asyncio
import time
from collections import deque
from pathlib import Path

import ir_modulation as ir
import numpy as np
import pyqtgraph as pg
from display_text import Message, Reading, joined
from PyQt6.QtCore import Qt, QTimer, QUrl
from PyQt6.QtGui import QDesktopServices, QPixmap
from PyQt6.QtWidgets import (
    QFileDialog,
    QHBoxLayout,
    QProgressBar,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from ..i18n import Button, Combo, Label, Plot, Tabs, tr


class IRProbeWidget(QWidget):
    def __init__(self, receiver):
        super().__init__()
        self.receiver = receiver
        self.task = self.folder = self.results = None
        self.stage = 0
        self.last_packet = self.last_stamp = None
        self.history = deque(maxlen=50)
        self.connected = False
        layout = QHBoxLayout(self)
        layout.setContentsMargins(18, 24, 18, 18)
        layout.setSpacing(24)
        side = QVBoxLayout()
        side.setSpacing(14)
        layout.addLayout(side, 1)
        title = Label("IR-Sensoren")
        title.setStyleSheet("font-size: 23px; font-weight: bold; color: white;")
        side.addWidget(title)
        self.mode = Label()
        self.mode.setStyleSheet("color: #42e29a; font-weight: bold; font-size: 14px;")
        side.addWidget(self.mode)
        self.hint = Label()
        self.hint.setWordWrap(True)
        self.hint.setStyleSheet("font-size: 14px; color: #d3dbdf;")
        side.addWidget(self.hint)
        self.detail = Label()
        self.detail.setWordWrap(True)
        self.detail.setTextFormat(Qt.TextFormat.PlainText)
        self.detail.setStyleSheet("color: #adbbca; font-size: 13px;")
        side.addWidget(self.detail)
        self.bar = QProgressBar()
        self.bar.setRange(0, 8)
        self.bar.setStyleSheet(
            "QProgressBar {background:#232a30; border:0; height:12px;} "
            "QProgressBar::chunk {background:#42e29a;}"
        )
        self.bar.setTextVisible(False)
        side.addWidget(self.bar)
        style = (
            "QPushButton {padding:10px; background:#25303b; color:white; border-radius:5px;} "
            "QPushButton:hover {background:#34475a;} QPushButton:disabled {color:#84909a;}"
        )
        self.start = Button()
        self.start.setStyleSheet(
            style
            + "QPushButton:enabled {color:#0d1915; background:#42e29a; font-weight:bold;}"
        )
        self.start.clicked.connect(self.begin)
        side.addWidget(self.start)
        self.stop = Button("Aufnahme abbrechen")
        self.stop.setStyleSheet(style)
        self.stop.clicked.connect(self.cancel)
        side.addWidget(self.stop)
        side.addStretch()
        self.open_btn = Button("Messordner öffnen")
        self.open_btn.setStyleSheet(style)
        self.open_btn.clicked.connect(self.open_folder)
        side.addWidget(self.open_btn)
        self.load = Button("Gespeichertes Ergebnis anzeigen")
        self.load.setStyleSheet(style)
        self.load.clicked.connect(self.browse)
        side.addWidget(self.load)
        self.choice = Combo()
        self.choice.setStyleSheet("background:#213747;color:white;padding:7px;")
        self.choice.addItems(
            ["Sprungantwort · 40 µs", "Sprungantwort · 10 µs"]
            + [Message("{} Hz · 4 Pulse", format(ir.hz(k), ".0f")) for k in ir.HALVES]
        )
        self.single = Button("Auswahl einmal messen")
        self.single.setStyleSheet(style)
        self.single.clicked.connect(self.measure_single)
        side.insertWidget(7, self.choice)
        side.insertWidget(8, self.single)
        self.pages = Tabs()
        layout.addWidget(self.pages, 2)
        self.chart = Plot(background="#10161d")
        self.chart.addLegend()
        self.chart.showGrid(x=True, y=True, alpha=0.16)
        self.chart.setLabel("left", "Signal", units="mV")
        self.chart.getAxis("left").enableAutoSIPrefix(False)
        self.lines = {
            s: self.chart.plot(pen=pg.mkPen(color, width=2), name=name)
            for s, name, color in zip("LR", ["Links", "Rechts"], ["#46e49d", "#ffae6c"])
        }
        live_page = QWidget()
        live_layout = QVBoxLayout(live_page)
        live_layout.setContentsMargins(0, 3, 0, 0)
        live_layout.addWidget(self.chart, 1)
        self.pages.addTab(live_page, "Live-Signal")
        self.picture = Label()
        self.picture.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.picture.setSizePolicy(
            QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored
        )
        self.pages.addTab(self.picture, "Auswertung")
        from .ir_points import IRPoints
        from .ir_setup import IRModeBar, IRSetup

        self.setup_panel = IRSetup(receiver)
        self.mode_bar = IRModeBar(self.setup_panel)
        live_layout.insertWidget(0, self.mode_bar)
        self.points = IRPoints(self.setup_panel, self.chart, self)
        live_layout.insertWidget(1, self.points)
        live_layout.addWidget(self.points.plot, 1)
        self.setup_panel.changed.connect(self.clear_live)
        self.pages.addTab(self.setup_panel, "Geräteprofil · 10–55 cm")
        self.pages.setTabVisible(1, False)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(250)
        receiver.ir_received.connect(self.on_raw)
        self.set_connection(False)

    def clear_live(self):
        self.last_stamp = self.last_packet = None
        self.history.clear()
        if not self.receiver.probe:
            for line in self.lines.values():
                line.clear()
            self.detail.clear()

    def set_connection(self, connected):
        self.connected = connected
        self.mode_bar.setVisible(not self.receiver.probe)
        self.points.setVisible(not self.receiver.probe)
        if self.receiver.probe:
            self.points.show_live()
        self.setup_panel.enable(connected and not self.receiver.probe)
        self.pages.setTabVisible(2, not self.receiver.probe)
        self.pages.setTabText(
            0, "P12-Messung" if self.receiver.probe else "Live-Signal"
        )
        if not connected:
            self.cancel()
            self.last_stamp = self.last_packet = None
            self.history.clear()
        if connected and not self.receiver.probe:
            self.chart.setLabel("bottom", "Zeit", units="s")
            self.chart.setTitle("Reflexion nach Abzug des Umgebungslichts")
            for line in self.lines.values():
                line.clear()
        if self.pages.currentIndex() == 0:
            self.detail.clear()
        self.refresh()

    def refresh(self):
        probe = self.connected and self.receiver.probe is not None
        busy = self.task is not None
        self.choice.setVisible(probe)
        self.single.setVisible(probe)
        self.single.setEnabled(not busy)
        self.choice.setEnabled(not busy)
        self.stop.setVisible(busy)
        self.start.setVisible(probe)
        self.start.setEnabled(not busy)
        self.load.setEnabled(not busy)
        self.bar.setVisible(busy)
        self.open_btn.setEnabled(self.results is not None)
        if not self.connected:
            self.mode.setText("Keine Verbindung")
            self.hint.setText(
                "Für eine Messreihe beim Einschalten nur A halten. Die Anzeige I bestätigt den Messmodus."
            )
        elif not probe:
            self.mode.setText("Normalbetrieb  ·  IRADC")
            self.hint.setText(
                "Abstand einstellen und „Pegel speichern“ drücken. Jede Messung landet sofort in einer CSV auf dem Mac. Für den späteren Fit „Kurve anpassen“ oder „Laden“ wählen. Jeder Modus hat seine eigene Reihe. Geprüfte Kurven zuerst im RAM testen, dann dauerhaft speichern."
            )
        else:
            demo = isinstance(self.receiver.probe, ir.Demo)
            self.mode.setText(
                "Simulation  ·  kein Gerät" if demo else "Messmodus  ·  P12"
            )
            labels = (
                "Karte bei 25 cm messen",
                "Freie Sicht messen",
                "Hellvergleich starten",
                "Freie Sicht bei Licht messen",
                "Neue Messreihe",
            )
            hints = (
                "Licht dimmen. Matten weißen Karton bei 25 cm ab Visier mittig vor beide Sensoren stellen.",
                "Karte ganz entfernen. Beleuchtung unverändert lassen. Hände aus dem Sichtfeld nehmen.",
                "Erste Reihe fertig. Für den optionalen Vergleich Licht erhöhen und die Karte wieder bei 25 cm aufstellen.",
                "Karte entfernen. Helles Licht unverändert lassen.",
                "Beide Reihen sind gespeichert. Für eine neue Messung wieder mit gedämpftem Licht und Karte bei 25 cm beginnen.",
            )
            self.start.setText(labels[self.stage])
            self.hint.setText(
                hints[self.stage]
                if not busy
                else "Bitte Karte und Beleuchtung während der Aufnahme unverändert lassen."
            )

    def poll(self):
        if not self.receiver.probe:
            self.points.update_status()
        if self.setup_panel.file:
            self.results = self.setup_panel.file.parent
            self.open_btn.setEnabled(True)
        if not (
            self.isVisible()
            and self.connected
            and not self.receiver.probe
            and self.pages.currentIndex() == 0
        ):
            return
        c = self.setup_panel
        if (
            c.latest is None
            or time.monotonic() - c.raw_time >= 1
            or c.pending
            or c.fit_busy
        ):
            self.detail.setText("Warte auf aktuelle IRADC-Werte …")
        else:
            self.show_readings(c.latest)

    def on_raw(self, rows):
        if (
            self.setup_panel.pending
            or self.setup_panel.fit_busy
            or not self.connected
            or self.receiver.probe
        ):
            return
        stamp = rows[0][0]
        if stamp == self.last_stamp:
            return
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.history.clear()
        self.last_stamp, self.last_packet = stamp, time.monotonic()
        self.history.append([stamp, *(r[8] if r[2] else np.nan for r in rows)])
        points = np.array(self.history)
        for i, line in enumerate(self.lines.values()):
            line.setData(
                (points[:, 0] - stamp) / 1000, points[:, i + 1], connect="finite"
            )
        if self.isVisible():
            self.show_readings(rows)

    def show_readings(self, rows):
        lines = []
        for i, (name, r) in enumerate(zip(("Links", "Rechts"), rows)):
            if not r[2] or max(r[4:7]) >= 4095:
                lines.append(Message("{}   ADC prüfen", name))
                continue
            value = self.setup_panel.readout(i, r[8])
            ambient = Reading(f"{r[7]:.2f}")
            lines.append(
                Message(
                    "{}   {}\nUmgebung {} mV\nBereich {} mV", name, value, ambient, r[3]
                )
            )
        if any("cm*" in line for line in lines):
            lines.append("* Messgrenze der aktiven Kennlinie")
        self.detail.setText(joined("\n\n", lines))

    def measure_single(self):
        if not self.connected or not self.receiver.probe or self.task:
            return
        self.pages.setCurrentIndex(0)
        code = ir.PLAN[self.choice.currentIndex()]
        self.task = asyncio.ensure_future(self.single_trace(self.receiver.probe, code))
        self.task.add_done_callback(self.finished)
        self.refresh()

    async def single_trace(self, probe, code):
        self.chart.setLabel("bottom", "Zeit", units="µs")
        self.chart.setTitle(self.choice.source())
        summary = []
        for i, side in enumerate(ir.SIDES):
            gain = await ir.choose_gain(probe, side)
            values = await probe.trace(side, gain, code)
            if ir.clipped(values):
                raise ValueError("Übersteuerung · Beleuchtung prüfen.")
            mv = np.array(values) * ir.FULL_SCALE[gain] / 4096
            if code in ir.STEPS:
                count, tick, acq = ir.STEPS[code]
                x = np.arange(len(mv)) * tick + 2 + acq - 2000
                amplitude = np.median(mv[2 * count - 5 : 2 * count]) - np.median(
                    mv[:count]
                )
            else:
                x = np.arange(len(mv)) * code - 8
                amplitude = np.mean(mv[1::2] - (mv[:-1:2] + mv[2::2]) / 2)
            self.lines[side].setData(x, mv)
            summary.append(
                Message(
                    "{}   {} mV",
                    "Links" if side == "L" else "Rechts",
                    format(amplitude, ".2f"),
                )
            )
            self.progress(i + 1, 2)
        self.detail.setText(joined("\n", ["Einzelmessung abgeschlossen", *summary]))

    def begin(self):
        if not self.connected or not self.receiver.probe or self.task:
            return
        self.task = asyncio.ensure_future(self.acquire(self.receiver.probe))
        self.task.add_done_callback(self.finished)
        self.bar.setValue(0)
        self.pages.setCurrentIndex(0)
        self.load.setText("Gespeichertes Ergebnis anzeigen")
        self.chart.setLabel("bottom", "Zeit ab Einschalten", units="µs")
        self.chart.setTitle("Letzte Sprungantwort · Rohwerte")
        for line in self.lines.values():
            line.clear()
        self.detail.setText("Messbereich wird geprüft …")
        self.refresh()

    async def acquire(self, probe):
        if self.stage == 4:
            self.stage = 0
        light = "gedaempft" if self.stage < 2 else "hell"
        scene = ir.TARGET if self.stage % 2 == 0 else ir.EMPTY
        demo = isinstance(probe, ir.Demo)
        if demo:
            probe.bright, probe.card = light == "hell", scene == ir.TARGET
        if self.stage == 0:
            self.folder, _ = ir.create_session(demo=demo)
            self.results = self.folder
            self.open_btn.setEnabled(True)
        if scene == ir.TARGET:
            self.gains = {s: await ir.choose_gain(probe, s) for s in ir.SIDES}
        self.progress(0, 8)
        await ir.record_block(
            probe, self.folder, light, scene, self.gains, 8, self.progress, self.on_step
        )
        if scene == ir.EMPTY:
            await asyncio.to_thread(ir.analyze, self.folder)
            self.preview(self.folder)
        else:
            self.detail.setText(
                "Kartenmessung gespeichert. Weiter mit der Leermessung."
            )
        self.stage += 1

    def on_step(self, side, gain, adc):
        self.lines[side].setData(
            np.arange(120) * 50 + 42 - 2000, np.array(adc) * ir.FULL_SCALE[gain] / 4096
        )

    def progress(self, n, total):
        self.bar.setRange(0, total)
        self.bar.setValue(n)
        self.detail.setText(
            Message(
                "{} von {} Durchläufen abgeschlossen\n250 Hz bis 5 kHz · beide Seiten",
                n,
                total,
            )
        )

    def cancel(self):
        if self.task:
            self.task.cancel()
        if self.setup_panel.task and not self.setup_panel.task.done():
            self.setup_panel.task.cancel()

    def finished(self, task):
        self.task = None
        self.refresh()
        if task.cancelled():
            self.detail.setText(
                "Aufnahme angehalten. Den letzten Block erneut starten."
            )
        elif task.exception():
            self.detail.setText(
                Message("Aufnahme fehlgeschlagen. {}", task.exception())
            )

    def open_folder(self):
        if self.results:
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.results)))

    def browse(self):
        if self.pages.currentIndex() == 1:
            self.pages.setCurrentIndex(0)
            self.pages.setTabVisible(1, False)
            self.detail.clear()
            self.load.setText("Gespeichertes Ergebnis anzeigen")
            return
        path, _ = QFileDialog.getOpenFileName(
            self,
            tr(self, "Ergebnis öffnen"),
            str(ir.ROOT),
            tr(self, "IR-Profil (p12.png)"),
        )
        if path:
            try:
                self.preview(Path(path).parent)
            except (OSError, ValueError) as exc:
                self.detail.setText(exc)

    def translate_report(self):
        if self.results and self.pages.isTabVisible(1):
            try:
                self._load_report(self.results)
                self.scale_preview()
            except (OSError, ValueError) as exc:
                self.detail.setText(exc)

    def _load_report(self, folder):
        # Older sessions contain only the original German report.
        english = (
            getattr(self.window(), "language", "de") == "en"
            and (folder / "p12.en.png").exists()
            and (folder / "ergebnis.en.txt").exists()
        )
        picture = QPixmap(str(folder / ("p12.en.png" if english else "p12.png")))
        if picture.isNull():
            raise ValueError("Kein auswertbares Diagramm gefunden.")
        self.detail.setText(
            (folder / ("ergebnis.en.txt" if english else "ergebnis.txt"))
            .read_text(encoding="utf-8")
            .split("Settling within" if english else "Einschwingen im")[0]
            .strip()
        )
        self.results = folder
        self.original = picture

    def preview(self, folder):
        self._load_report(folder)
        self.pages.setTabVisible(1, True)
        self.pages.setCurrentIndex(1)
        self.load.setText("Zurück zur Live-Anzeige")
        self.open_btn.setEnabled(True)
        self.scale_preview()

    def scale_preview(self):
        if hasattr(self, "original"):
            self.picture.setPixmap(
                self.original.scaled(
                    self.picture.size(),
                    Qt.AspectRatioMode.KeepAspectRatio,
                    Qt.TransformationMode.SmoothTransformation,
                )
            )

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.scale_preview()
