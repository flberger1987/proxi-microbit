"""Three-condition spectrum comparison. Automatic or manual motor control for each setup."""

import asyncio
import secrets
import time
from pathlib import Path

import mag_spectrum as fft
import numpy as np
import pyqtgraph as pg
from display_text import Message, joined
from PyQt6.QtCore import QTimer, QUrl
from PyQt6.QtGui import QDesktopServices
from PyQt6.QtWidgets import (
    QFileDialog,
    QGridLayout,
    QHBoxLayout,
    QProgressBar,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from ..i18n import CheckBox, Combo, Plot, tr
from .bench import BenchSession
from .magnetometer import DIM, GREEN, button, label

COLORS = ("#82bbff", "#55e2ad", "#ffae6c")


SCENE_NAMES = (fft.SCENES[0], "Freilauf (FFT)", fft.SCENES[2])


class SpectrumWidget(QWidget):
    def __init__(self, receiver):
        super().__init__()
        self.rx = receiver
        self.bench = BenchSession(self, receiver, "FFTX")
        self.can_drive = self.capability_asked = False
        self.online = False
        self.demo = False
        self.records = {}
        self.folder = None
        self.active = None
        self.transfer = None
        self.last_pwm = (0, 0)
        self.available = None
        self.last_frame = 0
        self.last_request = 0
        self.loaded = False
        self.begin_time = 0
        self.rx.fft_received.connect(self.receive)
        self.rx.text_received.connect(self.text_response)
        self.rx.packet_received.connect(self.live)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(250)
        self.setup()
        self.redraw()

    def setup(self):
        self.setStyleSheet("""
            QComboBox, QSpinBox { background:#1b2835; border:1px solid #314356; border-radius:4px;
                                  color:#e4edf5; padding:6px; min-height:20px; font-size:13px; }
            QCheckBox {color:#b4cad8; font-size:13px;}
            QProgressBar {background:#263442; height:7px; border:none; border-radius:3px;}
            QProgressBar::chunk {background:#55e2ad; border-radius:3px;}
        """)
        root = QVBoxLayout(self)
        root.setContentsMargins(18, 14, 18, 14)
        root.setSpacing(10)
        head = QHBoxLayout()
        head.addWidget(label("Magnetfeld · FFT", "#eef5fa", 21, True))
        self.info = label("")
        head.addWidget(self.info, 1)
        self.open_btn = button("Laden", self.open_session)
        self.save_btn = button("Exportieren", self.export)
        self.new_btn = button("Neue Reihe", self.new)
        for b in (self.open_btn, self.save_btn, self.new_btn):
            head.addWidget(b)
        root.addLayout(head)
        body = QHBoxLayout()
        root.addLayout(body, 1)
        chart = QVBoxLayout()
        body.addLayout(chart, 5)
        options = QHBoxLayout()
        self.source = Combo()
        self.source.addItems(fft.SOURCES)
        self.axis = Combo()
        self.axis.addItems(fft.AXES)
        self.wide = CheckBox("Bis Nyquist")
        for w in (self.source, self.axis, self.wide):
            options.addWidget(w)
        options.addStretch()
        chart.addLayout(options)
        self.plot = Plot(background="#101820")
        self.plot.setLabel("bottom", "Frequenz", units="Hz")
        self.plot.showGrid(x=True, y=True, alpha=0.18)
        self.plot.setMenuEnabled(False)
        self.plot.setMouseEnabled(x=True, y=False)
        self.plot.setAutoVisible(y=True)
        self.plot.setLimits(xMin=0, yMin=0)
        self.plot.addLegend(offset=(-10, 10), labelTextColor="#dfedf4")
        self.traces = []
        self.markers = []
        for color, name in zip(COLORS, SCENE_NAMES):
            self.traces.append(
                self.plot.plot(pen=pg.mkPen(color, width=1.8), name=name)
            )
            self.markers.append(
                self.plot.plot(pen=None, symbol="o", symbolSize=8, symbolBrush=color)
            )
        chart.addWidget(self.plot, 1)
        self.summary = QGridLayout()
        self.summary.setHorizontalSpacing(8)
        chart.addLayout(self.summary)
        self.cells = []
        for i in range(4):
            row = []
            for j, text in enumerate(
                ("Zustand", "PWM", "DC-Δ", "AC-RMS", "Peak", "Amplitude")
            ):
                c = label(
                    text if not i else "—",
                    DIM if not i else COLORS[i - 1],
                    12 if not i else 13,
                    i != 0,
                )
                c.setWordWrap(False)
                self.summary.addWidget(c, i, j)
                row.append(c)
            self.cells.append(row)
        self.warning = label("", COLORS[2], 12)
        chart.addWidget(self.warning)
        panel = QVBoxLayout()
        panel.setSpacing(10)
        body.addSpacing(10)
        body.addLayout(panel, 2)
        panel.addWidget(label("Betriebszustände", "#e1ecf5", 17, True))
        self.motor = Combo()
        self.motor.addItems(fft.DIRECTIONS)
        panel.addWidget(self.motor)
        setting = QHBoxLayout()
        setting.addWidget(label("Ziel-PWM ±10 Punkte"))
        self.target = QSpinBox()
        self.target.setRange(45, 100)
        self.target.setValue(60)
        self.target.setSuffix(" %")
        setting.addWidget(self.target)
        panel.addLayout(setting)
        self.automatic = button("Motoren automatisch", self.switch_drive)
        self.automatic.setCheckable(True)
        self.confirm = button("Aufbau bestätigen · Strecke frei", self.redraw)
        self.confirm.setCheckable(True)
        panel.addWidget(self.automatic)
        panel.addWidget(self.confirm)
        self.buttons = []
        for i, name in enumerate(SCENE_NAMES):
            b = button(name, lambda _, s=i: self.begin(s))
            self.buttons.append(b)
            panel.addWidget(b)
        self.pwm = label("Antrieb · —", COLORS[0], 14, True)
        panel.addWidget(self.pwm)
        self.bar = QProgressBar()
        self.bar.setRange(0, fft.N)
        self.bar.setTextVisible(False)
        panel.addWidget(self.bar)
        self.message = label("Proxi im Normalbetrieb verbinden.", "#e3edf6", 14, True)
        panel.addWidget(self.message)
        self.cancel_btn = button("Messung abbrechen", self.cancel)
        panel.addWidget(self.cancel_btn)
        self.contrast = label("", GREEN, 13, True)
        panel.addWidget(self.contrast)
        panel.addStretch()
        self.help = label(
            "Freilauf mit frei beweglichen Beinen aufbocken. Unter Last auf freier Strecke gehen lassen. "
            "Du steuerst mit dem Gamepad. Abbrechen beendet nur die Messung. Zum Stoppen loslassen oder B am Gerät drücken.",
            DIM,
            13,
        )
        panel.addWidget(self.help)
        self.source.currentIndexChanged.connect(self.redraw)
        self.axis.currentIndexChanged.connect(self.redraw)
        self.wide.toggled.connect(self.redraw)

    def switch_drive(self):
        self.confirm.setChecked(False)
        self.redraw()

    def hideEvent(self, event):
        if self.bench.ident is not None:
            self.cancel()
        super().hideEvent(event)

    def connected(self, enabled):
        self.bench.finish()
        self.can_drive = self.capability_asked = False
        self.automatic.setChecked(False)
        self.confirm.setChecked(False)
        self.online = enabled
        self.available = None
        self.last_request = 0
        if not enabled:
            self.active = self.transfer = None
            self.pwm.setText("Antrieb · —")
            self.message.setText(
                "Keine Verbindung. Gespeicherte Messreihen können geladen werden."
            )
            if self.records:
                self.loaded = True
        else:
            self.message.setText("Motoren stillsetzen und mit Stillstand beginnen.")
        self.redraw()

    def live(self, pkt):
        def duty(cmd):
            if abs(cmd) <= 15 or not pkt["motors_enabled"]:
                return 0
            return (1 if cmd > 0 else -1) * (20 + abs(cmd) * 80 // 100)

        self.last_pwm = duty(pkt["motor_linear"]), duty(pkt["motor_angular"])
        self.pwm.setText(
            Message(
                "PWM  Gehen {} %  ·  Drehen {} %",
                format(self.last_pwm[0], "+d"),
                format(self.last_pwm[1], "+d"),
            )
        )

    def setup_demo(self):
        self.records = fft.demo_records()
        self.demo = self.loaded = True
        self.message.setText(
            "Simulation mit künstlichen Daten. Die Firmware-FFT wurde auf dem Mac ausgeführt."
        )
        self.pwm.setText("Offline · kein Antrieb")
        self.redraw()

    def new(self):
        if self.active is not None:
            return
        self.records = {}
        self.loaded = self.demo = False
        self.folder = None
        self.message.setText("Für die Referenz beide Motoren stillsetzen.")
        self.bar.setValue(0)
        self.redraw()

    def command(self, text):
        async def send():
            if not await self.rx.send_command(text) and self.active is not None:
                self.finish("BLE-Schreibfehler. Erneut verbinden.")

        self.last_request = time.monotonic()
        asyncio.ensure_future(send())

    def begin(self, scene):
        if not self.online or self.active is not None or self.loaded:
            return
        auto = bool(scene and self.can_drive and self.automatic.isChecked())
        if auto and not (
            self.isVisible() and self.confirm.isChecked() and 0 in self.records
        ):
            return
        self.confirm.setChecked(False)
        self.active = scene
        self.transfer = None
        self.ident = 1 + secrets.randbelow(9999)
        self.last_frame = self.begin_time = time.monotonic()
        self.bar.setValue(0)
        self.message.setText("Warte auf Freigabe …")
        self.redraw()
        if auto:
            self.bench.start(self.ident)
        self.command(
            ("BENCH:" if auto else "")
            + f"FFT:{scene}{self.motor.currentIndex()}:{self.target.value():03d}:{self.ident:04d}"
        )

    def finish(self, text):
        self.bench.finish()
        self.active = self.transfer = None
        self.message.setText(text)
        self.redraw()

    def cancel(self):
        if self.active is not None:
            self.command("FFTX")
            self.finish(
                "Automatik abgebrochen. Motorstopp angefordert."
                if self.bench.ident is not None
                else "Aufnahme abgebrochen. Gamepad loslassen."
            )

    def text_response(self, text):
        if text == "BENCH:1" and self.online and not self.can_drive:
            self.can_drive = True
            if self.active is None:
                self.automatic.setChecked(True)
            self.redraw()
        if text == "BENCH:BUSY" and self.bench.ident is not None:
            self.finish("Start gesperrt. Xbox verbinden, Sticks und Tasten loslassen.")
        if text == "FFT:BUSY" and self.active is not None:
            self.finish(
                "Nicht bereit. Für Freilauf und Last das Gamepad verbinden. Kalibrierung beenden."
            )
        if text == "ERR:UNKNOWN" and self.isVisible() and self.available is None:
            self.available = False
            self.message.setText("FFT-Dienst fehlt. Firmware ab Build 3 verwenden.")
            self.redraw()

    def tick(self):
        if not self.online:
            return
        now = time.monotonic()
        if self.active is None:
            if self.isVisible() and not self.capability_asked:
                self.capability_asked = True
                asyncio.ensure_future(self.rx.send_command("BENCH?"))
            if (
                self.isVisible()
                and self.available is None
                and now - self.last_request > 2
            ):
                self.command("FFT?")
            return
        if now - self.begin_time > 55:
            self.cancel()
            self.message.setText("Zeitlimit erreicht. BLE und PWM prüfen.")
        elif now - max(self.last_frame, self.last_request) > 1.2:
            if self.transfer:
                self.command(f"FFTG:{self.ident:04d}:{self.transfer.missing():03d}")
            else:
                self.command("FFT?")

    def receive(self, packet):
        if not self.available:
            self.available = True
            self.redraw()
        if self.active is None or packet["id"] != self.ident:
            return
        self.last_frame = time.monotonic()
        if "index" in packet:
            if not self.transfer:
                return
            try:
                self.transfer.add(packet)
                self.bar.setValue(len(self.transfer.points))
                if len(self.transfer.points) == fft.N:
                    rec = self.transfer.finish()
                    self.records[self.active] = rec
                    if not self.folder:
                        self.folder = fft.new_folder(getattr(self.rx, "virtual", False))
                    fft.save(
                        self.folder, self.records, getattr(self.rx, "virtual", False)
                    )
                    self.finish(
                        Message(
                            "{} gespeichert. Firmware-FFT bestätigt.",
                            SCENE_NAMES[rec.meta["scene"]],
                        )
                    )
            except (ValueError, OSError) as exc:
                self.finish(str(exc))
            return
        if (
            packet["scene"] != self.active
            or packet["direction"] != self.motor.currentIndex()
            or packet["target"] != self.target.value()
        ):
            self.finish("Unpassende Messkennung. Bitte erneut aufnehmen.")
            return
        phase = packet["phase"]
        if phase in (1, 2):
            self.bench.confirm()
        else:
            self.bench.finish()
        if phase == 5:
            self.finish(Message("Verworfen · {}", fft.REASONS[packet["reason"]]))
        elif phase == 1:
            if self.bench.ident is not None:
                self.message.setText(
                    "Automatische Motorsteuerung · Xbox in Ruhe lassen."
                )
            elif self.active:
                self.message.setText(
                    Message(
                        "Jetzt {} mit {} % PWM halten. Nur diesen Motor bewegen.",
                        self.motor.source(),
                        self.target.value(),
                    )
                )
            else:
                self.message.setText("Motoren in Ruhe lassen …")
        elif phase == 2:
            self.bar.setValue(packet["count"])
            hint = (
                "Motor läuft automatisch."
                if self.bench.ident
                else "Ansteuerung beibehalten."
            )
            self.message.setText(
                Message("Aufnahme · {}/512\n{}", packet["count"], hint)
            )
        elif phase in (3, 4):
            self.message.setText(
                "Aufnahme beendet. Gamepad loslassen. Daten werden geprüft …"
            )
            if phase == 4 and not self.transfer:
                self.transfer = fft.Transfer(packet)
                self.bar.setValue(0)
                self.command(f"FFTG:{self.ident:04d}:000")

    def redraw(self):
        locked = self.active is not None
        allow = self.online and self.available and not locked and not self.loaded
        self.motor.setEnabled(not locked and not self.records)
        self.target.setEnabled(not locked and not self.records)
        self.new_btn.setEnabled(bool(self.records) and not locked)
        self.open_btn.setEnabled(not locked)
        self.save_btn.setEnabled(bool(self.records) and not locked)
        self.cancel_btn.setVisible(locked)
        auto = self.can_drive and self.automatic.isChecked()
        self.automatic.setVisible(self.can_drive and not self.loaded)
        self.automatic.setEnabled(not locked)
        self.automatic.setText(
            "Automatik · Motor läuft selbst" if auto else "Manuell · Xbox steuert"
        )
        self.confirm.setVisible(
            auto and 0 in self.records and not self.loaded and not locked
        )
        self.help.setText(
            "Freilauf nur aufgebockt. Unter Last freie Strecke sichern. Nach Bestätigung die gewünschte Messung starten. Motor läuft ca. 6 s. B oder Abbrechen stoppt."
            if auto
            else "Freilauf aufgebockt, Last auf freier Strecke. Xbox steuert. Abbrechen beendet nur die Messung. Zum Stoppen loslassen oder B drücken."
        )
        source, axis = self.source.currentIndex(), self.axis.currentIndex()
        unit = "mg" if source == 2 else "µT"
        self.plot.setLabel("left", "Amplitude", units=unit)
        full = self.wide.isChecked()
        band = 2 if full else 4
        maxf = max((r.fs / band for r in self.records.values()), default=100 / band)
        self.plot.setXRange(0, maxf, padding=0.005)
        ymax = 0
        for i, name in enumerate(SCENE_NAMES):
            b = self.buttons[i]
            b.setText(
                Message("{}  {}  ·  ", "✓" if i in self.records else str(i + 1), name)
                + ("erneut messen" if i in self.records else "aufnehmen")
            )
            if auto and i:
                b.setText(Message("{} · Motor starten", name))
            b.setEnabled(
                bool(
                    allow
                    and (
                        i == 0
                        or (
                            0 in self.records and (not auto or self.confirm.isChecked())
                        )
                    )
                )
            )
            row = self.cells[i + 1]
            row[0].setText(name)
            if i not in self.records:
                self.traces[i].clear()
                self.markers[i].clear()
                for cell in row[1:]:
                    cell.setText("—")
                continue
            r = self.records[i]
            mean, rms, amp, f, peak = r.metrics(source, axis, full)
            ref = self.records.get(0)
            delta = (
                np.linalg.norm(mean - ref.spectra[source][axis][0]) if ref else np.nan
            )
            self.traces[i].setData(r.freq, amp)
            self.markers[i].setData([f], [peak])
            ymax = max(ymax, peak)
            for cell, val in zip(
                row[1:],
                (
                    f"{r.duty:.0f} %",
                    f"{delta:.2f}",
                    f"{rms:.2f}",
                    f"{f:.2f} Hz",
                    f"{peak:.2f}",
                ),
            ):
                cell.setText(val)
        self.plot.setYRange(0, max(0.1, ymax * 1.25), padding=0.01)
        rates = [r.fs for r in self.records.values()]
        rate = "100 Hz nominal"
        if rates:
            rate = (
                f"{min(rates):.2f} Hz"
                if max(rates) - min(rates) < 0.01
                else f"{min(rates):.2f}–{max(rates):.2f} Hz"
            )
        self.info.setText(
            ("Simulation   ·   " if self.demo else "")
            + Message(
                "512 Proben   ·   {}   ·   Δf ≈ {} Hz",
                rate,
                format((np.mean(rates) if rates else 100) / fft.N, ".3f"),
            )
        )
        self.contrast.clear()
        if 1 in self.records and 2 in self.records:
            before, after = (
                self.records[i].metrics(source, axis, full)[1] for i in (1, 2)
            )
            self.contrast.setText(
                Message(
                    "Last gegenüber Freilauf\nAC-RMS  {} {}",
                    format(after - before, "+.2f"),
                    unit,
                )
            )
        warnings = fft.differences(self.records)
        if self.motor.currentIndex() >= 2 and self.records:
            warnings.append(
                "Bei Drehungen beeinflusst die Ausrichtung zum Erdmagnetfeld die Achsen"
            )
        if full:
            warnings.append("Oberhalb fs/4 ist der Sensorfrequenzgang gedämpft")
        if source == 1 and any(not r.meta["flags"] & 1 for r in self.records.values()):
            warnings.append("Keine statische Kalibrierung in mindestens einer Reihe")
        self.warning.setText(
            joined("  ·  ", warnings)
            or Message(
                "Feldänderung, RMS und Amplitude in {}. DC-Δ bezieht sich auf den Stillstand.",
                unit,
            )
        )

    def open_session(self):
        path, _ = QFileDialog.getOpenFileName(
            self,
            tr(self, "FFT-Reihe laden"),
            str(fft.ROOT),
            tr(self, "Messreihe (session.json)"),
        )
        if not path:
            return
        try:
            records, demo = fft.load(Path(path).parent)
            self.records, self.demo, self.loaded = records, demo, True
            self.folder = Path(path).parent
            ref = next(iter(records.values()))
            self.motor.setCurrentIndex(ref.meta["direction"])
            self.target.setValue(ref.meta["target"])
            self.message.setText(
                "Gespeicherte Reihe. Für neue Aufnahmen Neue Reihe wählen."
            )
            self.redraw()
        except (ValueError, TypeError, KeyError, OSError, IndexError) as exc:
            self.message.setText(Message("Fehler beim Öffnen · {}", exc))

    def export(self):
        try:
            simulated = self.demo or (
                not self.loaded and getattr(self.rx, "virtual", False)
            )
            folder = fft.new_folder(simulated)
            fft.save(folder, self.records, simulated)
            self.grab().save(str(folder / "ansicht.png"))
            self.message.setText("CSV-Dateien und aktuelle Ansicht exportiert.")
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(folder)))
        except OSError as exc:
            self.message.setText(exc)
