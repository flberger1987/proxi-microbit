"""One click saves one unmodified IRADC pair. Fitting is a separate offline step."""

import asyncio
import csv
import os
import time
from datetime import datetime
from pathlib import Path

import ir_modulation as ir
import numpy as np
import pyqtgraph as pg
from display_text import Message, joined
from ir_fit import device_fit, fit_points
from PyQt6.QtWidgets import (
    QDoubleSpinBox,
    QFileDialog,
    QHBoxLayout,
    QVBoxLayout,
    QWidget,
)

from ..i18n import Plot, tooltip, tr
from .ir_setup import MODES
from .magnetometer import AMBER, DIM, GREEN, button, label

HEADER = ["time", "ms", "mode", "cm", "left_mv", "right_mv"]
for side in ("left", "right"):
    HEADER.extend(
        f"{side}_{key}"
        for key in ("valid", "range_mv", "off1", "on", "off2", "ambient_mv", "drift_mv")
    )


def point_row(cm, mode, samples):
    """Retain signed voltages, ADC limits, both off phases and quality flags."""
    row = [
        datetime.now().astimezone().isoformat(timespec="milliseconds"),
        samples[0][0],
        mode,
        cm,
        samples[0][8],
        samples[1][8],
    ]
    for r in samples:
        row.extend([int(bool(r[2]) and max(r[4:7]) < 4095), *r[3:8], r[9]])
    return row


def append_point(path, row):
    first = not path.exists()
    with path.open("x" if first else "a", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        if first:
            writer.writerow(HEADER)
        writer.writerow(row)
        file.flush()
        os.fsync(file.fileno())


def read_points(path):
    with path.open(newline="", encoding="utf-8-sig") as file:
        reader = csv.reader(file)
        if next(reader, None) != HEADER:
            raise ValueError("Keine IR-Punktdatei.")
        rows = []
        for r in reader:
            if len(r) != len(HEADER):
                raise ValueError("Unvollständiger Messpunkt.")
            values = [float(v) for v in r[1:]]
            if (
                not np.isfinite(values).all()
                or values[1] not in range(4)
                or not 0 <= values[2] <= 1000
                or values[5] not in (0, 1)
                or values[12] not in (0, 1)
            ):
                raise ValueError("Ungültiges Messformat.")
            rows.append([r[0], *values])
    if not rows or len({r[2] for r in rows}) != 1:
        raise ValueError("Eine Datei muss genau einen Modus enthalten.")
    return rows


class IRPoints(QWidget):
    def __init__(self, setup, chart, parent):
        super().__init__()
        self.setup, self.chart, self.panel = setup, chart, parent
        self.series = {}
        self.mode = None
        self.last = None
        self.loaded = False
        self.candidate = None
        self.waiting = None
        self.request = None
        self.setup.rx.text_received.connect(self.response)
        root = QVBoxLayout(self)
        root.setContentsMargins(5, 2, 5, 2)
        root.setSpacing(4)
        line = QHBoxLayout()
        line.setSpacing(6)
        root.addLayout(line)
        line.addWidget(label("Abstand", "#e0f0f9", 13, True))
        self.distance = QDoubleSpinBox()
        self.distance.setRange(0, 1000)
        self.distance.setDecimals(1)
        self.distance.setSuffix(" cm")
        self.distance.setValue(10)
        self.distance.setMinimumWidth(103)
        self.distance.setStyleSheet(
            "background:#213747;color:white;padding:5px;font-size:14px;"
        )
        line.addWidget(self.distance)
        self.capture = button("Pegel speichern", self.store, True)
        self.fit = button("Kurve anpassen", self.toggle)
        self.open_file = button("Laden", self.browse)
        self.clear = button("Neue Reihe", self.new)
        for b in (self.capture, self.fit, self.open_file, self.clear):
            line.addWidget(b)
        tooltip(
            self.capture,
            "Speichert das jüngste Messpaar unverändert als CSV auf dem Mac.",
        )
        tooltip(self.clear, "Beginnt eine weitere CSV. Die alte Datei bleibt erhalten.")
        self.info = label("", DIM, 12)
        root.addWidget(self.info)
        self.controls = QWidget()
        transfer = QHBoxLayout(self.controls)
        transfer.setContentsMargins(0, 0, 0, 0)
        self.report = label("", DIM, 12)
        self.test = button("Auf Proxi testen", lambda: self.transfer(False), True)
        self.save = button("Dauerhaft speichern", lambda: self.transfer(True))
        transfer.addWidget(self.report, 1)
        transfer.addWidget(self.test)
        transfer.addWidget(self.save)
        root.addWidget(self.controls)
        self.controls.hide()
        self.plot = Plot(background="#10161d")
        self.plot.setLabel("left", "Reflexion", units="mV")
        self.plot.getAxis("left").enableAutoSIPrefix(False)
        self.plot.setLabel("bottom", "Abstand", units="cm")
        self.plot.showGrid(x=True, y=True, alpha=0.16)
        self.plot.addLegend(offset=(-12, 12))
        self.points, self.curves = [], []
        for name, color in (("Links", GREEN), ("Rechts", AMBER)):
            self.points.append(
                self.plot.plot(
                    pen=None, symbol="o", symbolBrush=color, symbolSize=7, name=name
                )
            )
            self.curves.append(self.plot.plot(pen=pg.mkPen(color, width=2)))
        self.plot.hide()
        self.update_status()

    def update_status(self):
        c = self.setup
        if self.mode != c.mode:
            self.mode = c.mode
            self.last = None
            if self.plot.isHidden():
                self.show_live()
        if self.waiting and (not c.connected or time.monotonic() - self.waiting[1] > 4):
            self.waiting = None
            self.report.setText(
                "Keine Bestätigung. Verbindung und Firmware ab Build 34 prüfen."
            )
            c.mode_unknown()
        busy = self.waiting is not None
        c.fit_busy = busy
        self.fit.setEnabled(
            not busy and (not self.plot.isHidden() or self.mode in self.series)
        )
        self.distance.setEnabled(not busy)
        self.open_file.setEnabled(not busy)
        confirmed = self.candidate and c.fit_signature == self.candidate.crc
        ready = bool(
            c.connected
            and c.idle()
            and c.mode is not None
            and not c.pending
            and not busy
            and not c.samples
            and time.monotonic() - c.received < 5
            and self.candidate
        )
        self.test.setEnabled(ready and not confirmed)
        self.save.setEnabled(bool(ready and confirmed and c.dirty))
        if confirmed and not busy and c.mode == self.candidate.mode:
            self.report.setText(
                self.description() + (" · Im RAM" if c.dirty else " · Gespeichert")
            )
        fresh = (
            c.connected
            and self.mode is not None
            and not c.pending
            and c.latest
            and time.monotonic() - c.raw_time < 1
            and time.monotonic() - c.received < 5
            and self.last != c.latest[0][0]
            and c.samples is None
        )
        self.capture.setEnabled(bool(fresh) and not self.loaded and not busy)
        self.clear.setEnabled(self.mode in self.series and not self.loaded and not busy)

    def description(self):
        fit = self.candidate
        return Message(
            "{} · {}–{} cm",
            MODES[fit.mode],
            format(fit.start / 10, "g"),
            format(fit.end / 10, "g"),
        )

    def transfer(self, save):
        if (
            not (self.save if save else self.test).isEnabled()
            or not self.candidate
            or self.waiting
        ):
            return
        command = self.candidate.save_command if save else self.candidate.test_command
        self.waiting = save, time.monotonic()
        self.report.setText("Warte auf Prüfsumme …")
        self.update_status()
        self.request = asyncio.ensure_future(self.setup.rx.send_command(command))

    def response(self, text):
        if not self.waiting or not self.candidate:
            return
        if not text.startswith(("IRFIT:", "IRERR:")):
            return
        save = self.waiting[0]
        if text.startswith("IRFIT:") and not self.candidate.confirms(text, save):
            return  # A previous status query may be in flight.
        self.waiting = None
        self.setup.fit_busy = False
        if text.startswith("IRERR:"):
            self.report.setText(
                Message("{}{}", "Abgelehnt · ", self.setup.message.source_text)
            )
        else:
            self.setup.last_query = 0
            self.setup.clear_raw()
            self.report.setText(
                self.description()
                + (" · Gespeichert" if text.endswith(",0") else " · Im RAM")
            )
        self.update_status()

    def show_live(self):
        self.controls.hide()
        self.candidate = None
        self.loaded = False
        self.chart.show()
        self.plot.hide()
        self.fit.setText("Kurve anpassen")
        if self.mode in self.series:
            path, rows = self.series[self.mode]
            self.info.setText(Message("{} Messpunkte · {}", len(rows), path.name))
        else:
            self.info.setText(
                "Abstand eingeben und speichern. Reihenfolge frei, Wiederholungen möglich."
            )

    def new(self):
        self.series.pop(self.mode, None)
        self.show_live()
        self.update_status()

    def store(self):
        self.update_status()
        if not self.capture.isEnabled():
            return
        self.distance.interpretText()
        row = point_row(self.distance.value(), self.mode, self.setup.latest)
        try:
            if self.mode in self.series:
                path, rows = self.series[self.mode]
            else:
                ir.ROOT.mkdir(parents=True, exist_ok=True)
                prefix = "demo" if getattr(self.setup.rx, "virtual", False) else "proxi"
                name = datetime.now().strftime(
                    f"{prefix}-pegel-m{self.mode}-%Y%m%d-%H%M%S-%f.csv"
                )
                path, rows = ir.ROOT / name, []
            append_point(path, row)
        except OSError as exc:
            self.info.setText(Message("Speichern fehlgeschlagen · {}", exc))
            return
        rows.append(row)
        self.last = row[1]
        self.series[self.mode] = path, rows
        self.panel.results = path.parent
        self.panel.open_btn.setEnabled(True)
        self.show_live()
        warn = "" if row[6] and row[13] else " · ADC markiert"
        self.info.setText(
            Message(
                "✓ {} · {} cm · L {} mV · R {} mV{} · {}",
                len(rows),
                format(row[3], "g"),
                format(row[4], ".3f"),
                format(row[5], ".3f"),
                warn,
                path.name,
            )
        )
        self.update_status()

    def toggle(self):
        if not self.plot.isHidden():
            self.show_live()
        elif self.mode in self.series:
            self.render(*self.series[self.mode])
        self.update_status()

    def render(self, path, rows):
        result = []
        for i, name in enumerate(("L", "R")):
            valid = [r for r in rows if r[6 + 7 * i]]
            self.points[i].setData([r[3] for r in valid], [r[4 + i] for r in valid])
            curve = fit_points(rows, i)
            if curve is None:
                self.curves[i].clear()
                result.append(Message("{} · zwei gültige Abstände nötig", name))
            else:
                self.curves[i].setData(*curve)
                result.append(Message("{} · {} Werte", name, len(valid)))
        self.controls.show()
        self.candidate = None
        try:
            if path.name.startswith("demo-") and not getattr(
                self.setup.rx, "virtual", False
            ):
                raise ValueError("Simulation · ausschließlich lokale Auswertung")
            self.candidate = device_fit(rows)
            self.report.setText(self.description() + " · beide Sensoren")
        except ValueError as exc:
            self.report.setText(exc)
        self.chart.hide()
        self.plot.show()
        self.plot.enableAutoRange()
        self.fit.setText("Zum Live-Signal")
        self.info.setText(
            Message("{} · ", MODES[int(rows[0][2])])
            + joined("   ", result)
            + Message(" · {}", path.name)
        )

    def browse(self):
        name, _ = QFileDialog.getOpenFileName(
            self,
            tr(self, "IR-Pegel laden"),
            str(ir.ROOT),
            tr(self, "IR-Messpunkte (*.csv)"),
        )
        if not name:
            return
        try:
            path = Path(name)
            rows = read_points(path)
            self.render(path, rows)
            self.loaded = True
            self.update_status()
        except (OSError, ValueError, csv.Error) as exc:
            self.info.setText(Message("Lesefehler · {}", exc))
