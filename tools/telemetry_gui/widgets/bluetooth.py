"""Non-modal selector for the dashboard's single BLE client."""
import asyncio

from display_text import Message, Reading
from proxi_ble import nearby
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtWidgets import QDialog, QGridLayout, QHBoxLayout, QVBoxLayout, QWidget

from ..i18n import Button, CheckBox, Combo, Label, tr


class BluetoothDialog(QDialog):
    @property
    def language(self):
        return self.parent().language

    def __init__(self, window):
        super().__init__(window)
        self.rx = window.ble_receiver
        self.settings = window.settings
        self.enabled = False
        self.job = None
        self.busy = False
        self.online = False
        self.setMinimumWidth(580)
        self.setAttribute(Qt.WidgetAttribute.WA_WindowPropagation, True)
        self.setStyleSheet("""
            QDialog { background: #0e161e; }
            QWidget { color: #c8d8e6; font-size: 13px; }
            QWidget#measure { background: #182733; border-radius: 9px; }
            QLabel, QCheckBox { background: transparent; }
            QCheckBox { spacing: 9px; }
            QCheckBox::indicator { width: 15px; height: 15px; border: 1px solid #6b94aa;
                border-radius: 4px; background: #12222e; }
            QCheckBox::indicator:checked { background: #55e2ad; border: 2px solid #338671; }
            QPushButton, QComboBox { background: #223b4c; border: 1px solid #41627a;
                border-radius: 6px; padding: 8px 13px; }
            QPushButton:hover { background: #305870; }
            QPushButton#go { background: #55e2ad; color: #08251d; font-weight: bold; }
            QPushButton:disabled, QPushButton#go:disabled, QComboBox:disabled {
                color: #7790a1; background: #162430; border: 1px solid #243b4b; }
            QComboBox QAbstractItemView { background: #192c38; color: #e4edf4; }
        """)
        root = QVBoxLayout(self)
        root.setContentsMargins(23, 21, 23, 21)
        root.setSpacing(13)
        title = Label("Proxi · Bluetooth")
        title.setStyleSheet("font-size:22px;font-weight:bold;color:#f0f8ff")
        root.addWidget(title)
        self.status = Label("Disconnected")
        self.status.setWordWrap(True)
        self.status.setStyleSheet("color:#75cef5;font-size:15px;")
        root.addWidget(self.status)
        panel = QWidget()
        panel.setObjectName("measure")
        grid = QGridLayout(panel)
        grid.setContentsMargins(15, 14, 15, 14)
        grid.setVerticalSpacing(9)
        self.values = []
        for i, caption in enumerate(("Gespeicherter Proxi", "Suche / Verbindung / Start",
                                     "Intervall / Latenz", "Überwachung / ATT-MTU")):
            grid.addWidget(Label(caption), i, 0)
            value = Label("—")
            value.setStyleSheet("color:#edf7ff;font-weight:600;")
            self.values.append(value)
            grid.addWidget(value, i, 1)
        grid.setColumnStretch(1, 1)
        grid.setHorizontalSpacing(24)
        root.addWidget(panel)
        self.auto = CheckBox("Beim Start und nach Abbruch automatisch verbinden")
        self.auto.setChecked(self.settings.value("ble/auto", self.rx.auto_reconnect, type=bool)
                             if self.settings is not None else self.rx.auto_reconnect)
        self.saved = str(self.settings.value("ble/id", "")) if self.settings is not None else ""
        self.auto.toggled.connect(self.auto_changed)
        root.addWidget(self.auto)
        row = QHBoxLayout()
        self.connect_button = Button("Verbinden")
        self.connect_button.setObjectName("go")
        self.stop = Button("Trennen")
        self.forget = Button("Zuordnung löschen")
        for button in (self.connect_button, self.stop, self.forget):
            row.addWidget(button)
        root.addLayout(row)
        root.addSpacing(5)
        root.addWidget(Label("Proxi auswählen"))
        scan_row = QHBoxLayout()
        self.choices = Combo()
        self.choices.setMinimumWidth(260)
        self.scan = Button("Suchen")
        self.use = Button("Auswahl verbinden")
        scan_row.addWidget(self.choices, 1)
        scan_row.addWidget(self.scan)
        scan_row.addWidget(self.use)
        root.addLayout(scan_row)
        self.hint = Label("Ab Build 56 merkt sich dieser Mac die bestätigte Proxi-ID. "
                          "Die ID ist öffentlich und schützt nicht vor fremden Zugriffen.")
        self.hint.setStyleSheet("color:#99afc0;")
        self.hint.setWordWrap(True)
        root.addWidget(self.hint)
        self.connect_button.clicked.connect(lambda: self.start())
        self.stop.clicked.connect(self.pause)
        self.forget.clicked.connect(self.clear)
        self.scan.clicked.connect(self.search)
        self.use.clicked.connect(lambda: self.start(self.choices.currentData()))
        for button in self.findChildren(Button):
            button.setAutoDefault(False)
        self.rx.connection_changed.connect(self.connection)
        self.rx.link_changed.connect(self.link)
        self.rx.scan_progress.connect(self.status.setText)
        self.rx.error_occurred.connect(self.status.setText)
        self.timer = QTimer(self)
        self.timer.setInterval(3000)
        self.timer.timeout.connect(self.refresh_link)
        self.query = None
        self.update_controls()

    def enable(self, *, start=True):
        """Called only by the real dashboard, never by a simulation."""
        self.enabled = True
        self.parent().bluetooth_button.setEnabled(True)
        self.update_controls()
        if start and (self.auto.isChecked() or self.rx.address):
            self.start()
        else:
            self.rx.scan_progress.emit("Automatische Verbindung aus")

    def write(self, key, value):
        if self.settings is not None:
            self.settings.setValue(key, value)

    def auto_changed(self, on):
        self.write("ble/auto", on)
        self.rx.auto_reconnect = on
        if not on and self.job and not self.online and not self.busy:
            self.pause()
        elif on and not self.online and not self.job:
            self.start()

    def update_controls(self):
        pinned = bool(self.rx.address)
        self.values[0].setText("Startparameter" if pinned else self.saved or "—")
        self.connect_button.setText("Erneut verbinden" if self.saved else "Verbinden")
        idle = self.enabled and not self.job and not self.busy
        self.connect_button.setEnabled(idle)
        self.stop.setEnabled(bool(self.job) and not self.busy)
        self.stop.setText("Trennen" if self.online else "Anhalten")
        self.forget.setEnabled(idle and bool(self.saved) and not pinned)
        self.scan.setEnabled(idle and not pinned)
        self.choices.setEnabled(idle and not pinned)
        self.use.setEnabled(idle and not pinned and self.choices.count() > 0)

    def run(self, coro):
        self.job = asyncio.ensure_future(coro)
        self.job.add_done_callback(self.job_finished)
        self.update_controls()

    def job_finished(self, job):
        self.job = None
        self.busy = False
        if not job.cancelled() and job.exception():
            self.status.setText(str(job.exception()))
        self.update_controls()

    def start(self, selected=None):
        if not self.enabled or self.job or self.busy:
            return
        self.choices.clear()
        rx = self.rx
        rx.target = "" if rx.address else selected.key if selected else self.saved
        rx.auto_reconnect = self.auto.isChecked()
        self.run(rx.connect(selected))

    def pause(self):
        if self.job and not self.busy:
            self.rx.auto_reconnect = False
            self.status.setText("Disconnected")
            self.busy = True
            self.job.cancel()  # Bleak's async context releases the active link.
            self.update_controls()

    def clear(self):
        if self.job or self.rx.address:
            return
        self.saved = self.rx.target = ""
        self.write("ble/id", "")
        self.status.setText("Lokale Zuordnung gelöscht")
        self.update_controls()

    def search(self):
        if not self.enabled or self.rx.address or self.job:
            return
        self.choices.clear()
        self.status.setText("Scanning for Ozzy...")
        self.run(self.populate())

    async def populate(self):
        candidates = await nearby(4.0)
        candidates.sort(key=lambda p: (p.key != self.saved, -(p.rssi or -128)))
        for p in candidates:
            suffix = p.ident or p.device.address[-8:]
            strength = f"   {p.rssi} dBm" if p.rssi is not None else ""
            self.choices.addItem(f"{p.name}  ·  {suffix}{strength}", p)
        self.status.setText("Proxi auswählen" if candidates else "Ozzy not found")

    def connection(self, online, name):
        if not self.enabled:
            return
        was_online, self.online = self.online, online
        rx = self.rx
        if online:
            if rx.link and not rx.address:
                self.saved = rx.target = rx.link.ident
                self.write("ble/id", self.saved)
            self.status.setText(Message("Verbunden mit {}", name))
            if rx.times:
                self.values[1].setText("  /  ".join(f"{round(t * 1000)} ms" for t in rx.times))
            if rx.link:
                self.link(rx.link)
            else:
                self.values[2].setText("Ab Build 56")
        else:
            for field in self.values[1:]:
                field.setText("—")
            if was_online:
                self.status.setText("Disconnected")
        self.update_controls()

    def link(self, info):
        self.values[2].setText(Message("{} ms  /  {} Ereignisse",
                                       Reading(f"{info.interval_us / 1000:g}"), info.latency))
        self.values[3].setText(Message("{} ms  /  {} Byte", info.timeout_ms, info.mtu))

    def refresh_link(self):
        if (self.enabled and self.online and self.rx.link and not self.rx.probe
                and (self.query is None or self.query.done())):
            self.query = asyncio.ensure_future(self.rx.send_command("LINK?"))

    def showEvent(self, event):
        super().showEvent(event)
        self.setWindowTitle(tr(self, "Proxi · Bluetooth"))
        self.refresh_link()
        self.timer.start()

    def hideEvent(self, event):
        self.timer.stop()
        super().hideEvent(event)
