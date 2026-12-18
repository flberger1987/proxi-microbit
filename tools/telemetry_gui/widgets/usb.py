"""Explicit USB first installation. No drive enumeration in an offline session."""

import asyncio
from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import QDialog, QVBoxLayout, QHBoxLayout, QProgressBar
from display_text import Message
import usb_install
from ..theme import dark_palette
from ..i18n import Button, CheckBox, Label, tr


class USBDialog(QDialog):
    progress = pyqtSignal(int)

    @property
    def language(self):
        return self.parent().language

    def __init__(self, window):
        super().__init__(window)
        self.setPalette(dark_palette())
        self.setWindowModality(Qt.WindowModality.WindowModal)
        self.setMinimumWidth(530)
        self.setStyleSheet("""
            QDialog { background: #101c27; } QLabel { color:#bcd0df; font-size:14px; }
            QProgressBar { background:#283d4f; height:8px; border:none; border-radius:4px; }
            QProgressBar::chunk { background:#5ce2bc; border-radius:4px; }
        """)
        root = QVBoxLayout(self)
        root.setContentsMargins(25, 23, 25, 23)
        root.setSpacing(15)

        def label(value):
            field = Label(value)
            field.setWordWrap(True)
            field.setTextFormat(Qt.TextFormat.PlainText)
            root.addWidget(field)
            return field

        title = label("Erstinstallation über USB")
        title.setStyleSheet("font-size:21px;font-weight:600;color:#edf4fa")
        label(
            "Nur für einen neuen micro:bit V2. Proxi ausschalten und den Motorstrom trennen. Nur den micro:bit mit einem USB-Datenkabel verbinden."
        )
        warning = label(
            "Das bisherige Programm wird ersetzt. Kopplungen und Kalibrierdaten können verloren gehen. Für Updates Bluetooth verwenden."
        )
        warning.setStyleSheet("color:#ffc480")
        self.image_label = label("")
        self.status = label("")
        self.status.setStyleSheet("color:#7ed1ff;font-weight:600")
        self.bar = QProgressBar()
        self.bar.setTextVisible(False)
        root.addWidget(self.bar)
        self.progress.connect(self.bar.setValue)
        self.confirm = CheckBox(
            "Motoren stromlos. Ich möchte diesen micro:bit überschreiben."
        )
        self.confirm.toggled.connect(self.update_state)
        root.addWidget(self.confirm)
        actions = QHBoxLayout()
        self.scan = Button("Erneut suchen")
        self.write = Button("Jetzt installieren")
        self.write.setProperty("primary", True)
        self.leave = Button("Schließen")
        self.scan.clicked.connect(self.refresh)
        self.write.clicked.connect(self.begin)
        self.leave.clicked.connect(self.reject)
        actions.addWidget(self.leave)
        actions.addStretch()
        actions.addWidget(self.scan)
        actions.addWidget(self.write)
        root.addLayout(actions)
        self.busy = False
        self.board = self.image = None
        for b in (self.scan, self.leave, self.write):
            b.setAutoDefault(False)
        self.update_state()

    def update_state(self):
        allowed = bool(self.board and self.image and not self.busy)
        self.confirm.setEnabled(allowed)
        self.write.setEnabled(allowed and self.confirm.isChecked())
        self.leave.setEnabled(not self.busy)
        self.scan.setEnabled(not self.busy)

    def permitted(self):
        win = self.parent()
        return (
            win.usb_button.isEnabled()
            and not win.bluetooth.job
            and not win.ble_receiver.client
            and not win.ble_receiver._running
            and not getattr(win.ble_receiver, "virtual", False)
        )

    def open_tool(self):
        if self.busy or not self.parent().usb_button.isEnabled():
            return
        self.setWindowTitle(tr(self, "Erstinstallation über USB"))
        self.open()
        self.refresh()

    def refresh(self):
        if self.busy:
            return
        self.board = self.image = None
        self.bar.setValue(0)
        self.confirm.setChecked(False)
        self.image_label.clear()
        if not self.permitted():
            self.status.setText(
                "Unter Bluetooth zuerst die Suche anhalten oder die Verbindung trennen."
            )
        else:
            try:
                self.image = usb_install.load_image()
                self.image_label.setText(
                    Message(
                        "Build {}  ·  Bootloader + Slot A  ·  SHA-256 geprüft",
                        self.image.build,
                    )
                )
                candidates = usb_install.boards()
                if len(candidates) == 1:
                    self.board = candidates[0]
                    self.status.setText(
                        Message(
                            "micro:bit V2  ·  {}  ·  Endung {}",
                            str(self.board.mount),
                            self.board.uid[-6:],
                        )
                    )
                else:
                    self.status.setText(
                        "Genau einen micro:bit V2 anschließen. Das Laufwerk MICROBIT muss sichtbar sein."
                    )
            except Exception:
                self.status.setText(
                    "Firmware oder USB-Laufwerk konnte nicht geprüft werden."
                )
        self.update_state()

    def begin(self):
        if self.busy or not self.permitted() or not self.write.isEnabled():
            return
        self.busy = True
        self.update_state()
        self.status.setText(
            "Installation läuft. Warten, bis die LED am USB-Anschluss nicht mehr blinkt."
        )
        self.task = asyncio.ensure_future(self.transfer())

    async def transfer(self):
        try:
            returned = await asyncio.to_thread(
                usb_install.install, self.board, self.image, self.progress.emit
            )
            self.status.setText(
                "Laufwerk wieder erkannt. Start am Display und anschließend per Bluetooth prüfen."
                if returned
                else "Datei übertragen. Neustart nicht bestätigt. LED und FAIL.TXT prüfen."
            )
        except RuntimeError as err:
            self.status.setText(str(err))
        except Exception:
            self.status.setText(
                "Übertragung nicht bestätigt. LED und FAIL.TXT prüfen. Kein automatischer Neuversuch."
            )
        finally:
            self.busy = False
            self.board = None
            self.confirm.setChecked(False)
            self.update_state()

    def reject(self):
        if not self.busy:
            super().reject()

    def closeEvent(self, event):
        if self.busy:
            event.ignore()
        else:
            super().closeEvent(event)
