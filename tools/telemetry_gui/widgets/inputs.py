"""Read-only BLE diagnostics and three dedicated keyboard actions."""

import asyncio
import time

from display_text import Message
from PyQt6.QtCore import QTimer
from PyQt6.QtWidgets import QHBoxLayout, QVBoxLayout, QWidget

from ..i18n import Label

PAD = (
    "Bereit",
    "Gerätesuche",
    "Verbinde",
    "Verschlüsselung",
    "HID-Dienst",
    "Eingabekanäle",
    "Deskriptoren",
    "Berichtskennung",
    "Kanal anmelden",
    "Warte auf Eingabe",
    "Eingaben aktiv",
    "Trenne",
)
KEY = (
    "Bereit",
    "Suche CHERRY",
    "Verbinde",
    "PIN bestätigen",
    "Tastatur prüfen",
    "Kanal anmelden",
    "Kanal angemeldet",
    "Trenne",
    "Suche vorgemerkt",
)


def parse_status(text):
    if not text.startswith("HID:"):
        return None
    try:
        parts = tuple(int(x) for x in text[4:].split(","))
    except ValueError:
        return None
    if len(parts) not in (8, 13):
        return None
    p, k, pe, ke, total, sessions, pair, keyboard = parts[:8]
    if len(parts) == 13 and (
        parts[10] not in (0, 1) or not all(0 <= v <= 0xFFFFFFFF for v in parts[8:])
    ):
        return None
    if not (
        0 <= p < len(PAD)
        and 0 <= k < len(KEY)
        and 0 <= total <= 0xFFFFFFFF
        and 0 <= sessions <= 0xFFFFFFFF
        and pair in (0, 1)
        and keyboard in (0, 1)
        and max(abs(pe), abs(ke)) <= 1024
    ):
        return None
    return parts


def line(text="", size=14, color="#b6cbda", bold=False):
    w = Label(text)
    w.setWordWrap(True)
    w.setStyleSheet(
        f"color:{color};font-size:{size}px;font-weight:{'bold' if bold else 'normal'};background:transparent"
    )
    return w


class InputLinks(QWidget):
    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.rx = window.ble_receiver
        self.active = False
        self.request = None
        root = QVBoxLayout(self)
        root.setContentsMargins(23, 20, 23, 20)
        root.setSpacing(16)
        root.addWidget(line("Eingabegeräte", 24, "#f3f9ff", True))
        self.info = line("Verbindung zu Ozzy erforderlich")
        root.addWidget(self.info)
        row = QHBoxLayout()
        root.addLayout(row)
        self.panels = []
        for title, help_text in [
            (
                "Xbox Wireless Controller",
                "Bei gespeichertem Profil nur einschalten. Für eine neue Kopplung A am micro:bit 1–2 s halten und Xbox schnell blinken lassen. Bei H die grüne A-Taste am Controller antippen. Sticks und Trigger loslassen.",
            ),
            (
                "CHERRY KW 7100 MINI BT",
                "Gespeichert? Esc kurz antippen. Zur ersten Kopplung am micro:bit zweimal kurz A drücken. Bei K auf der CHERRY Fn und die Taste eines freien Kanals F1–F3 fünf Sekunden halten. Den sechsstelligen Code von der LED-Matrix auf der CHERRY eingeben und mit Enter bestätigen.",
            ),
        ]:
            box = QWidget()
            box.setObjectName("linkCard")
            box.setStyleSheet("QWidget#linkCard{background:#122432;border-radius:10px}")
            col = QVBoxLayout(box)
            col.setContentsMargins(20, 18, 20, 18)
            col.setSpacing(12)
            name = line(title, 17, "#dbeaf3", True)
            state = line("—", 21, "#55e4ba", True)
            status = line()
            problem = line("", 13, "#ffc46c")
            self.panels.append((state, status, problem))
            for child in (name, state, status, problem):
                col.addWidget(child)
            col.addStretch()
            col.addWidget(line(help_text, 13))
            row.addWidget(box, 1)
        root.addWidget(line("Tastaturbefehle", 16, "#edf7ff", True))
        root.addWidget(
            line(
                "↑  Q / W   Vorwärts       ↓  S   Rückwärts       ←  A   Links       →  D   Rechts       Option   Langsam\n"
                "Leertaste / Esc   Stopp       F5 / ⌘R   CSV-Aufnahme       F6 / ⌘Tab   Live ↔ Radar"
            )
        )
        self.last = line(
            "Zuerst Esc antippen und loslassen. Eine Richtung je Tastendruck, maximal etwa 0,5 s.",
            14,
            "#85c9f8",
        )
        root.addWidget(self.last)
        root.addStretch()
        self.timer = QTimer(self)
        self.timer.setInterval(1100)
        self.timer.timeout.connect(self.poll)
        self.rx.text_received.connect(self.response)
        self.rx.connection_changed.connect(self.connection)

    def connection(self, enabled, name):
        self.active = enabled and not self.rx.probe and name != "Simulation"
        self.last_update = time.monotonic()
        self.available = False
        self.info.setText(
            "Lese Gerätestatus …"
            if self.active
            else "Verbindung zu Ozzy im Normalbetrieb erforderlich."
        )
        for fields in self.panels:
            for field in fields:
                field.setText("—")
        if self.active:
            self.timer.start()
        else:
            self.timer.stop()

    def poll(self):
        if not self.active or not self.isVisible():
            return
        if time.monotonic() - self.last_update > 3:
            self.info.setText(
                "Status veraltet"
                if self.available
                else "Status erfordert Firmware ab Build 27."
            )
            for fields in self.panels:
                for field in fields:
                    field.setText("—")
        if self.request is None or self.request.done():
            self.request = asyncio.ensure_future(self.rx.send_command("HID?"))

    def response(self, text):
        if not self.active:
            return
        if text in ("KBD:STOP", "KBD:REC", "KBD:VIEW"):
            if text == "KBD:STOP":
                msg = "Stopp am Proxi ausgelöst"
            elif text == "KBD:REC":
                if self.window.record_button.isEnabled():
                    self.window.record_button.click()
                msg = (
                    "CSV-Aufnahme aktiv"
                    if self.window.logger.is_logging
                    else "CSV-Aufnahme beendet"
                )
            else:
                tabs = self.window.tab_widget
                tabs.setCurrentIndex(
                    0
                    if tabs.currentWidget() == self.window.radar
                    else tabs.indexOf(self.window.radar)
                )
                msg = "Ansicht gewechselt"
            self.last.setText(Message("CHERRY · {}", msg))
            self.window.statusbar.showMessage(Message("CHERRY · {}", msg), 3500)
            return
        data = parse_status(text)
        if not data:
            return
        p, k, pe, ke, reports, sessions, pair, keyboard = data[:8]
        self.available = True
        self.last_update = time.monotonic()
        info = (
            "Virtueller Proxi"
            if getattr(self.rx, "virtual", False)
            else "Live · Status direkt vom Proxi"
        )
        key_state = KEY[k]
        key_text = "Profil gespeichert" if keyboard else "Kein gespeichertes Profil"
        key_hint = ""
        if len(data) == 13:
            accepted, invalid, released, boots, faults = data[8:]
            info += Message(
                "   ·   Starts {}   ·   Systemabstürze {}   ·   Zähler im RAM",
                boots,
                faults,
            )
            if k == 6:
                key_text = (
                    Message("{} gültige Berichte · {} verworfen\n", accepted, invalid)
                    + key_text
                )
                if released:
                    key_state = "Tastatur aktiv"
                elif invalid:
                    key_state = "Berichtsformat prüfen"
                    key_hint = (
                        "Der Proxi empfängt Daten, erkennt aber keine gültige Freigabe."
                    )
                else:
                    key_state = "Warte auf Freigabe"
                    key_hint = "Auf der CHERRY Esc kurz drücken und loslassen."
        self.info.setText(info)
        self.panels[0][0].setText(PAD[p])
        self.panels[1][0].setText(key_state)
        self.panels[0][1].setText(
            Message("{} gültige Berichte · {} Anmeldungen\n", reports, sessions)
            + ("Profil gespeichert" if pair else "Kein gespeichertes Profil")
        )
        self.panels[1][1].setText(key_text)
        problem = {
            2: "Kopplungsschlüssel fehlt. Manuell koppeln. Nach dem ersten Fehler mit A innerhalb von 90 s bestätigen.",
            258: "Kein Kontakt zur gespeicherten Adresse. Xbox einschalten.",
            -110: "Zeitüberschreitung.",
            -116: "Zeitüberschreitung.",  # Zephyr ETIMEDOUT
        }
        self.panels[0][2].setText(
            "Kanal angemeldet. Noch kein gültiger Bericht, Antrieb gesperrt."
            if p == 9
            else (
                ""
                if p in (2, 3, 4, 5, 6, 7, 8, 10)
                else problem.get(pe, Message("Letzter Status {}", pe) if pe else "")
            )
        )
        self.panels[1][2].setText(
            "Ziffern einzeln auf der CHERRY eingeben. Längere Pause vor Wiederholung. Enter bestätigt."
            if k == 3
            else key_hint
            or {
                2: "Schlüssel fehlt. Freien Kanal prüfen.",
                9: "Kopplung abgebrochen. Freien Kanal wählen und mit neuem Code wiederholen.",
                19: "Tastatur hat die Verbindung beendet.",
                -2: "Kein unterstützter Tastaturbericht gefunden.",
                -110: "Kein Treffer im Suchfenster.",
                -116: (
                    "Proxi-Kanal wählen und Esc antippen. Die Suche wiederholt sich automatisch."
                    if keyboard
                    else "Kein Treffer im Suchfenster."
                ),
                -13: "Authentifizierung fehlgeschlagen.",
            }.get(ke, Message("Letzter Status {}", ke) if ke else "")
        )
