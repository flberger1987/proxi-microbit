"""BLE input pairing, live diagnostics and dedicated keyboard actions."""

import asyncio
import re
import time

from boot_report import parse_boot
from display_text import Message
from PyQt6.QtCore import QTimer, Qt
from PyQt6.QtWidgets import QHBoxLayout, QVBoxLayout, QWidget

from ..i18n import Label, Button
from ..theme import Card

PAD = (
    "Nicht verbunden",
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
    "Nicht verbunden",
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
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(10)
        self.info = line("Verbindung zu Ozzy erforderlich")
        root.addWidget(self.info)
        self.boot = line("", 13, "#85c9f8")
        self.boot.hide()
        self.boot_requests = 0
        root.addWidget(self.boot)
        row = QHBoxLayout()
        row.setSpacing(14)
        root.addLayout(row)
        self.panels = []
        self.pair_buttons = []
        self.waiting = None
        self.build = self.reserved_until = self.last_idle = 0
        self.states = (0, 0)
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
            pad = not self.panels
            box = Card(title, "input" if pad else "pid")
            row.addWidget(box, 1)
            col = box.body
            state = line("—", 22, "#66e3bd", True)
            status = line()
            problem = line("", 13, "#ffc46c")
            self.panels.append((state, status, problem))
            for child in (state, status, problem):
                col.addWidget(child)
            col.addStretch()
            instructions = line(help_text, 13)
            instructions.hide()
            help_btn = Button("Koppelhilfe")
            help_btn.setCheckable(True)
            help_btn.setObjectName("quiet")
            help_btn.toggled.connect(instructions.setVisible)
            box.head.addWidget(help_btn)
            col.addWidget(instructions)
            start = Button("Xbox koppeln" if pad else "Tastatur koppeln")
            start.setProperty("primary", True)
            start.setEnabled(False)
            start.clicked.connect(lambda _, key="X" if pad else "K": self.pair(key))
            self.pair_buttons.append(start)
            col.addWidget(start)
        self.pair_note = line(
            "Koppeln per Dashboard ab Build 57. Vorher alle Bedienelemente loslassen.",
            13,
            "#ffca88",
        )
        root.addWidget(self.pair_note)
        mapping = QHBoxLayout()
        mapping.setSpacing(14)
        root.addLayout(mapping)
        for title, glyph, keys in (
            (
                "Xbox",
                "input",
                (
                    ("Sticks", "Gehen und drehen"),
                    ("LB / RB", "90° links oder rechts"),
                    ("LB / RB halten", "Nach der Drehung gehen"),
                    ("LB + RB", "Drehung und Fahrt stoppen"),
                ),
            ),
            (
                "Tastaturbefehle",
                "pid",
                (
                    ("↑ ↓ ← →", "Gehen und drehen"),
                    ("Q / W · S · A · D", "Vor · Zurück · Links · Rechts"),
                    ("Option / Alt", "Langsam"),
                    ("Esc / Leertaste", "Stopp"),
                    ("F5 / F6", "Aufnahme / Radar"),
                ),
            ),
        ):
            panel = Card(title, glyph)
            mapping.addWidget(panel, 1)
            for key, desc in keys:
                pair = QHBoxLayout()
                keycap = line(key, 12, "#dbeaf2", True)
                keycap.setStyleSheet(
                    "color:#d7e8f4;font-size:12px;font-weight:600;"
                    "background:#213747;padding:4px 8px;border-radius:4px;"
                )
                pair.addWidget(keycap)
                details = line(desc, 13)
                details.setAlignment(
                    Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter
                )
                pair.addWidget(details, 1)
                panel.body.addLayout(pair)
            panel.body.addStretch()
        self.last = line(
            "Zuerst Esc drücken und loslassen. Richtung halten für 80 % PWM, mit Option/Alt 68 %. Loslassen stoppt sofort.",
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
        self.rx.packet_received.connect(self.motion)

    def motion(self, packet):
        self.last_idle = (
            time.monotonic()
            if not (
                packet.get("motor_linear")
                or packet.get("motor_angular")
                or packet.get("autonav_enabled")
            )
            else 0
        )
        if self.isVisible():
            self.pair_controls()

    def pair_controls(self):
        now = time.monotonic()
        pad, key = self.states
        ready = (
            self.active
            and self.available
            and not getattr(self.rx, "virtual", False)
            and self.build >= 57
            and self.waiting is None
            and now >= self.reserved_until
            and now - self.last_update < 3
            and now - self.last_idle < 1
        )
        self.pair_buttons[0].setEnabled(ready and pad in (0, 1) and key in (0, 1, 6, 8))
        self.pair_buttons[1].setEnabled(
            ready and pad in (0, 1, 10) and key in (0, 1, 8)
        )

    def pair(self, key):
        self.pair_controls()
        if not self.pair_buttons[int(key == "K")].isEnabled():
            return
        self.waiting = key
        self.reserved_until = time.monotonic() + 4
        self.pair_note.setText("Warte auf Bestätigung …")
        self.pair_controls()
        self.pair_task = asyncio.ensure_future(self._send_pair(key, self.rx.client))

    async def _send_pair(self, key, client):
        if client is not self.rx.client or not self.active:
            return
        if not await self.rx.send_command("PAIR:" + key) and client is self.rx.client:
            self.waiting = None
            self.pair_note.setText("Kopplung nicht bestätigt. Verbindung prüfen.")

    def connection(self, enabled, name):
        self.boot.hide()
        self.boot_requests = 0
        self.active = enabled and not self.rx.probe and name != "Simulation"
        self.last_update = time.monotonic()
        self.available = False
        self.waiting = None
        self.build = self.reserved_until = self.last_idle = 0
        self.pair_controls()
        self.pair_note.setText(
            "Koppeln per Dashboard ab Build 57. Vorher alle Bedienelemente loslassen."
        )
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
        if self.waiting and time.monotonic() >= self.reserved_until:
            self.waiting = None
            self.pair_note.setText("Kopplung nicht bestätigt. Verbindung prüfen.")
        self.pair_controls()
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
            self.request = asyncio.ensure_future(self._read_diagnostics())

    async def _read_diagnostics(self):
        await self.rx.send_command("HID?")
        if self.active and not self.build:
            await self.rx.send_command("VER")
        if self.active and self.boot_requests < 2:
            self.boot_requests += 1
            await self.rx.send_command("BOOT?")

    def response(self, text):
        if not self.active:
            return
        version = re.match(r"VER:1\.0\.0-ble\.(\d{1,8}),SLOT:[AB],", text)
        if version:
            self.build = int(version[1])
            self.pair_controls()
            if getattr(self.rx, "virtual", False):
                self.pair_note.setText(
                    "Simulation · Kopplung nur am echten Proxi verfügbar."
                )
            elif self.build >= 57:
                self.pair_note.setText(
                    "Nur im Stillstand koppeln. Bei gespeichertem Profil reicht normales Einschalten."
                )
            return
        if text.startswith("PAIR:") and self.waiting:
            key, self.waiting = self.waiting, None
            if text == "PAIR:OK":
                self.reserved_until = time.monotonic() + 30
                self.pair_note.setText(
                    "Suche läuft. Xbox-Pair-Taste bis zum schnellen Blinken halten. Bei H einmal Xbox-A drücken."
                    if key == "X"
                    else "Bei K auf der CHERRY Fn und einen freien Kanal F1–F3 fünf Sekunden halten. Code auf der Tastatur eingeben und Enter drücken."
                )
            else:
                self.reserved_until = 0
                self.pair_note.setText(
                    "Proxi belegt. Antrieb und Messungen stoppen und erneut versuchen."
                )
            self.pair_controls()
            return
        if text.startswith("BOOT:"):
            boot = parse_boot(text)
            if boot and boot.ready is not None and boot.advertising is not None:
                self.boot_requests = 2
                self.boot.setText(
                    Message(
                        "Ab App-Start · Betriebsbereit {} ms · BLE-Werbung {} ms · Erste Verbindung {} ms",
                        boot.ready,
                        boot.advertising,
                        boot.link if boot.link is not None else "–",
                    )
                )
                self.boot.show()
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
        if (
            self.reserved_until
            and not self.waiting
            and ((p == 10 and self.states[0] != 10) or (k == 6 and self.states[1] != 6))
        ):
            self.reserved_until = 0
            self.pair_note.setText(
                "Eingabekanal verbunden. Vor dem Fahren eine neutrale Eingabe senden."
            )
        self.states = p, k
        self.pair_controls()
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
        for channel, active, idle in (
            (0, p == 10, p == 0),
            (1, key_state == "Tastatur aktiv", k == 0),
        ):
            color = "#66e3bd" if active else "#9cb2c4" if idle else "#ffbf73"
            self.panels[channel][0].setStyleSheet(
                f"color:{color};font-size:21px;font-weight:600;"
            )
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
