# Xbox-Controller über Bluetooth Low Energy

## Zielgeräte

Ziel sind der Xbox Wireless Controller 1914 und der Bluetooth-fähige 1708 mit BLE-Firmware. [Microsoft beschreibt die BLE-Umstellung](https://news.xbox.com/en-us/2021/09/08/xbox-controller-firmware-update-rolling-out-to-insiders-starting-today/). [Bluepad32 dokumentiert die Modell- und Firmwareunterschiede](https://github.com/ricardoquesada/bluepad32/blob/main/docs/supported_gamepads.md). Die Versionsangabe 5.15 oder neuer ist ein praktischer Anhaltspunkt für einen BLE-Test. Die konkrete Modellnummer und Firmware auf dem Gerät fehlen noch. Der micro:bit nutzt hier ausschließlich BLE HID. Ältere Bluetooth-Classic-Varianten und das proprietäre Xbox-Funkprotokoll benötigen eine andere Anbindung.

## Pairing

1. Andere Gamepads abschalten. Am micro:bit im Leerlauf A etwa eine Sekunde halten. Der rotierende Punkt signalisiert die 30 Sekunden lange Suche.
2. Xbox einschalten und die kleine Pair-Taste so lange halten, bis das Logo schnell blinkt. Die Kopplung erfolgt direkt mit dem micro:bit.
3. Sticks, Trigger und Steuerkreuz in Ruhe lassen. Sobald der Eingabekanal angemeldet ist, einmal kurz die grüne A-Taste am Controller drücken und loslassen. Ab Build 26 erscheinen die Augen erst nach dem ersten gültigen Eingabebericht. Für die Motorfreigabe verlangt die Firmware zusätzlich eine Neutralstellung.
4. Zum Wechsel A eine Sekunde halten, den alten Controller ausschalten und den Vorgang wiederholen. Bis zu vier BLE-Bonds teilen sich den Speicher. Es steuert jeweils ein Gamepad. Die beiden weiteren Verbindungen sind für die Tastatur und das Dashboard vorgesehen.

Nach einem Neustart erkennt der Roboter gespeicherte Gamepads anhand der Identität und der vorhandenen Schlüssel. Nach einem Update von der alten Proxi-Firmware ist einmaliges manuelles Verbinden mit A nötig, damit die Zuordnung gespeichert wird. Manuelles Trennen stoppt die automatische Suche bis zur nächsten Kopplung oder zum Neustart.

### Fehlersuche über USB

Für die normale Überprüfung das Dashboard schließen und `.venv/bin/python tests/xbox_check.py` ausführen. Das Programm fragt über BLE den Gamepad- und Motorstatus von Ozzy ab. Der Wechsel zurück zu einer BLE-Sitzung lässt den seriellen USB-Port geschlossen. Es werden keine Fahrbefehle übertragen.

**Nur für die Detaildiagnose** auf dem aufgebockten Gerät kann `.venv/bin/python tests/xbox_check.py --usb` das serielle Protokoll mit 115200 Baud mitlesen. Die USB-Ausgabe zeigt mehr Details zur Verschlüsselung und zum HID-Bericht. Beim Schließen des seriellen Monitors auf diesem Mac wurde der Neustart reproduziert. Die vom Board gemeldete Laufzeit sank von 548 auf zehn Sekunden, der BLE-Link brach unmittelbar ab. Das genaue Verhalten des Schnittstellenchips bleibt offen.

Beim langen Druck auf A beginnt der Eintrag `HID: Scan manual result=0` die Suche. `Candidate Xbox` bestätigt die Erkennung, `Connection status=0` den Funklink. Erst nach `Security level=2 error=0` oder einer höheren Stufe, erfolgreichem Prüfen der Report Reference und `HID: Subscribed` (bei Build 25 noch `HID: Ready`) ist der Eingabekanal angemeldet. Ein gültiger Eingabebericht erscheint als `First valid input`. Für die Fahrt bleibt eine Neutralstellung erforderlich.

Beim Test mit Build 23 fand der Proxi den Xbox Wireless Controller und meldete danach Security-Fehler 2. In [Zephyrs Fehlerliste](https://docs.zephyrproject.org/latest/doxygen/html/group__bt__conn.html) steht dieser Wert für `BT_SECURITY_ERR_PIN_OR_KEY_MISSING`. Damit fehlt für diese Verbindung ein verwendbarer Schlüssel. Der Fehler allein zeigt nicht, auf welcher Seite der Schlüssel fehlt. Er entsteht vor der HID-Auswertung.

Ab **Build 25** kann der micro:bit eine fehlgeschlagene Xbox-Kopplung gezielt erneuern. Den Proxi zum Testen so aufbocken, dass die Beine frei laufen. Andere Gamepads abschalten. Xbox in den Kopplungsmodus bringen, auf schnelles Blinken achten und am micro:bit nur A für ein bis zwei Sekunden halten. Bei erfolgreicher Verbindung nichts weiter drücken.

Wenn der erste manuelle Versuch mit Fehler 2 und einer vorhandenen Kopplung scheitert, zeigt das Protokoll `Xbox key missing`. **Nur in diesem Fall** bei wieder sichtbarem Herz innerhalb von 90 Sekunden erneut A für ein bis zwei Sekunden halten. Der zweite Tastendruck entfernt gezielt den alten Eintrag für das betroffene Xbox-Gerät. Der anschließende Suchlauf akzeptiert nur diesen Controller. Das ist auch bei alten Verknüpfungen aus früheren Firmwareständen möglich. Fehlt im Protokoll diese Meldung, zunächst Ursache und Sicherheitsstatus prüfen.

Automatische Wiederverbindungen entfernen keine Schlüssel. Nach einer erfolgreichen Kopplung und einem gültigen Eingabebericht speichert die Firmware das Controllerprofil. Beim Wechsel von einer alten Firmware, die dieses Profil noch nicht angelegt hat, den ersten Verbindungsversuch manuell mit A starten.

### Ergebnis am angeschlossenen Proxi

Der reale Versuch mit Build 25 bestätigte die gezielte Erneuerung. Im Protokoll folgten `Security level=2 error=0`, die Report Reference 01 01 und der Eingabekanal 0x001e. Nach dem erneuten Verbindungsaufbau dauerte es rund 119 Sekunden vom Abonnement bis zum ersten bestätigten 16-Byte-Bericht. Erst dann wurde das Profil gespeichert. Das Xbox-Logo leuchtete dauerhaft und Proxi reagierte auf die grüne A-Taste. Der Grund für die Verzögerung ist offen. Der Wert stammt aus einem einzelnen Versuch.

Nach einem Neustart mit Build 25 blieb das Xbox-Profil erhalten. Die automatische Suche lief, konnte aber keine neue Sitzung herstellen. Für die erneute Kopplung aktiviert Build 26 die BLE-Privatsphäre mit Austausch der Identitätsdaten und fordert für Xbox ein Verbindungsintervall von 8,75 bis 11,25 ms an. Im Wartezustand wurden 11,25 ms beobachtet. Beim Empfang der ersten gültigen Eingaben betrug das Intervall 7,5 ms. Seit Build 27 fordert der Proxi direkt 7,5 ms an und liest die HID-Report-Map, sofern vorhanden. Die [Hinweise von xpadneo](https://atar-axis.github.io/xpadneo/) beschreiben das beobachtete schnelle Blinken trotz Verschlüsselung. Der Proxi unterscheidet nun das Abonnement vom ersten verwertbaren Bericht. Bis dahin bleiben die Motoren gesperrt.

Bei automatischer Wiederverbindung nach acht Sekunden ohne Treffer versucht die Firmware, eine gespeicherte Xbox-Identität direkt zu erreichen. Sie akzeptiert dafür nur zuvor bestätigte Profile mit noch vorhandenem BLE-Schlüssel. Ein Timeout mit `Connection status=2` bei einem solchen Direktversuch ist von einem Verschlüsselungsfehler `Security level=1 error=2` zu unterscheiden. Zur normalen Wiederverbindung den Controller nur einschalten. Die Pair-Taste ist der erneuten Kopplung vorbehalten.

**Vorsicht beim Löschen.** A und B gleichzeitig fünf Sekunden im Leerlauf entfernt alle von dieser Firmware erkannten Gamepad-Kopplungen. Unbekannte ältere Einträge bleiben erhalten. Für eine einzelne Xbox bei Fehler 2 ist die gezielte Erneuerung vorzuziehen. Nicht pauschal den Flash löschen.

## CHERRY KW 7100 MINI BT und Xbox gleichzeitig

Der Proxi stellt drei BLE-Verbindungen bereit. Zwei davon dienen als Zentralgerät für Xbox und CHERRY. Die dritte verbindet Ozzy mit dem Mac. Die drei Kanäle der CHERRY sind Speicherplätze für verschiedene Zielgeräte. Der ausgewählte Kanal bestimmt, wohin die Tastatur ihre Tasten sendet.

1. Proxi vor dem Koppeln aufbocken und die Bedienelemente der Xbox loslassen. Im Dashboard **Eingaben** öffnen. Das Anmelden der Tastatur erfordert keinen laufenden Mac.
2. Am micro:bit **zweimal kurz A tippen**. Die beiden Loslassereignisse dürfen höchstens 500 ms auseinanderliegen. Der Proxi stoppt die Motoren. **K** zeigt die Suche an. Langes Halten von A steuert dagegen das Gamepad.
3. Auf der Tastatur **Fn und eine freie Kanaltaste F1, F2 oder F3 etwa fünf Sekunden** gemeinsam halten. Ein bereits für den Mac verwendeter Kanal soll erhalten bleiben. [Anleitung von CHERRY](https://www.cherry.de/de-de/produkt/kw-7100-mini-bt/downloads)
4. Den sechsstelligen Code von der LED-Matrix direkt auf der CHERRY eingeben, einschließlich führender Nullen. Mit Enter bestätigen. Jede Ziffer steht 1,6 Sekunden, zwischen zwei Ziffern bleibt die Matrix 300 ms dunkel. Nach der letzten Ziffer folgt eine Pause von 2,5 Sekunden. Dann wiederholt sich die Anzeige. Nach einem Timeout neu beginnen. B am micro:bit bricht die Suche ab.
5. Die Seite **Eingaben** zeigt für beide Geräte getrennt den Zustand an. Nach der ersten Anmeldung kurz Esc auf der Tastatur drücken und loslassen. Falls nötig die grüne A-Taste am Controller antippen und wieder loslassen, damit ein neutraler Bericht ankommt.

| Eingabe | Wirkung |
|---|---|
| ↑, Q oder W | Vorwärts |
| ↓ oder S | Rückwärts |
| ← oder A | Nach links drehen |
| → oder D | Nach rechts drehen |
| Option/Alt zusammen mit einer Richtung | Langsamer bewegen |
| Leertaste oder Esc | Vortrieb, Drehung und Automatik lokal stoppen. Solange die Taste gehalten wird, bleibt der Antrieb gesperrt. |
| F5 oder Command + R | CSV-Aufnahme im verbundenen Dashboard starten oder beenden |
| F6 oder Command + Tab | Im verbundenen Dashboard zwischen Live-Ansicht und IR-Radar wechseln |

**Ansteuerung ab Build 35.** Die Tastenbefehle für den Geh- und den Drehmotor erzeugen 88 % PWM. Bei vorher gedrückter Option- oder Alt-Taste sind es 68 %. Die Firmware beendet den Impuls beim Loslassen oder nach 450 ms zuzüglich höchstens eines regulären 50-ms-Zyklus. Die Ansteuerung ist zeitgesteuert. Es gibt keinen Geber, der die mechanische Schrittphase zurückmeldet. Ab Build 36 wählen Teilen und Menü die [Tanzfolgen](tanzmodus.md) aus und starten sie.

**Zum ersten Test aufbocken.** Die Fahrbefehle wirken direkt am Gerät und entsprechen einer manuellen Bedienung ohne automatische Hinderniskontrolle. Pro Tastendruck ist genau eine Richtung zulässig. Loslassen, eine widersprüchliche Eingabe, der Abbruch der Tastaturverbindung oder spätestens etwa 0,5 Sekunden stoppen den Tastaturbefehl. Für eine weitere Bewegung die Taste loslassen und erneut drücken. Während Xbox-Stick oder Trigger betätigt sind, hat das Gamepad Vorrang. Der Wechsel im laufenden Tastaturbefehl stoppt zuerst. Beim Ausfall der Xbox endet jede laufende Fahrt. Die Tastatur kann nach erneuter Neutralstellung auch allein kurze Schritte anfordern.

Buchstaben dienen auf dem Proxi-Kanal als echte Fahrbefehle. Vor dem Schreiben am Mac unbedingt den Mac-Kanal auswählen. Auf der Tastatur wird Command als GUI-Modifikator und Option als Alt ausgewertet. Falls die Tastatur Medienfunktionen sendet, für F5 und F6 die Funktionstastenebene wählen. Texte und Kopplungscodes werden nicht an das Dashboard weitergeleitet oder aufgezeichnet.

**Wiederverbindung.** Beide Geräte normal einschalten und bei der CHERRY den Kanal des Proxi wählen. Im Hintergrund werden bekannte Geräte nur mit vorhandener Kopplung angenommen. Die Suchläufe sind zeitlich getrennt. Bestehende Benachrichtigungen beider Geräte laufen parallel. H bedeutet, dass der Eingabekanal der Xbox angemeldet ist und der erste gültige Bericht noch aussteht. Erst danach erscheinen die Augen. Während H angezeigt wird, wartet auch die Tastaturfahrt auf die Xbox. Bei ruhenden Sticks und Triggern einmal die grüne A-Taste am Controller antippen. Bei Verbindungsfehlern zeigt der Reiter **Eingaben** den letzten Status an.

Die CHERRY besitzt einen eigenen authentifizierten Verbindungsaufbau mit Passkey-Anzeige und eigene GATT-Handles. Die Firmware liest zuerst die Report Map und wählt über die Report Reference den passenden Eingabekanal mit sechs Tastencodes. Das Boot-Keyboard-Protokoll dient als Ausweichmöglichkeit. Das Dashboard unterscheidet den angemeldeten Kanal von der ersten gültigen Freigabe. Die Zähler gültiger und verworfener Berichte gelten für die jeweilige Verbindung. Andere Berichte und ungültige Längen werden nicht als Befehle ausgewertet.

### Neustarts und Diagnose

Unter **Eingaben** zeigt die Firmware ab Build 30 Starts und vom Fehlerhandler erfasste Abstürze an. Die Zähler liegen im RAM und können bei einem Stromausfall oder Firmwarewechsel verloren gehen. Eine unterbrochene Telemetrie allein beweist keinen Neustart. Der Fehlerhandler speichert bei einer Ausnahme im RAM zusätzlich Grund, Programmadresse und Rücksprungadresse zur lokalen Diagnose mit dem passenden ELF. Es werden keine Eingaben gespeichert.

Der beobachtete Fehler im Nordic-Funkcontroller entspricht [Zephyr #106450](https://github.com/zephyrproject-rtos/zephyr/issues/106450). Der Build wendet die [Timer-Korrektur #108980](https://github.com/zephyrproject-rtos/zephyr/pull/108980) nur auf die bekannte Quelldatei aus NCS 3.4.2 und die betroffene Konfiguration an. Die Kopie liegt im Build-Verzeichnis. Das installierte SDK bleibt unverändert. Beim SDK-Wechsel den CMake-Hinweis und die tatsächliche Quelldatei in compile_commands.json prüfen.


## Was die Firmware prüft

- Beim manuellen Scan werden vollständige und passend gekürzte Xbox-Namen erkannt. Eine Scan-Antwort muss zu einer zuvor gesehenen verbindbaren Adresse passen. Ein Name allein beweist die Geräteidentität nicht.
- Die HID-Suche beginnt nach Verschlüsselung ab Zephyr Level 2. Der Controller verwendet kein Display zur Bestätigung eines Zahlencodes. Die Verbindung bietet damit keinen belegten Schutz gegen aktives Einschleusen während der Erstkopplung.
- Innerhalb des HID-Diensts 0x1812 werden meldende Report-Charakteristiken 0x2A4D untersucht. Die Report Reference 0x2908 muss für Xbox die Bytes 01 01 liefern. Nur der zugehörige CCC-Deskriptor 0x2902 wird beschrieben. Der [Zephyr-Rückruf für das Abonnement](https://docs.zephyrproject.org/latest/doxygen/html/structbt__gatt__subscribe__params.html) bestätigt den Abschluss.
- Für Xbox erwartet der Parser 16 Nutzbytes oder 17 Bytes mit vorangestellter ID 01. Ein Low-Byte von 01 im 16-Byte-Format bleibt erhalten. Der Controller-Typ stammt aus der Verbindung. Ein neuer Controller übernimmt keine frühere Parserentscheidung.

| Bytes ohne ID | Bedeutung |
|---|---|
| 0–7 | LX, LY, RX, RY, je 16 Bit Little Endian, Mitte 32768, oben hat kleinere Y-Werte |
| 8–11 | LT und RT, je 10 Bit in einem 16-Bit-Feld |
| 12 | 0 neutral, 1 oben, 3 rechts, 5 unten, 7 links |
| 13 | A, B, X, Y, LB, RB auf Bits 0, 1, 3, 4, 6, 7 |
| 14 | View, Menu, Xbox, L3, R3 auf Bits 2 bis 6 |
| 15 | Bit 0 für Share bei passenden Modellen |

Der [Vergleich mit einem unabhängigen BLE-Projekt](https://github.com/rear16/ESP32-XboxBLE) stützt diese Zuordnung. Der im Repository dokumentierte Ruhewert des Modells 1914 ist jetzt ein Testvektor in `tests/test_core.c`.

```text
91 7e 57 80 60 82 50 85 00 00 00 00 00 00 00 00
```

## Test am Roboter

Zuerst aufgebockt prüfen. Nach dem Koppeln beide Sticks und Trigger einzeln bewegen. Bei gedrücktem LB und RB dürfen auch Steuerkreuzbefehle keine Bewegung starten. Dann mit aktivem Dashboard ausschalten, wiederverbinden und nacheinander zwei Controller testen. Modell, Firmwarestand, HID-Handle und etwaige Abbrüche aus der seriellen Ausgabe festhalten. Ein gültiger Test schließt den Neustart des micro:bit und die erneute Steuerung nach Neutralstellung ein.
