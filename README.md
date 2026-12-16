# ProxiMicro · Kosmos Proxi mit micro:bit V2

Die Zephyr-Firmware steuert Geh- und Drehmotor des Hexapods per BLE-Gamepad. Die CHERRY KW 7100 MINI BT und das Telemetrie-Dashboard können jeweils einen eigenen BLE-Kanal nutzen. Der Proxi meldet sich am Mac als **Ozzy**. Die automatische Navigation kombiniert zwei IR-Reflexionssensoren mit Beschleunigungssensor und Kompass.

**Build 1.0.0-ble.38** wurde für `bbc_microbit_v2` gebaut. Die Tests umfassen das Gerät im Stillstand und den virtuellen Proxi. Die reale Bremsstrecke und die Entfernungskennlinien sind noch zu vermessen.

## Start

Der Proxi wartet vor der Eingabefreigabe auf einen gültigen HID-Bericht, versucht auch die gespeicherte Xbox-Adresse direkt und unterstützt das gezielte Erneuern eines fehlenden Xbox-Schlüssels. Bei `HID: Xbox key missing` im USB-Protokoll kann nach Rückkehr zum Herz innerhalb von 90 Sekunden ein zweiter langer Druck auf A ausschließlich die betroffene Kopplung entfernen und neu aufbauen. Bei bestehender Verbindung trennt ein langer Druck auf A das Gamepad.

1. Im Projektverzeichnis mit `./imu_orientation/firmware/build_ncs.sh` kompilieren. Das Skript überprüft Größe, Startadressen, Versionskennung und HEX-Inhalt. Es programmiert kein Gerät.
2. Für den ersten Hardwaretest die Beine frei bewegen lassen und die Front beim Einschalten etwa zwei Sekunden freihalten. Nach einem Wechsel auf diese Firmware **B drei Sekunden halten** und den ausgeschalteten Antrieb während der Kalibrierung ruhig um alle drei Achsen drehen. Nach etwa 30 Sekunden zeigt ein Haken eine gespeicherte Kalibrierung an. Ein X meldet unzureichende Achsenabdeckung oder einen Speicherfehler. Alte Kalibrierdaten der Version 2 werden wegen der geänderten Offsetkorrektur ignoriert.
3. Am micro:bit **A eine Sekunde halten**. Während der Punkt kreist, am eingeschalteten Xbox-Controller die Pair-Taste bis zum schnellen Blinken halten. Sticks, Trigger und Steuerkreuz in Ruheposition lassen. Zum Test die grüne A-Taste am Controller kurz drücken und loslassen. Die Augen bestätigen einen gültigen HID-Eingabebericht. [Pairing und Fehlersuche](docs/hardware/xbox-controller-ble-hid.md)
4. Für das Dashboard `./start_dashboard.sh` aus dem Projektverzeichnis ausführen. Der Reiter **IR · P12** zeigt die Rohreflexion im Normalbetrieb und führt im Messmodus durch den [Vergleich der Modulationsfrequenzen](docs/hardware/kosmos-proxi.md#einschwingzeit-und-modulation-an-p12).

| Eingabe | Funktion |
|---|---|
| Nur A beim Einschalten bis zum I halten | P12-Messmodus ohne Antrieb starten. Ohne Taste neu starten für den normalen Betrieb |
| Teilen / Menü zweimal | Tanzfolge wechseln / starten. Einmal Menü während eines Tanzes stoppt. |
| Linker oder rechter Stick vertikal | Vorwärts und rückwärts, links hat Vorrang |
| LT / RT | Nach links / rechts drehen |
| Steuerkreuz ↑ | Automatik im Stillstand starten oder nach einer Blockade bzw. einem Rundscan neu prüfen |
| View halten und Steuerkreuz ↑ drücken | 360°-Rundscan mit Drehmotor, ohne Vortrieb. Am Ende hält Proxi in der Ausgangsrichtung an |
| Steuerkreuz links / rechts / unten | Während der Kurshaltung 90° links / rechts oder 180° drehen und erneut prüfen |
| Stick vertikal oder Trigger | Manuelle Steuerung übernehmen |
| B am micro:bit, LB + RB oder beide Sticktasten | Bewegung und Automatik stoppen. Erneute Freigabe über Neutralstellung |
| A eine Sekunde | Im Leerlauf koppeln, während der Suche abbrechen, bei Verbindung trennen |
| A + B fünf Sekunden im Leerlauf | Alle von dieser Version erkannten Gamepad-Kopplungen löschen |

Bei über 750 ms ohne neuen Motorbefehl wird der letzte Bewegungsbefehl zurückgesetzt. Die Automatik erzeugt eigene Befehle und endet bei erkanntem Verbindungsverlust oder bei über 250 ms ohne gültigen Kurs- oder IR-Wert. Bei einem Controller, der nur Änderungen sendet, kann der Zeitablauf auch eine gehaltene Stickposition stoppen. Das ist am konkreten Modell zu prüfen.

## Xbox und CHERRY

Bei gespeichertem Xbox-Profil den Controller normal einschalten. **H** bedeutet, dass die Verschlüsselung steht und noch der erste passende Eingabebericht fehlt. Die Augen bestätigen einen gültigen Bericht. Der Reiter **Eingaben** trennt Suche, Funkverbindung, Verschlüsselung und Eingabebereitschaft.

Für die erste Kopplung der **CHERRY KW 7100 MINI BT** zweimal kurz A am micro:bit tippen. Bei **K** auf der CHERRY Fn und die Taste eines freien Kanals F1–F3 fünf Sekunden halten. Den sechsstelligen Code auf der CHERRY eingeben und Enter drücken. Jede Ziffer steht 1,6 Sekunden. Die Anzeige wiederholt sich nach einer Pause von 2,5 Sekunden, solange die Kopplung offen ist. Bei gespeichertem Profil den Proxi-Kanal wählen. Esc drücken und loslassen. Im Reiter **Eingaben** die Zahl gültiger Berichte und die Freigabe prüfen. Mit Pfeiltasten oder Q/W, A, S, D bewegt sich Proxi in kurzen Schritten. Build 35 verwendet dafür 88 % PWM und mit Option 68 %. Die Bewegung endet beim Loslassen oder spätestens nach etwa einer halben Sekunde. Leertaste oder Esc stoppen ebenfalls. Vor dem Schreiben am Mac den Tastaturkanal wechseln. [Anleitung und Tastenbelegung](docs/hardware/xbox-controller-ble-hid.md#cherry-kw-7100-mini-bt-und-xbox-gleichzeitig)

## Tanzmodus

Ab Build 42 stehen im Reiter **Tanz** zusätzlich **Freilauf**, **Kehrtwende** und **Zielkurs** zur Wahl. Der Proxi regelt den Winkel und spielt die Melodie selbst. Während der echten Fahrt bleibt der Mac stumm. Die Stereofassung ist über Vorschau und Simulation verfügbar. Mit verbundener, ruhender Xbox **Am Proxi starten** anklicken und bei freier Fläche bestätigen. Alternativ zweimal Menü an der Xbox drücken. **Vorschau am Mac** bewegt den Roboter nicht. Der Reiter muss geöffnet bleiben. Der Mac speichert die Messwerte unter `messungen/tanz/`. Für die Drehregelung ist Bodenkontakt nötig. Vorne mindestens 40 cm sowie nach hinten und zu Kanten ausreichend Platz lassen. Für einen Test ohne Hardware im virtuellen Dashboard **Freie Fläche** auswählen und **Virtuell starten** drücken.

### Drei eigenständige Folgen

Mit **Teilen** zwischen Pendel, Doppelbeat und Orbit wechseln. Alternativ im Reiter **Tanz** eine Folge auswählen. Den Start im Dashboard bestätigen oder **zweimal Menü ☰ innerhalb von 0,6 Sekunden** an der Xbox drücken. Build 38 spielt 19 bis 21 Sekunden pro Folge. Pendel bleibt auf der Stelle und benötigt mehr als 25 cm Platz. Doppelbeat und Orbit enthalten jeweils zwei kurze Schrittpaare vor und zurück und erfordern vor beiden Sensoren mindestens 40 cm freien Raum. Hinten hat der Proxi keine Sensoren. Hinter ihm Platz lassen, Sticks und Trigger loslassen und Abstand zu Kanten halten. Zum Stoppen einmal Menü, **B am micro:bit** oder im Dashboard **Tanz stoppen** drücken. Die lokale Vorschau spielt Musik und LED-Bilder am Mac. Die sechs Motoraufnahmen lassen sich dabei zuschalten. [Anleitung und alle Choreografien](docs/hardware/tanzmodus.md)

## Infrarot im Dashboard

**Live** und **IR · P12 → Live-Signal** zeigen je Sensor den Reflexionspegel in mV und die im Proxi gefilterte Entfernung in cm. Ein Stern kennzeichnet die Messgrenze der aktiven Kurve. Ein Strich steht für einen fehlenden oder veralteten Abstand. Der cm-Wert ist unabhängig vom manuell eingegebenen Abstand der Messreihe.

**IR · P12 → Live-Signal** ist die freie Messreihe. Beliebigen Abstand in Zentimetern eingeben und **Pegel speichern** drücken. Pro Klick werden die beiden angezeigten Reflexionen und die ADC-Daten des jüngsten Messpaars sofort in einer CSV unter `messungen/ir/` abgelegt. Abstand und Reihenfolge sind frei. Weitere Klicks am gleichen Abstand liefern Wiederholungen. **Kurve anpassen** zeichnet erst auf Wunsch je eine Kurve für links und rechts. **Laden** öffnet eine frühere CSV. **Neue Reihe** lässt die bisherige Datei auf dem Mac.

**Kurven auf den Proxi übertragen.** Eine passende CSV unter **IR · P12 → Live-Signal → Laden** öffnen oder eine neue Reihe mit **Kurve anpassen** auswerten. Im Stillstand **Auf Proxi testen** wählen. Das aktiviert beide Tabellen und den zugehörigen Pulsmodus im RAM. Nach einer Gegenprobe **Dauerhaft speichern** wählen. Die Anzeige nennt Bereich und Speicherstatus. Build 34 unterstützt bis zu 3.600 mV und verwendet die Kennlinien auch für die Navigation. Eine solche Tabelle enthält je Sensor 17 Stützstellen. Eine Messung am oberen Entfernungsende kann ebenso für ein schwaches Echo stehen.

**Live** und **IR · P12 → Live-Signal** bieten die vier Verfahren direkt an. Im Stillstand eine Taste anklicken. Die grüne Markierung folgt der Bestätigung des Geräts. Jeweils ein oder vier Pulse mit 200 oder 800 µs Wartezeit pro Phase stehen zur Wahl. Beide LEDs schalten gemeinsam. Für einen Vergleich die Karte entfernen, etwa zwei Sekunden warten und **Leerwert merken** drücken. Dann dieselbe Karte im gleichen Abstand einsetzen und Δ links und rechts vergleichen. Für jeden Modus einen eigenen Leerwert aufnehmen. Ein Wechsel speichert nichts im Flash. Die Testwerte bleiben im Dashboard bis zum Trennen der Verbindung.

**IR · P12 → Geräteprofil · 10–55 cm** bietet im Normalbetrieb vier Pulsverfahren und eine geführte Aufnahme beider Kennlinien. Die Auswahl ist erst nach der Rückmeldung vom Gerät aktiv. Messpunkte, Gegenprobe, RAM-Test und dauerhaftes Speichern sind getrennte Schritte. Für einzelne präzise Frequenzen im P12-Messmodus mit gedrücktem A einschalten. [Anleitung für die IR-Kennlinien](docs/hardware/kosmos-proxi.md#ir-kalibrierung-und-modulation)

## Virtueller Proxi

Auf dem eingerichteten Mac im Projektordner `./start_dashboard.sh --virtual-proxi` ausführen. Beim ersten Start aus einer Kopie die Python-Umgebung wie unter „Bauen und prüfen“ einrichten. Ein C-Compiler und POSIX-Threads werden benötigt. Die Simulation startet einen lokalen Prozess ohne Bluetooth-Scan und ohne Hardwarezugriff. Alle Zustände liegen in dessen RAM. Das Schließen beendet ihn.

1. **Rechts frei** wählen und **Erkunden** drücken. Der Reiter **IR-Radar** zeigt die Messungen und die ausgewählte Lücke. Im Reiter **Testfeld** sind die Hindernisse, der tatsächliche Weg im Modell und beide IR-Werte zu sehen. Die Firmware erhält keine Modellkoordinaten.
2. **Pause** hält die virtuelle Zeit an. Mit **+ 50 ms** jeweils einen Messzeitraum weitergehen. **Weiter** setzt die Zeit mit dem eingestellten Faktor 1× bis 8× fort. Die Zeitbeschleunigung hängt von der Leistung des Mac ab. **Stopp** betätigt den virtuellen Taster B. **Neu** oder ein Wechsel des Testfelds setzt den virtuellen Proxi zurück und beendet eine laufende Aufnahme.
3. **Rundscan** löst View + ↑ aus. Dabei dreht der Roboter ohne Vortrieb. Während der Drehung **Drehmotor blockiert** einstellen. Proxi sollte den fehlenden Fortschritt erkennen, die PWM auf null setzen und blockiert bleiben. Nach dem Aufheben der Störung bewusst neu starten.
4. Zum Vergleich zwischen **Controller getrennt** und **Telemetrie getrennt** umschalten. Der Verlust des Gamepads beendet die Automatik. Bei Verlust des Dashboards kann der Proxi autonom weiterlaufen. Die Position im Testfeld bleibt als unabhängige Gegenprobe verfügbar.
5. Mit **Wand** und **Dunkle Wand** unter sonst gleichen Bedingungen testen. Der zweite Fall ist ein absichtlicher Grenzfall. Ein schwaches Echo kann einen Kontakt verursachen. Die Kontaktzahl und der tatsächliche Weg stehen in der Statuszeile. Die synthetische Umgebung ersetzt keine Messung der realen IR-Kennlinie.

**Modellannahmen.** Das C-Programm führt die Firmware-Threads nacheinander bis zum nächsten Wartepunkt aus. Ein virtueller Zeitgeber weckt sie passend zur Verzögerung, Priorität und Warteschlange auf. Simuliert werden Xbox-HID-Berichte, BLE-Ereignisse und NUS-Pakete, ADC mit Hell-Dunkel-Abtastung an P12, IMU, PWM, Lautsprecher und Flash. Die Wirkung der beiden Motoren folgt einem verzögerten Modell. Für den Kollisionskörper gelten 80 mm Radius, für die beiden Sichtachsen ±3° und für die dunkle Wand 3,5 % der normalen Reflexion. Das sind Testannahmen. Simulierte CPU- und Stackwerte sind keine Messungen auf dem Gerät. Der Ablauf deckt deterministische Reihenfolgen ab. Interrupt-Timing, elektrische Lasten, reale Funkstörungen und der separate P12-Hochgeschwindigkeitsmodus bleiben Hardwaretests vorbehalten.

### Automatische Tests

```bash
./tests/run.sh
.venv/bin/python -m unittest discover -s tests -p 'test_*.py'
.venv/bin/python tools/virtual_proxi.py --scene 2 --seconds 32 --seed 1
.venv/bin/python tests/hardware_check.py
```

Der letzte Befehl läuft standardmäßig am virtuellen Proxi. Für eine Prüfung am echten, stillstehenden Proxi das Dashboard schließen, den Controller trennen, die Firmware normal starten und `.venv/bin/python tests/hardware_check.py --device "<BLE-ID>"` verwenden. Der Test liest Version, IRADC, Telemetrie und Radar über drei Sekunden. Er sendet keine Fahr- oder Updatebefehle. Bei aktivem Antrieb oder fehlenden Sensordaten bricht er mit einer Fehlermeldung ab.

Nach dem NCS-Build auf macOS können zusätzlich die beiden erzeugten Slotdateien durch den echten Uploader in ein temporäres Flash-Abbild übertragen und die Testabdeckung gemessen werden. Diese Befehle programmieren kein Gerät.

```bash
uv pip install --python .venv/bin/python -r tests/requirements.txt
.venv/bin/python tests/check_images.py
.venv/bin/python tests/check_coverage.py --check
```

Die Messung verwendet Xcodes LLVM-Werkzeuge und coverage.py. Die Ergebnisse liegen unter `build/coverage/`. `--check` prüft die Zeilenabdeckung mit 80 % für Firmware und Telemetrie sowie 95 % für `nav_core.c`, `autonomous_nav.c` und `motor_driver.c`. Fehlende ARM-Module zählen mit null Treffern. Der separate Bootloader und SDK-Code gehören nicht zum Nenner. Die Analyse ist eine Hostmessung. Die 4.096 reproduzierbaren Zufallsfälle in `tests/test_terrain.c` prüfen den Planer anhand unabhängiger Sektordaten bis zur ersten Freigabe oder zum Halt. Die vollständige Kette prüft `tests/test_virtual.py` mit ausgewählten geometrischen Testfeldern.

## Navigation und IR-Radar

Ab Build **1.0.0-ble.4** berechnet Proxi die lokale Karte und alle Fahrentscheidungen selbst. Für die Offline-Vorschau mit acht synthetischen Umgebungen und dem C-Code der Firmware genügt auf dem eingerichteten Mac `./start_dashboard.sh --radar-demo`. Mit **Entscheidung** zur ersten Richtungswahl oder zum Stopp springen.

Auf dem echten Proxi ohne gedrückte Taste starten, den Kompass kalibrieren und die Stoppfunktion prüfen. Auf einem beaufsichtigten, ebenen Boden mit Platz für die Beine zunächst nur **View + ↑** testen. Unter `./start_dashboard.sh` den Reiter **IR-Radar** öffnen. Das Dashboard liest die Karte und steuert keine Motoren. **B am micro:bit** stoppt die Bewegung. Die Xbox-Taste B spielt einen Klang ab.

- Bei freier Sicht beginnt Proxi mit einem langsamen Probeschritt. An einem Hindernis prüft er sieben Richtungen von −60° bis +60° und erweitert die Suche bei Bedarf auf 18 Sektoren zu je 20°. Nach jeder Drehung wartet er auf Ruhe und vier neue Messpaare. Für die Auswahl eines Durchgangs müssen mindestens drei benachbarte Sektoren stabil und frei erscheinen. Die Mitte wird vor dem Anlaufen erneut geprüft.
- Rot bedeutet höchstens 25 cm, Gelb Vorsicht und Grün mindestens 40 cm. Grau bleibt unbekannt. Die beiden hellen Quadrate zeigen die aktuellen IR-Werte. Die linke Seite hat positive Winkel. **Fahrtrichtung oben** dreht die Ansicht mit Proxi. Beim Losgehen wird die Karte zur Orientierung noch bis zu zehn Sekunden eingeblendet. Eine neue Suche beginnt mit leeren Sektoren.
- Bei fehlenden Sensordaten, blockierter Drehung, Zeitüberschreitung oder erfolgloser Suche bleibt Proxi stehen. Ein X signalisiert eine Blockade. Die Begründung steht im Dashboard. Erst nach Kontrolle wieder starten. Den Rundscan beendet Proxi mit einem Haken.
- **Exportieren** speichert unter `messungen/radar/` die Ansicht als PNG, den Verlauf als `radar.json` und Sektordaten als CSV. Mit **Laden** eine JSON-Aufnahme abspielen. Die Anzeige markiert ausbleibende Live-Daten nach einer Sekunde.

**Grenzen.** Die Entfernungen und die geforderte Lückenbreite sind vorläufig. Der Maximalwert 55 cm kann auch bei schlecht reflektierenden Flächen auftreten. Die beiden Frontsensoren sehen weder nach hinten noch nach unten. Keine Tischkanten, Stufen oder beweglichen Hindernisse im Testfeld. Hinweise zum [Vermessen beider IR-Kanäle](docs/hardware/kosmos-proxi.md) und zu den Störungen durch die Motoren vor dem Fahrtest beachten.

## Magnet-FFT und Klangwerkstatt

Mit `./start_dashboard.sh --fft-demo` die drei Betriebszustände ohne Gerät vergleichen und die Sounds lokal vorhören. Auf dem echten Roboter ohne gedrückte Taste starten und mit `./start_dashboard.sh` verbinden. Der Reiter **Magnet-FFT** vergleicht Stillstand, Freilauf und Last mit 512 Proben je Aufnahme. Die Referenz bleibt motorlos. Für **Freilauf** den Proxi aufbocken und die Beine frei lassen, für **Last** eine ausreichend lange freie Strecke wählen. Nach der Aufbau-Bestätigung und dem jeweiligen Start läuft der gewählte Motor im Automatikmodus etwa sechs Sekunden. Beim Wechsel des Aufbaus die Motoren stillsetzen. Im Reiter **Klang** sind Hörproben bei ruhender Xbox möglich. Für IR und Klang ist bei H keine weitere Eingabe nötig. Für die automatischen Motorprüfungen bei H die grüne Xbox-Taste A einmal antippen. Bei geändertem Pegel kann **Übernehmen & spielen** den Pegel setzen und nach der Bestätigung den ausgewählten Klang abspielen. [Messplan und Auswertung](docs/hardware/kosmos-proxi.md#magnet-fft-und-klang)

## Magnetometer und Motorfeld

`./start_dashboard.sh --mag-demo` führt eine Offline-Simulation mit dem C-Code der Firmware aus. Auf dem echten Gerät die neue Firmware ohne gedrückte Taste starten und mit `./start_dashboard.sh` verbinden. Unter **Magnetometer** lassen sich die 3D-Punktwolke, der Kalibrierungsfortschritt und die Korrekturparameter prüfen.

Zuerst den Kompass kalibrieren. Bei verbundener Xbox und stehenden Motoren gibt es dafür „Antrieb sperren und kalibrieren“. Anschließend einmal eine Neutralstellung senden. Für das Motorfeld den Proxi anschließend verdrehsicher mit frei beweglichen Beinen aufbocken. Unter **Magnetometer → Motorfeld** die gelbe Taste **Aufbau bestätigen** und danach **Automatik starten · Motoren** wählen. Die Firmware durchläuft die 17 Abschnitte selbstständig. Die Xbox bleibt verbunden und unberührt. B am micro:bit oder **Abbrechen** stoppt die Automatik. Der Wechsel auf einen anderen Reiter beendet den Automatiklauf ebenfalls. Bei manueller Steuerung die angezeigte Leistung mit der Xbox einstellen. Seit Build 31 kann ein geprüftes Profil einzelne Richtungen ohne Korrektur belassen. Das Dashboard zeigt die Anzahl korrigierter Richtungen und den Ablehnungsgrund an. Eine unabhängige Gegenprobe und die manuelle Bestätigung gehen dem Speichern voraus. Eine erfolgreiche neue statische Kalibrierung entfernt das ältere Motorprofil. [Anleitung und Qualitätskriterien](docs/hardware/kosmos-proxi.md#magnetometer-und-dynamische-motorkorrektur)

## IR-Test ohne Gerät

`./start_dashboard.sh --demo` startet die offline simulierte Messreihe. Für einen echten Versuch den NCS-Build mit aktivem `PROXI_IR_PROBE` verwenden. Der ältere Buildweg über `build_flash.sh` aktiviert diesen Modus nicht. Der Messmodus verwendet denselben Gerätenamen Ozzy und einen eigenen Protokolltest. Während der Messung das Dashboard oder `./ir-modulation.command` verwenden. Beide Programme teilen sich die Auswertung und das Speicherformat.

## Bauen und prüfen

Die lokale Konfiguration verwendet nRF Connect SDK 3.4.2, Zephyr 4.4.2 und Zephyr SDK 1.0.1. Die Pfade lassen sich mit `ZEPHYR_BASE`, `ZEPHYR_SDK_INSTALL_DIR` und `NCS_VENV` überschreiben. Die NCS-Python-Umgebung benötigt west und intelhex. Das NCS-Profil nutzt Zephyrs Bluetooth Link Layer mit Linkzeitoptimierung. Das installierte SDK kennzeichnet `BT_LL_SW_SPLIT` als experimentell. Der serielle GPIO-Test ist im Normalbetrieb abgeschaltet und für den Prüfstand per CMake-Option `PROXI_MOTOR_TEST` verfügbar.

```bash
./imu_orientation/firmware/build_ncs.sh
./tests/run.sh
# Nur bei einem neuen Checkout die Python-Umgebung einrichten
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -r tools/requirements.txt
.venv/bin/python -m unittest discover -s tests -p 'test_*.py'
./ir-modulation.command --demo
./start_dashboard.sh --demo
./start_dashboard.sh --radar-demo
.venv/bin/python tools/sensor_model.py --optimize --plot kurs.png
.venv/bin/python tools/ir_compare.py simulate --plot ir.png
```

Der lokale Checkout hat bereits eine eigene `.venv`. Die Simulation lädt die C-Funktionen über eine temporäre dynamische Bibliothek. Für die Hosttests werden ein C-Compiler mit AddressSanitizer und UndefinedBehaviorSanitizer und eine Bash benötigt.

## Flash und Updates

Die erzeugten Dateien liegen unter `imu_orientation/firmware/build/ncs/`. Das kombinierte `proxi-initial.hex` enthält den Bootloader und Slot A für eine Erstinstallation auf einem leeren Board. Es ist kein OTA-Image. Für einen bestehenden Proxi zuerst aktiven Slot und Boot-Metadaten prüfen. Ein pauschales Löschen des Chips entfernt Kalibrierungen, Einstellungen und Kopplungen.

| Flashbereich | Inhalt | Größe |
|---|---|---:|
| 0x00000 bis vor 0x02000 | Bootloader | 8 KiB |
| 0x02000 bis vor 0x3F000 | A | 244 KiB |
| 0x3F000 bis vor 0x7C000 | B | 244 KiB |
| 0x7C000 bis vor 0x7D000 | Bootsteuerung | 4 KiB |
| 0x7D000 bis vor 0x7E000 | OTA-Zwischenstand | 4 KiB |
| 0x7E000 bis vor 0x80000 | NVS | 8 KiB |

Das ältere `build_flash.sh` setzt einen separaten Zephyr-Workspace voraus. Sein Befehl `flash` löscht den ganzen Chip. Die Slotdateien gehören jeweils an ihre Linkadresse. Vor jedem Update den Controller trennen.

Ab Build 1.0.0-ble.24 prüfen Uploader und Firmware die Slotadresse anhand des Resetvektors. Der Uploader liest den aktiven Slot vor dem Start über VER. Eine Wiederaufnahme mit `--resume BLOCK` verwendet die auf dem Gerät bestätigte Position. Bei einer reinen Funkunterbrechung kann der RAM-Puffer erhalten bleiben. Nach einem Neustart wird ab dem letzten vollständigen Kontrollpunkt von 128 Blöcken oder nach dem letzten vollständig geschriebenen Block fortgesetzt. Ohne passenden Kontrollpunkt muss die Übertragung neu beginnen. Für die Wiederaufnahme sind Firmware und Werkzeug ab Build 24 erforderlich. Frühere Zwischenstände werden nicht übernommen.

**Offen mit hoher Priorität** — Der NUS-Dienst nimmt Befehle und Updates ohne eigene Freigabe des Absenders an. Die CRC erkennt Übertragungsfehler und belegt keine Herkunft. Für den Betrieb außerhalb des Prüfstands sind eine separate Berechtigung für Schreibvorgänge und signierte Firmware vorzusehen. Ein gekoppelter Xbox-Controller schützt den Dashboard-Kanal nicht.

## Sensormodell

Der LSM303AGR hat Beschleunigungssensor und Magnetometer. Die Drehrate wird geschätzt. Die Firmware fordert 100 Hz Sensordatenrate an und verarbeitet alle 50 ms ein Wertepaar. Die Referenz für die Schwerkraft folgt langsamen Lageänderungen. Bei starken Beschleunigungen wird sie beibehalten. Der Kursfilter verbindet das Motorverhalten mit der magnetischen Richtung und verwirft große Abweichungen des Feldbetrags. Gleich starke, aber gedrehte Magnetfelder bleiben eine Fehlerquelle.

Das Dashboard speichert veraltete Messwerte mit den CSV-Kennzeichen `heading_stale` und `ir_stale`. Alle vorhandenen Datenfelder des 36-Byte-Pakets behalten ihre Position. [Pinbelegung, Sensormodell, Messplan und Quellen](docs/hardware/kosmos-proxi.md)

## Lizenz

Apache-2.0
