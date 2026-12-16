# Kosmos Proxi · Sensoren und Messplan

Der Proxi 620585 ist ein Hexapod mit einem Geh- und einem Drehmotor. Die Zuordnung stammt aus den Messnotizen des Projekts. Das [micro:bit-Hardwareverzeichnis](https://tech.microbit.org/hardware/i2c/?board-version=v2) nennt mehrere mögliche Sensorbestückungen. Die hier gebaute Firmware setzt den ST LSM303AGR auf dem internen I²C-Bus voraus.

| Funktion | Anschluss |
|---|---|
| Gehen vorwärts / rückwärts | P13 / P14, GPIO P0.17 / P0.01 |
| Drehen links / rechts | P15 / P16, GPIO P0.13 / P1.02 |
| IR links / rechts | P0 / P1, AIN0 / AIN1 |
| Beide IR-Sender | P12, aktiv HIGH |
| Beschleunigung / Magnetfeld | I²C 0x19 / 0x1E |

## Was über die IR-LEDs bekannt ist

Die [KOSMOS-Anleitung, S. 38](https://fragkosmos.zendesk.com/hc/de/article_attachments/21353967189404#page=38) beschreibt die Sensorposition unter dem Visier. Die [Herstellerhinweise](https://www.kosmos.de/pages/zusatzcontent_exkaesten/kosmos-proxi-weitere-produktinformationen) nennen direkte Sonne und starkes Kunstlicht als Störquellen. In diesen Quellen fehlen Bauteilnummer, Wellenlänge, Abstrahlwinkel, Strom, Pulsgrenzen und Empfängerkennlinie. Die Firmware setzt deshalb weder 850 noch 940 nm voraus. LED-Treiber und Beschaltung bleiben unverändert.

Der Empfänger sieht Umgebungslicht und eine von Ziel, Winkel und Entfernung abhängige Reflexion. Eine Messung auf weißem Karton beschreibt die **gesamte** optische Strecke inklusive Visier, LEDs, Empfänger und Verstärker. Aus diesem Versuch allein lässt sich keine LED-Wellenlänge bestimmen. Eine zuverlässige Zuordnung erfordert eine Stückliste, eine identifizierbare Bauteilmarkierung oder eine spektrale Messung.

## Automatische ADC-Bereichswahl

Der [nRF52833-SAADC](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/saadc.html) hat hier 12 Bit und eine interne 0,6-V-Referenz. Die nominelle Spanne entspricht 0,6 V geteilt durch die Verstärkung. Sie sagt nichts über die zulässige Spannung am Pin aus. Die Versorgung und das analoge Frontend begrenzen den nutzbaren Bereich.

| Verstärkung | Nominaler Endwert | Schrittweite |
|---|---:|---:|
| 4 | 150 mV | 0,037 mV |
| 2 | 300 mV | 0,073 mV |
| 1 | 600 mV | 0,146 mV |
| 1/2 | 1.200 mV | 0,293 mV |
| 1/4 | 2.400 mV | 0,586 mV |
| 1/6 | 3.600 mV | 0,879 mV |

Bei jeder Messung liest Proxi pro Kanal **aus → an → aus**. Die Differenz ist `an − (aus1 + aus2) / 2`. Gleiche Wartezeiten von 200 µs und dieselbe Lesereihenfolge reduzieren den Einfluss langsamer Änderungen der Beleuchtung. Schnelles Flimmern kann übrig bleiben. Vierfaches Oversampling bei 40 µs Erfassungszeit verkürzt die Abstände gegenüber den früheren 16 Einzelwandlungen. Die Rauschzunahme ist am Gerät zu prüfen.

Beide Kanäle können verschiedene Verstärkungen nutzen. Ab 3.900 Counts wechselt der betroffene Kanal in einen größeren Bereich. Beide Sensoren werden erneut vollständig gelesen. Nach sechs Messungen mit genügend Reserve wird die Empfindlichkeit wieder erhöht. Die Umrechnung erfolgt für alle drei Teilmessungen mit derselben Verstärkung. Bei Sättigung auch im größten Bereich oder Lesefehlern gibt es kein neues gültiges Distanzpaar.

Für die alte Distanzkurve wird die Differenz auf 4× zurückgerechnet und auf 4.095 begrenzt. Die Rohdiagnose liefert zusätzlich die unbeschnittenen ADC-Teilwerte und die jeweilige Bereichsnummer. Der Startabgleich übernimmt nur kleine Reflexionen unter 100 normierten Counts. Danach folgen Tiefpass, Bias-Abzug, lineare Interpolation und ein 1D-Kalman-Filter.

| Übernommene Stützpunkte, noch nicht nachgemessen | 100 | 350 | 1.050 | 3.000 | 4.000 |
|---|---:|---:|---:|---:|---:|
| Entfernung in mm | 550 | 350 | 250 | 180 | 100 |

Werte an den Grenzen sind abgeschnitten. Eine Anzeige von 550 mm kann ebenso eine zu geringe Reflexion bedeuten. 100 mm kann ein noch näheres Objekt bedeuten. Die größere ADC-Spanne belegt keine größere optische Reichweite.

## IR-Kalibrierung und Modulation

**Freie Messpunkte und nachträglicher Fit.** Unter **IR · P12 → Live-Signal** den tatsächlichen Abstand ab Visier in cm eingeben. **Pegel speichern** sichert je Klick genau das jüngste Messpaar. Der nächste Klick wird mit dem nächsten frischen Messpaar möglich. Es gibt keine Mindestamplitude und keinen vorgeschriebenen letzten Abstand. Kleine, negative und hohe Reflexionen bleiben erhalten. Die Datei enthält Uhrzeit, Gerätezeit, Modus, Abstand, links und rechts den vorzeichenbehafteten Reflexionspegel in mV sowie Gültigkeit, ADC-Bereich, die drei Aus–Ein–Aus-Rohwerte, Umgebungslicht und Drift. Die Schaltfläche **Leerwert merken** ändert allein die zusätzliche Δ-Anzeige.

Jeder Modus erhält eine eigene CSV unter `messungen/ir/`. **Laden** öffnet eine gespeicherte Messreihe. **Neue Reihe** lässt die bisherige CSV unverändert. **Kurve anpassen** benötigt pro Seite mindestens zwei verschiedene gültige Abstände. Die App fasst Wiederholungen pro Abstand mit dem Median zusammen und passt die Kurve separat für links und rechts an. Eine fallende isotone Regression glättet widersprüchliche Nachbarpunkte, die stückweise kubische Hermite-Interpolation (PCHIP) verbindet die Stützstellen ohne Extrapolation. Ungültige oder abgeschnittene ADC-Werte bleiben in der CSV und werden für den Fit ausgelassen. Eine reine Auswertung ändert weder die CSV noch das aktive Profil.

### Freien Fit übernehmen

1. Im Reiter **IR · P12 → Live-Signal** mit **Laden** eine CSV öffnen oder mit **Kurve anpassen** die zuvor gespeicherten Werte anzeigen. Die Tabelle erfordert auf jeder Seite mindestens vier gültige, unterschiedliche Abstände. Beide Kurven müssen den Bereich von 10 bis mindestens 40 cm abdecken. Größere Lücken insbesondere bei 25 cm mit zusätzlichen Messpunkten und unabhängigen Gegenproben prüfen.
2. **Auf Proxi testen** sendet beide Kurven in einer Nachricht und aktiviert den zugehörigen Pulsmodus. Die Firmware prüft Modus, Grenzen, fallende Werte und Prüfsumme, bevor sie beide Seiten gleichzeitig übernimmt. Während der Fahrt oder anderer Messungen bleiben Änderungen gesperrt. Die Anzeige **Im RAM** gilt bis zum Neustart.
3. An Abständen zwischen den ursprünglichen Punkten nachmessen. **Dauerhaft speichern** schreibt den aktuellen Stand der IR-Profile einschließlich des gewählten Modus in den Gerätespeicher. Die Firmware vergleicht den zurückgelesenen Datensatz mit der Vorlage. Unter **Geräteprofil · 10–55 cm** lassen sich mit **Werkskurve testen** und **Auf Proxi speichern** die eigenen Kurven des aktiven Modus entfernen.
4. Eine andere Pulszahl oder Wartezeit wählt eine andere Kennlinie. Ohne eigenes Profil gilt die Werkskurve. Jeder Fit ist an die Oberfläche und Beleuchtung der Messreihe gebunden.

**Technik.** Build 34 bildet je Sensor 17 gleichmäßig verteilte Abstände ab 100 mm bis zum letzten gemeinsamen Messpunkt, höchstens 550 mm, auf die angepasste Reflexion ab. Beide Endpunkte sind enthalten. Die Tabelle speichert die Differenz aus Ein- und gemittelter Aus-Phase in Schritten zu 0,125 mV. Die Firmware rechnet vor der bisherigen 150-mV-Begrenzung mit der tatsächlichen ADC-Verstärkung. Die Entfernungsberechnung interpoliert im passenden Intervall linear und endet an den gemessenen Grenzen. Die gefilterte Entfernung und der schnelle Stoppweg verwenden dieselbe Tabelle. Am oberen Anschlag drosselt die Navigation die Geschwindigkeit wie bei einem schwachen Echo. Die Radaransicht hat weiterhin eine feste Skala bis 55 cm.

**Übertragung.** `IRFIT?` meldet Modus, Grenzen in mm, CRC32 und Änderungsstatus. `IRFIT:` überträgt den Modus und die beiden Tabellen im RAM. `IRKEEP:` prüft Modus und Prüfsumme erneut vor dem Speichern. Der CRC32-Wert basiert auf einem Byte Modus, zwei 16-Bit-Grenzen und 34 16-Bit-Pegeln in Little-Endian-Reihenfolge. Ältere Sechspunktprofile werden beim Laden übernommen, falls noch kein neuer Datensatz vorliegt.

**Direkt vergleichen.** Unter **Live** und **IR · P12 → Live-Signal** stehen dieselben vier Tasten zur Verfügung. Grün zeigt den vom Gerät bestätigten Modus. Der Wechsel löscht die vorigen Punkte im Live-Diagramm und setzt keine Kennlinie zurück. Noch unvollständige Kalibrierreihen bleiben je Modus bis zum Ende der Verbindung im Dashboard. Ein aktiver Messpunkt muss vor einem Wechsel beendet werden.

Bei freier Sicht warten, bis fünf gültige Messpaare vorliegen. **Leerwert merken** übernimmt deren Median je Empfänger für den aktiven Modus. Die mV-Anzeige zeigt die Reflexion nach Abzug der umgebenden Aus-Phasen. Δ gibt zusätzlich die Differenz zum gemerkten Leerwert an. Die Referenz beeinflusst allein die Anzeige. Eine hohe Grundreflexion kann mit einem kleinen zusätzlichen Zielecho einhergehen. Für einen fairen Vergleich dieselbe Karte, Position und Beleuchtung verwenden. Bei starkem Echo kann der dynamische ADC-Bereich über 150 mV liegen. Die Werkskurve und ältere Sechspunktprofile begrenzen den normierten Wert auf 4095 Schritte bei 150 mV. Übertragene freie Fits nutzen den vollen ADC-Bereich.

**Normalbetrieb.** Im Dashboard unter **IR · P12 → Geräteprofil · 10–55 cm** das Messverfahren auswählen und auf **Verfahren aktivieren** klicken. Die Anzeige nennt den vom Gerät bestätigten Modus und zeigt an, ob die aktuelle Fassung nur im RAM liegt. Proxi muss stillstehen, die Automatik und andere Kalibrierungen müssen aus sein. Die Steuerung während der Messung in Ruhe lassen.

| Verfahren | Ablauf der gemeinsamen Sender an P12 |
|---|---|
| Einzelpuls · 200 µs | Aus, ein, aus. Je 200 µs warten, dann links und rechts lesen. Startwert. |
| Einzelpuls · 800 µs | Dieselbe Folge mit längerer Wartezeit. |
| Vier Pulse · 200 µs | Neun abwechselnde Phasen, beginnend und endend mit ausgeschalteten Sendern. Vier Einzelreflexionen mitteln. |
| Vier Pulse · 800 µs | Vierfachmessung mit verlängerter Wartezeit. |

Die Zeitangaben sind nominelle Wartezeiten vor der Wandlung. ADC-Lesezeit und Taskplanung kommen hinzu. Im Fahrbetrieb wird kein exakt getakteter Träger versprochen. Beide Empfänger behalten getrennte Verstärkungsbereiche. Nach einer Änderung verwirft die Firmware den alten Filterzustand für die Entfernung. Während der Umschaltung darf eine veraltete Probe keine Fahrt freigeben.

### Kennlinien im Dashboard aufnehmen

1. Proxi in normaler Einbaulage befestigen. Maßband und eine große matte weiße Karte bereitlegen. Beleuchtung, Ausrichtung und Verfahren über die gesamte Reihe unverändert lassen.
2. Unter **Geräteprofil · 10–55 cm** mit freier Sicht beginnen. An jeder Position **Messpunkt aufnehmen** wählen. Das Dashboard sammelt 16 zeitlich verschiedene Messpaare. Für die sechs Stützpunkte die Karte bei 10, 18, 25, 35, 45 und 55 cm ab Visier mittig vor beide Sensoren stellen. Der Diagrammverlauf zeigt beide Seiten getrennt.
3. Bei 30 cm eine unabhängige Gegenprobe aufnehmen, dann die Karte für den zweiten Leerwert entfernen. **Zurück** wiederholt einen Punkt. **Neue Reihe** leert die aktuelle Reihe. Die vollständige Aufnahme liegt als JSON unter `messungen/ir/`.
4. Beide Seiten müssen eine fallende, vom Leerwert unterscheidbare Kennlinie liefern. Eine stark veränderte Umgebungsreflexion, übersteuerte Rohwerte, untrennbare Stützpunkte oder mehr als 3,5 cm Abweichung bei der Gegenprobe verhindern die Übernahme. Bei Problemen die Beleuchtung und den Kartenwinkel prüfen und im Live-Signal beide Kanäle beobachten.
5. Mit **Kurven testen** beide Tabellen zusammen in den Arbeitsspeicher übertragen. Die neuen Werte im Live-Reiter bei zusätzlichen Abständen prüfen. **Auf Proxi speichern** schreibt alle geänderten Tabellen und den aktiven Modus. Jedes Verfahren hat seine eigenen Kennlinien. **Werkskurve testen** entfernt die eigenen Werte für den aktiven Modus im RAM. Erst Speichern macht diese Änderung dauerhaft.

Die Kalibrierung ist oberflächenabhängig. An dunklen, schmalen und schräg stehenden Hindernissen separat prüfen. Für das feste Geräteprofil bleibt 55 cm der obere Modellwert. Bei freien Fits ist die in der Live-Ansicht angegebene Grenze maßgeblich.

### Exakt getaktete Einzelmessung

Für eine Sprungantwort oder einzelne Frequenzen den Proxi mit gedrücktem A einschalten, bis I erscheint. Der Antrieb bleibt in diesem Messmodus gesperrt. Unter **IR · P12** eine Sprungantwort oder eine Frequenz zwischen 250 Hz und 5 kHz wählen und **Auswahl einmal messen** klicken. Die Hardware erfasst die beiden Kanäle nacheinander. Die Auswahl gilt für diese Aufnahme. Über die geführte Messreihe steht weiterhin der Hell-Dunkel-Vergleich zur Verfügung. Ohne gedrückte Taste neu starten, um den Normalbetrieb wiederherzustellen.


## Einschwingzeit und Modulation an P12

Der NCS-Build enthält zwei Betriebsarten. Für die Messung **nur A beim Einschalten gedrückt halten**, bis die Matrix ein I anzeigt. Die Motoren bleiben aus. Die Messfirmware startet weder die automatische Controller-Suche noch die Navigation oder den OTA-Empfang. Während der Aufnahme wird die Anzeige dunkel. Beim Einschalten ohne Taste startet wieder die normale Firmware mit IRADC. Das spätere Gedrückthalten von A im Normalbetrieb dient weiterhin dem Pairing.

### Aufnahme am Mac

1. Im Projektverzeichnis `./start_dashboard.sh` starten. Das Dashboard erkennt die Betriebsart von Ozzy automatisch und öffnet im Messmodus den Reiter **IR · P12**. Mit `./start_dashboard.sh --demo` lässt sich der gesamte Ablauf ohne Funk und ohne Gerät ausprobieren.
2. Proxi im Batteriebetrieb auf einem Tisch fixieren. Bei gedämpftem Licht eine matte weiße Karte, möglichst A3 quer, im rechten Winkel zur Blickrichtung aufstellen. Die Vorderseite der Karte liegt 25 cm vor dem Visier. Beide Sensoren müssen auf dieselbe Fläche zeigen.
3. **Karte bei 25 cm messen** anklicken. Den Karton fixieren und die Hände aus dem Sichtfeld nehmen. Erst nach der Rückmeldung die Karte entfernen und **Freie Sicht messen** starten. Proxi und Beleuchtung dabei unverändert lassen.
4. Für den Hellvergleich die Raumbeleuchtung erhöhen, die Karte wieder auf 25 cm stellen und beide Aufnahmen wiederholen. Die Auswertung berücksichtigt dann beide Lichtstufen und beide Empfänger. Ein kompletter Durchgang mit zwei Lichtstufen dauert mit den Standardpausen mindestens rund drei Minuten zuzüglich BLE-Übertragung und Umbau.
5. Die Ergebnisse liegen unter `messungen/ir/p12-<Zeitstempel>/`. Die Simulation verwendet getrennte Ordner mit Präfix `demo-`. Messwerte und Empfehlungen ändern weder den Fahrbetrieb noch gespeicherte Einstellungen. Nach einem Neustart ohne Taste kann die Entfernungskalibrierung folgen.

Als Alternative zum Dashboard dient `./ir-modulation.command`. Den BLE-Platz immer nur mit einer Anwendung belegen. Die Kommandozeile unterstützt `--demo`, `--wiederholungen 12`, `--weiter "<Messordner>"` für abgebrochene Reihen sowie `--auswerten "<Messordner>"` zum erneuten Auswerten ohne Hardware. Bei einer Unterbrechung wird der letzte unvollständige Block neu aufgenommen. Nur bei unverändertem Versuchsaufbau fortsetzen. Die Einzelspuren werden als JSONL gespeichert. Eine Datei mit der Endung `.partial` gehört zu einer unterbrochenen Aufnahme.

### Was gemessen wird

P12 schaltet beide Sender gemeinsam. Um die Reihenfolge eines ADC-Scans als Fehlerquelle auszuschließen, erfasst die Firmware pro Pulsfolge nur einen Eingang. Sie wechselt zwischen AIN0 und AIN1. Damit sind die beiden Antworten auf dieselbe Anregung vergleichbar, zeitlich versetzt und enthalten das optische Übersprechen beider Sender.

- **Sprungantwort.** Je 2 ms aus, ein und wieder aus. Die Hauptmessung hat 50 µs Raster und 40 µs ADC-Erfassungszeit. Eine Vergleichsspur mit 20 µs Raster und 10 µs Erfassungszeit macht schnelleres Verhalten sichtbar. Kürzere Erfassung kann bei hoher Quellimpedanz den Messwert verändern. Ein Unterschied des Hubs über 10 % wird im Bericht vermerkt. Die Empfehlung nutzt die Hauptmessung.
- **Zeitbezug.** TIMER2, TIMER3 und PPI lösen die P12-Flanken und die Wandlungen aus. Der SAADC schreibt die Werte per EasyDMA in den RAM. Die Zeitwerte beziehen sich auf das nominelle Ende des Erfassungsfensters. Die erste Probe nach der Flanke liegt bei nominell 42 bzw. 12 µs. Bei der schnellsten Antwort ergibt sich damit nur eine obere Zeitgrenze. Der tatsächliche Abstand der Flanken und die Einschwingzeit der gesamten optischen und elektrischen Strecke sind am Gerät zu prüfen.
- **Auswertung.** Jede Spur wird um ihren Vorlauf bereinigt. Der Median der Leerspuren wird vom Median der Kartenspuren abgezogen. Das letzte Fünftel der eingeschalteten Phase liefert den Referenzhub. Als Einschwingzeit zählt der erste Punkt, ab dem die Spur für den Rest der Phase innerhalb von ±5 % des Hubs um den jeweiligen Endwert bleibt. Mindestens das letzte Fünftel muss im Band liegen. Zu schwache oder instabile Antworten führen zu keiner Empfehlung.
- **Frequenzvergleich.** Zehn Halbperioden von 2.000 bis 100 µs ergeben rund 250, 470, 630, 1.000, 1.502, 2.000, 2.500, 3.333, 4.000 und 5.000 Hz. Vier Pulse pro Folge mit 50 % Tastgrad innerhalb der Folge. Das 40-µs-Messfenster beginnt jeweils 48 µs vor der nächsten Flanke. Für jeden Puls wird der Mittelwert seiner beiden benachbarten Dunkelproben abgezogen. Der Nettowert ist die Differenz der mittleren Pulsantworten mit Karte und bei freier Sicht. Das Rauschmaß kombiniert die Standardabweichung beider Gruppen quadratisch, mindestens mit dem Quantisierungsrauschen. Es ist ein Vergleich der Folgen mit vier Pulsen, keine spektrale Messung der Rauschdichte.
- **Auswahl.** Standardmäßig acht Wiederholungen je Eingang, Lichtstufe und Einstellung. Gesättigte Spuren werden verworfen. Mindestens 80 % müssen gültig sein. Der Messbeginn muss nach dem langsameren Einschwingen liegen, der Hub zwischen 80 und 120 % der Referenz und der Signal-Rausch-Abstand bei mindestens 12 dB. Unter den zulässigen Frequenzen zählt das schwächste Ergebnis über alle Seiten und Lichtstufen. Innerhalb von 1 dB zum besten Ergebnis gewinnt die schnellere Einstellung. Das sind vorläufige technische Kriterien. Bei 25 cm gewonnene Kandidaten anschließend bei anderen Abständen und Materialien prüfen.
- **Begrenzung.** Die Firmware startet kurze Folgen nur auf Anfrage. Der nominelle Einzelpuls dauert höchstens 2 ms. Pausen begrenzen den zeitlich gemittelten Einschaltanteil im Versuch auf höchstens etwa 1 %. Die LED-Beschaltung bleibt unverändert. Eine Freigabe für dauerhafte Modulation lässt sich daraus nicht ableiten.

`einschwingen.csv` enthält beide Zeitraster, `frequenzen.csv` die Kriterien und Ausschlussgründe je Seite, `p12.png` das Diagramm und `ergebnis.txt` die Zusammenfassung. Die Rohdateien bewahren die vorzeichenbehafteten ADC-Werte und den je Eingang und Lichtstufe konstanten Messbereich. Der Messmodus antwortet auf `IRP?` mit `IRP1:P12:4:2000`. Normale 36-Byte-Telemetrie und die 20-Byte-IRADC-Diagnose bleiben im normalen Startmodus verfügbar.

Die Zeitsteuerung orientiert sich an der Nordic-Dokumentation zu [TIMER](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/timer.html), [PPI](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/ppi.html), [GPIOTE](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/gpiote.html) und [SAADC](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/saadc.html).

## Geführte IR-Messreihe

**Vorbereitung.** Die neue Firmware mit `IRADC` muss bereits auf dem micro:bit laufen. Das Werkzeug prüft beim Verbinden, ob Ozzy aktuelle Rohdaten liefert. Es überträgt keine Firmware und verändert keine Einstellungen. Proxi im Batteriebetrieb auf einem festen Tisch lassen, Dashboard schließen, Controller ausschalten und beim Einschalten die Front freihalten.

1. Maßband mit der Null an der Vorderkante des Visiers befestigen. Einen matten weißen Karton, möglichst A3 quer, senkrecht zur Blickrichtung aufstellen. Die Vorderseite der Karte liegt auf der jeweiligen Markierung. Beide Sensoren sollen gleichzeitig auf die Fläche blicken. Karton mit einer Stütze von hinten fixieren.
2. Mit gleichmäßig gedämpftem Licht beginnen. Keine direkte Sonne. Zuerst den Karton ganz entfernen und auch Hände und andere Gegenstände aus dem Sichtfeld nehmen.
3. Im Projektverzeichnis `./ir-messreihe.command` starten. Jede Position mit Enter bestätigen und bis zur Rückmeldung ruhig halten. Mit `q` pausieren. Der angezeigte Befehl mit `--weiter` setzt die Messreihe am nächsten fehlenden Punkt fort. Den Aufbau dabei unverändert lassen.

| Reihenfolge | Position in cm, ab Visier | Aufgabe |
|---|---|---|
| 1 | freie Sicht | Leerwert am Anfang |
| 2 bis 8 | 10, 18, 20, 25, 35, 45, 55 | Kennlinie aufbauen |
| 9 bis 12 | 50, 40, 30, 15 | Abstand unabhängig prüfen |
| 13 | freie Sicht | Leerwert am Ende |

Pro Position zeichnet das Werkzeug 60 zeitlich verschiedene Messpaare auf. Für den Hellvergleich nach der ersten Runde die Raumbeleuchtung erhöhen und mit `j` fortfahren. Für eine andere Oberfläche einen eigenen Durchgang mit `./ir-messreihe.command --oberflaeche grau` oder `--oberflaeche schwarz` starten. Der sichtbare Farbton allein sagt wenig über die IR-Reflexion aus.

### Auswertung

Unter `messungen/ir/<Datum-Uhrzeit>/` liegen die Einzeldateien. Ein vollständiger Durchgang erzeugt zusätzlich folgende Dateien.

| Datei | Inhalt |
|---|---|
| `rohdaten.csv` | Ungefilterte Einzelmessungen in beiden Kanälen einschließlich Verstärkungsbereich |
| `messpunkte.csv` | Median, Streuung, Gültigkeit und Signal nach Leerwertabzug |
| `kennlinien.png`, `kennlinien.csv` | Kurven und Tabellen der verwendbaren Stützpunkte, getrennt nach Seite und Licht |
| `pruefung.csv` | Gemessener und geschätzter Abstand, Fehler in mm und ausgeschlossene Prüfpositionen |
| `hell_dunkel.csv` | Nach zwei Durchgängen die Differenzen hell minus dunkel für jede Position und Seite |

Für jede Seite und Beleuchtung wird der Median der Aus-An-Aus-Differenzen in Millivolt gebildet. Als Nullpunkt dient der Mittelwert der beiden Leermediane. Die erste Auswertung nutzt vorläufige Qualitätskriterien. Mindestens 54 der 60 Messungen müssen gültig sein. Die geschätzte Streuung ist der größere Wert aus 1,4826 mal der medianen absoluten Abweichung und einem ADC-Schritt. Das Nettosignal muss über dem Dreifachen der größeren Streuung von Messpunkt und Leerwert plus halber Leerwertänderung liegen. Bei starker Leerwertdrift die Messung wiederholen.

Für die umgekehrte Zuordnung von Signal zu Abstand wird der längste eindeutig fallende Abschnitt nach Distanzspanne verwendet. Mindestens drei aufeinanderfolgende Stützpunkte müssen sich um mehr als die größere ihrer Streuungen unterscheiden. Dazwischen wird linear interpoliert. Außerhalb dieses Bereichs bleibt die Schätzung leer. Die vier Prüfpositionen sind von der Anpassung ausgeschlossen. Den mittleren und größten absoluten Fehler immer zusammen mit der Anzahl auswertbarer Prüfpositionen beurteilen. Die Tabellen sind Kandidaten für die spätere Firmware. Deren bisheriger Rechenweg begrenzt das Signal auf 4.095 normierte Counts und hat einen eigenen Startabgleich. Vor einer Übernahme müssen die Einheiten und der Nullpunkt übereinstimmen.

Erneute Offline-Auswertung mit `./ir-messreihe.command --auswerten messungen/ir/<Datum-Uhrzeit>`. Für zusätzliche Einzelpunkte ist `tools/ir_compare.py capture` verfügbar.

Der NUS-Befehl `IRADC` liefert die letzte Messung als 20 Bytes, Format `<BBI2B6H`. Nach 0xAD folgen Gültigkeitsmaske (Bit 0 links, Bit 1 rechts), Zeitstempel in ms, Bereichsindizes links/rechts aus der Tabelle ab 0 und die drei ADC-Paare. Es werden keine dauerhaften Einstellungen verändert.

## Kompass und Drehrate

Die Projektachsen für Beschleunigung und Magnetfeld sind `(-Z, -X, -Y)` aus den Rohachsen. Beim eingesetzten micro:bit zeigt die USB-Kante nach oben. Der Kurs wächst entgegen dem Uhrzeigersinn. Der Motorregler verwendet das entgegengesetzte Vorzeichen.

[ST, Datenblatt LSM303AGR, Tabellen 3 und 10](https://www.st.com/resource/en/datasheet/lsm303agr.pdf) liefert typische Werte für Auflösung und Rauschen. Das Python-Modell verwendet 1 mg je Schritt bei ±2 g im hochauflösenden Modus, 3 mg Beschleunigungsrauschen, 1,5 mG pro Magnetfeldschritt und 3 mG magnetisches Rauschen mit Offsetkorrektur. Diese typischen Werte garantieren keine Genauigkeit des eingebauten Roboters.

Der Filter schätzt Kurs und Drehrate zusammen mit symmetrischer Kovarianz. Der Zustandsübergang verwendet die gemessene Zeitspanne. Nach mehr als 300 ms Unterbrechung wird neu initialisiert. Das Modell nimmt −0,4 °/s pro Prozent Drehbefehl an. Die effektive Zeitkonstante von 1,0 s und die Gewichte Q = (0,1, 120) pro Sekunde, R = 16 Grad² stammen aus dem Simulationsraster. Die Schwerkraftreferenz folgt nur Messungen zwischen 0,8 und 1,2 g. Ein um mindestens 20 % geänderter Feldbetrag oder eine horizontale Feldkomponente bis 0,05 G unterdrückt die Magnetkorrektur.

Für die Hardwareprüfung zuerst B drei Sekunden halten und den Roboter rund 30 Sekunden langsam um alle Achsen drehen. Anschließend den Kompass bei stillstehenden, gehenden und drehenden Motoren gegen markierte Winkel prüfen. Ein zusätzlicher Drehratensensor würde bei magnetischen Störungen eine unabhängige Messgröße liefern.

## Magnetometer und dynamische Motorkorrektur

**Voraussetzung.** Das Dashboard und die Firmware müssen aus dem gleichen Projektstand stammen, hier Build 1.0.0-ble.38. Für den realen Versuch ohne gedrückte Taste starten. Der separate P12-Messmodus ist ausschließlich für die IR-Sensoren vorgesehen.

### Ablauf ohne Roboter ausprobieren

```bash
cd ~/proxi-microbit
./start_dashboard.sh --mag-demo
```

Der Modus verwendet künstliche Messreihen und startet keine Funkverbindung. Der Mac kompiliert das C-Modell und den Magnetometerdienst in eine temporäre Bibliothek. Dafür ist ein C-Compiler erforderlich. Takt, Funk, Motorausgänge und Flash werden simuliert. Die Anzeige läuft vierfach beschleunigt. Auf **Kalibrierung starten** klicken, dann unter **Motorfeld** den simulierten Prüfstand freigeben, messen und den Vorschlag prüfen. Das simulierte Profil lebt nur bis zum Beenden des Programms.

### Kompass kalibrieren

1. Im Projektverzeichnis `./start_dashboard.sh` starten. Bei verbundener Xbox Sticks und Trigger loslassen und auf den Stillstand beider Motoren warten. Den Reiter **Magnetometer** öffnen. Der micro:bit bleibt in seiner normalen Einbaulage im Proxi.
2. Abstand zu Stahl, Lautsprechern, Netzteilen, magnetischen Haltern und stromführenden Leitungen halten. Ohne Xbox **Kalibrierung starten** drücken. Bei verbundener Xbox **Antrieb sperren und kalibrieren** drücken. Alternativ B am Gerät drei Sekunden halten. Der Antrieb bleibt während der Kalibrierung gesperrt.
3. Den gesamten Proxi langsam um alle drei Achsen drehen. Das Display, seine Rückseite, die beiden Seiten und beide USB-Lagen jeweils kurz nach oben halten. Auch die Übergänge durchfahren. Die sechs Haken beschreiben die Lage im Schwerefeld. Die acht Sektoren beziehen sich auf die Verteilung der Magnetfeldpunkte um ihren Mittelpunkt.
4. Nach 600 gültigen Proben, normalerweise etwa 30 Sekunden, meldet die Firmware das Ergebnis. Die orange Punktwolke zeigt die Rohdaten. Grün zeigt die korrigierten Punkte. Mit Ziehen drehen, mit dem Mausrad zoomen. **Live** löst das festgehaltene Ergebnis wieder. Die Tabelle zeigt das laufende Signal in µT sowie Offsets und dimensionslose Skalen.
5. Die Messung vor dem nächsten Versuch bei Bedarf mit **CSV speichern** exportieren. Eine erfolgreiche Neukalibrierung ersetzt das statische Profil und entfernt ein älteres Motorprofil. Bei ungenügender Abdeckung, Abbruch oder Schreibfehler bleibt die frühere Kalibrierung erhalten.

Die Firmware verwirft pro Achse die drei extremsten Werte an jedem Ende. Aus den übrigen Grenzen berechnet sie Mittelpunkt und Achsenskalierung. Das ist eine diagonale Soft-Iron-Korrektur. Eine gedrehte Ellipsoidachse wird damit nicht vollständig korrigiert. Aus mindestens vier passenden Beschleunigungsproben pro Gerätefläche und mindestens drei Feldpunkten pro Oktant ergibt sich die Abdeckungsprüfung. Die UI schätzt die Sektoren aus den empfangenen Punkten. Ausschlaggebend ist die Entscheidung der Firmware über alle 600 Werte. Der Variationskoeffizient (CV) ist die Standardabweichung des Feldbetrags geteilt durch seinen Mittelwert. Er darf nach der Korrektur höchstens 12 % betragen und sich um höchstens 1,5 Prozentpunkte verschlechtern. Der Wert beschreibt die Gleichmäßigkeit des Feldbetrags und ist kein Kursfehler in Grad.

### Die Motorstörung messen

**Zuerst den Körper des Proxi starr und verdrehsicher auf einer nichtmagnetischen Unterlage fixieren.** Die Beine und die beweglichen Teile müssen frei laufen. Antrieb und Getriebe nicht blockieren. Der Versuch funktioniert nur bei gleichbleibender Ausrichtung. Eine Drehung um die Hochachse kann wie eine magnetische Störung aussehen.

1. Mit gültigem Kompassprofil die Xbox verbinden und alle Steuerelemente loslassen. Wenn der Proxi H zeigt, einmal kurz die grüne A-Taste am Controller antippen. Ein bereits gültiges Kompassprofil kann weiterverwendet werden. Nur die statische Kalibrierung erfordert das Drehen in sechs Lagen.
2. Unter **Magnetometer → Motorfeld** den Aufbau bestätigen. **Automatik starten · Motoren** startet die Abfolge mit Ruhefeldern zwischen den vier Bewegungen. Die Firmware legt nacheinander vorwärts, rückwärts, rechts und links jeweils 84 % PWM an. Die Gegenprobe wiederholt die Reihenfolge mit 52 %. Bei einem gestörten Messfenster wiederholt die Firmware die betroffene Richtung. Die automatische Messung läuft höchstens 45 Sekunden. Ein einzelner Motorabschnitt ist auf etwa 1,4 Sekunden begrenzt.
3. Das Dashboard während der Automatik auf dem Messreiter lassen. **Abbrechen**, B am micro:bit oder ein Eingriff mit der Xbox stoppt die automatische Ansteuerung. Einen manuellen Lauf wählt man vor der Bestätigung über den Schalter **Automatik**. Nur im manuellen Modus Stick vorwärts, Stick rückwärts, RT für rechts und LT für links verwenden. Die Zielbereiche sind 75 bis 100 % zum Lernen und 40 bis 65 % zur Gegenprobe. Im manuellen Modus stoppt das Loslassen die Motoren und **Abbrechen** nur die Messung.
4. Jeder Abschnitt erfordert 12 aufeinanderfolgende Messungen, etwa 600 ms. Die ersten vier werden verworfen. Die verbleibenden acht liefern den Mittelwert. Bei laufendem Motor bewertet die Firmware die Richtungsänderung des mittleren Beschleunigungsvektors getrennt von seinem Betrag. Dieser muss zwischen 0,85 und 1,15 g liegen. Im Stillstand vergleicht sie wieder den vollständigen Vektor und das Ruhefeld vor und nach jedem Motorlauf. Bei über 1,5 bis einschließlich 3 µT Abweichung wiederholt sie das Ruhefenster einmal. Die Referenz bleibt unverändert. Ein erneuter Wert über 1,5 µT oder eine Abweichung über 3 µT verwirft nur die aktuelle Richtung. Das gilt auch bei mäßigen Lageänderungen und Vibrationen. Alle Steuerelemente loslassen. Nach zwei übereinstimmenden Ruhefenstern dieselbe Richtung erneut ansteuern. Bestätigte Richtungen bleiben erhalten. Eine starke Lageänderung, Ausfall der Verbindung oder im manuellen Modus ein Zeitlimit von drei Minuten beenden den Versuch. Vor dem Abnehmen des Proxi beide Motoren stillsetzen.
5. Bei bestandener Prüfung zeigt die blau gestrichelte Vorschau die Wirkung auf die aufgezeichneten Werte. **Speichern und aktivieren** übernimmt das Modell bei stillstehenden Motoren. **Verwerfen** lässt die bisherige Einstellung bestehen. Die gespeicherte Korrektur kann bei Stillstand aus- und wieder eingeschaltet werden.

### Wie die Korrektur arbeitet

Der Motor erzeugt je Richtung einen eigenen Störvektor. Die Firmware zieht vom Feld bei laufendem Motor den Mittelwert der beiden benachbarten Ruhephasen ab und teilt die Differenz durch den mittleren PWM-Anteil. So entstehen vier dreiachsige Koeffizienten in µT bei 100 % Ansteuerung. Die zweite Runde prüft die Vorhersage bei geringerer Leistung, ohne die Koeffizienten nachträglich anzupassen.

Ab Build 31 bleibt der mit hoher Leistung ermittelte Störvektor während der Gegenprobe unverändert. Von den acht auswertbaren Messwerten jeder Ruhe- und Lastphase dienen die Positionen 1, 3, 5 und 7 zur Auswahl der Richtungen. Verringert die Korrektur den Fehler dort um weniger als 0,10 µT, wird ihr Störvektor auf null gesetzt. Das Dashboard markiert diese Richtung mit „ohne Korrektur“. Die übrigen Positionen 2, 4, 6 und 8 prüfen den Vorschlag. Die Gruppen stammen aus demselben Zeitfenster und können korreliert sein. Die Prüfung umfasst auch die ausgelassenen Richtungen. Deren Fehler geht auf beiden Seiten unverändert ein. Eine spätere Verschlechterung in der Prüfgruppe kann den Vorschlag weiterhin zu Fall bringen.

Der Prüffehler ist die Wurzel des mittleren quadrierten Vektorfehlers über alle vier Richtungen. Die vorläufigen Freigabekriterien sind ein Ausgangsfehler von mindestens 0,8 µT, mindestens 20 % Verbesserung und höchstens 0,3 µT Verschlechterung in einer einzelnen Richtung. Ein Störvektor bei voller Ansteuerung darf 20 µT nicht überschreiten. Unterhalb der Nachweisgrenze ist es sinnvoll, die Korrektur ausgeschaltet zu lassen.

Bei jeder neuen Sensorprobe wählt die Firmware den zur jeweiligen Laufrichtung passenden Vektor für Geh- und Drehmotor, gewichtet beide mit dem aktuellen PWM-Anteil und addiert sie. Die Summe wird vor der statischen Kalibrierung vom Rohfeld abgezogen. Bei Stillstand ist der Motoranteil null. Übersteigt der gemeinsame Vektor 20 µT, fällt die Probe auf die statische Korrektur zurück. Die Plausibilitätsprüfung des Kursfilters bleibt aktiv.

**Grenze des Modells.** Der Proxi liefert die PWM-Anforderung, keine Messung des Motorstroms. Bei gleichem Tastgrad können sich Last, Batteriezustand und Strom ändern. Die [PX4-Dokumentation zur Kompasskompensation](https://docs.px4.io/v1.14/en/advanced_config/compass_power_compensation) beschreibt eine vergleichbare Trennung von statischer Kalibrierung und leistungsabhängigem Einfluss. [ArduPilot erläutert die Grenzen der Ansteuerung als Stromersatz](https://loud.ardupilot.org/copter/docs/common-compass-setup-advanced.html). Deshalb nach dem Prüfstand bei markierten Ausrichtungen mit und ohne Korrektur vergleichen. Besonders beide Motoren gemeinsam und das Gehen unter Last prüfen. Bei schlechteren Ergebnissen die Korrektur wieder ausschalten.

### Speicherung und BLE

Die bestehende V3-Kalibrierung wird gelesen. Beim Speichern landen statische Parameter, Motorprofil und Aktivierungszustand gemeinsam mit einer Prüfsumme im neuen Einstellungsschlüssel `mag_cal/profile1`. Vor einer Bestätigung liegen Motorvorschläge nur im RAM. Die Standardtelemetrie bleibt 36 Byte lang. Der Reiter ruft mit `MAG?` zusätzlich Messdaten für ein Zeitfenster von vier Sekunden ab und erneuert es im Betrieb.

| Meldung | Inhalt |
|---|---|
| 0xAE, 36 Byte | Zeitstempel, Rohfeld, verwendetes Feld, Beschleunigung, PWM, Fortschritt, Lage und Status |
| 0xAF, 20 Byte | Offsets, Skalierung und Qualitätswerte des statischen Profils |
| 0xB0, 32 Byte | Motorvektoren, Fehler vor und nach der Korrektur, Art des Profils |
| CAL / MCANCEL | Statische Messung starten bzw. laufende Messung oder Vorschlag verwerfen |
| MTRAIN / MAPPLY | Motorfeld erfassen bzw. geprüften Vorschlag übernehmen |
| MON / MOFF | Vorhandenes Motorprofil ein- bzw. ausschalten |

Der Export unter `messungen/magnetometer/` enthält bis zu 4.000 empfangene Proben des aktuellen Durchgangs als CSV und die zuletzt gemeldeten Parameter als JSON. `raw` ist das unbereinigte Feld, `used` der Eingang des Kursfilters und `static` die rückwirkende statische Korrektur mit dem aktuellen Profil. Die Feldkomponenten sind in µT angegeben, die Beschleunigung in mg. Simulationen tragen das Präfix `demo-`.

### Automatik im Dashboard

Ab Build 32 erkennt das Dashboard über `BENCH?`, ob die Firmware automatische Prüfläufe unterstützt. Nur ein explizit gestarteter Lauf verarbeitet die zu seiner Kennung gehörenden Rückmeldungen. Alte Messbefehle starten keinen Motor. Die Kennung schützt vor veralteten Nachrichten und stellt keine Authentifizierung dar. Das Dashboard nutzt weiterhin den lokalen BLE-Dienst ohne eigene Zugangskontrolle. Den aufgebockten Proxi nur in kontrollierter Umgebung mit verbundenem eigenem Dashboard betreiben.

## Magnet-FFT und Klang

Seit NCS-Build 1.0.0-ble.3 enthält die normale Roboterfirmware auch die Magnet-FFT und die Klangwerkstatt. Ohne gedrückte Taste starten. Für eine Offline-Vorschau genügt auf dem eingerichteten Mac folgender Aufruf.

```bash
cd ~/proxi-microbit
./start_dashboard.sh --fft-demo
```

Der Reiter **Magnet-FFT** zeigt drei künstliche Datensätze. Die Simulation führt den FFT-Code der Firmware auf dem Mac aus und benötigt einen C-Compiler. Mit **Klang** lassen sich die Tonfolgen am Mac vorhören. Es gibt keine automatische Wiedergabe. Für die echte Aufnahme das Dashboard mit `./start_dashboard.sh` öffnen.

### Die drei Betriebszustände vergleichen

Den Roboter zunächst im gleichen Raum, mit möglichst gleicher Ausrichtung, Batterie und Kompasskalibrierung testen. Als erster Vergleich eignen sich **Gehen vorwärts** und 60 % PWM. Nur einen Motor verwenden. Zwischen den Messungen weder das Kompassprofil noch die Motorkorrektur wechseln. Die Anwendung fixiert Richtung und Ziel-PWM für eine Reihe.

| Aufnahme | Aufbau | Bedienung |
|---|---|---|
| Stillstand | Proxi steht ruhig. Möglichst dieselbe Ausrichtung wie beim anschließenden Versuch. | Stick und Trigger loslassen. Beide Motorausgänge müssen null sein. |
| Freilauf | Gehäuse auf einer verdrehsicheren, nichtmagnetischen Unterlage fixieren. Die Beine bewegen sich frei. | Im Automatikmodus Aufbau bestätigen und **Freilauf · Motor starten** wählen. |
| Last | Der Proxi läuft mit Bodenkontakt auf einer ausreichend langen, freien Strecke. | Gleiche Richtung und möglichst gleicher Tastgrad wie im Freilauf. Antrieb und Beine frei laufen lassen. |

1. Im Reiter **Magnet-FFT** zunächst Stillstand aufnehmen. Das startet keinen Motor. Die Messung benötigt 50 passende Proben und anschließend 512 Messwerte.
2. Mit verbundener und neutraler Xbox den Aufbau für **Freilauf** bestätigen und die Aufnahme starten. In der Automatik stellt der Proxi Richtung und Tastgrad selbst ein. Der Motor läuft rund sechs Sekunden, maximal etwa sieben Sekunden. Erst nach dem Stopp den Aufbau für **Last** herstellen und separat bestätigen. **Last · Motor starten** bewegt den Roboter auf dem Boden. Strecke und Auslauf freihalten. Es gibt während des Prüfablaufs keine Hindernis- oder Kantenerkennung. Das Gerät kann Freilauf und Last nicht selbst unterscheiden.
3. In der Automatik stoppen **Abbrechen**, B, ein Eingriff per Xbox oder der Wechsel des Reiters den Antrieb. Die Firmware prüft fortlaufend die Verbindung, die Freigabe und das Zeitlimit. Ohne regelmäßige Rückmeldung des Dashboards stoppt der Lauf nach rund 0,8 Sekunden. Im manuellen Modus übernimmt die Xbox den Antrieb. Dann zum Stoppen loslassen oder B drücken. Die Messung akzeptiert einen ruhenden zweiten Motor und eine Abweichung von höchstens zehn Prozentpunkten vom Ziel.
4. Bei einer Abtastlücke, einem Sensorüberlauf oder abweichender Ansteuerung verwirft die Firmware den Block. Eine verlorene BLE-Nachricht lässt sich während derselben Verbindung aus dem RAM nachfordern. Nach einem Verbindungsabbruch bleiben bereits vollständig gespeicherte Aufnahmen auf dem Mac.
5. Die Messreihe wird unter `messungen/fft/` abgelegt. **Laden** öffnet eine vorhandene `session.json`. **Exportieren** legt zusätzlich eine Kopie samt Diagrammansicht an. Für eine andere Richtung oder Leistung eine neue Reihe beginnen. Aussagekräftiger wird der Vergleich mit mehreren Wiederholungen pro Zustand.

### Ergebnisse lesen

- **DC-Δ** zeigt die Veränderung des Mittelwerts gegenüber dem Stillstand. Bei XYZ kombiniert ist das die Länge der Differenz beider Mittelwertvektoren. Eine Änderung der Blickrichtung kann ebenfalls einen großen Wert verursachen.
- **AC-RMS** misst die Stärke der Schwankungen nach Abzug des Mittelwerts in µT oder mg. Bei XYZ kombiniert fließen die drei Achsen quadratisch ein. Die Anzeige Last gegenüber Freilauf ist die Differenz der beiden RMS-Werte.
- **Peak und Amplitude** benennen die stärkste Frequenz im ausgewählten Bereich und ihre Spitzenamplitude. Eine Spitze allein belegt keine Ursache. Erscheint sie auch in der Beschleunigung, ist eine mechanische Kopplung plausibel. Bleibt sie im Stillstand erhalten, zuerst Umgebungsquellen oder die Elektronik prüfen.
- **Rohfeld** zeigt die unveränderten Magnetfeldachsen im Roboterkoordinatensystem. **Korrigiertes Feld** zeigt den Eingang des Kursfilters mit den gerade aktiven Korrekturen. Bei konstanter PWM kann die Korrektur vor allem den Mittelwert verschieben, obwohl das Wechselanteilspektrum ähnlich bleibt.
- **XYZ kombiniert** bildet für jede Frequenz die Wurzel der Summe der quadrierten Achsenamplituden. **Betrag** berechnet zunächst den Feldbetrag je Zeitpunkt und transformiert dann diese Folge. Besonders bei Drehungen lohnt es sich, beide Darstellungen zu vergleichen. Bei Last kann eine Körperrotation im Erdmagnetfeld wie eine magnetische Störung aussehen.

### Abtastung und Grenzen

Die Firmware fordert beim LSM303AGR 100 Hz an und wartet für die Aufnahme auf das Datenbereit-Bit im Magnetometer-Statusregister. Die Zeitstempel erfassen den Zeitpunkt des Auslesens dieses Bits. 512 aufeinanderfolgende Proben entsprechen nominell 5,12 Sekunden und etwa 0,195 Hz Frequenzraster. Die tatsächliche Rate ergibt sich aus der Zeit zwischen erster und letzter Probe. Der Sensor läuft mit eigenem Takt. Der Beschleunigungssensor wird in demselben Durchlauf abgefragt, jedoch ohne garantierte Phasensynchronität. Die normale Kursschätzung läuft weiter mit etwa 20 Hz.

Der micro:bit berechnet für Rohfeld und korrigiertes Feld je Achse eine 512-Punkt-FFT mit Mittelwertabzug und periodischem Hann-Fenster. Die Spitzenamplituden sind einseitig und für den Fenstergewinn normiert. Die Firmware meldet den stärksten kombinierten Peak bis zur Abtastrate geteilt durch vier. Der Mac prüft die Werte gegen eine eigene NumPy-FFT. Die Rohpakete enthalten Messkennung, Index und CRC32. Im Export stehen die Zeitreihen je Zustand, die vollständigen Spektren, `vergleich.csv` mit Kennzahlen im Standardbereich und `session.json` mit Aufnahmeparametern.

Mit aktivierter Offsetkorrektur gibt [ST für den LSM303AGR, Tabelle 10](https://www.st.com/resource/en/datasheet/lsm303agr.pdf) eine nominelle Bandbreite von einem Viertel der Datenrate an. Daher ist der Standardbereich ungefähr 0 bis 25 Hz. **Bis Nyquist** erweitert ihn auf etwa 50 Hz. Dort ist mit einer Dämpfung zu rechnen. Höhere Frequenzen können als niedrigere Frequenzen erscheinen. Mit diesem Sensor lässt sich die 1-kHz-Motor-PWM nicht direkt auflösen. Das Dashboard aktiviert keine automatischen Sperrfilter.

### Klangwerkstatt

Beim Start steht der Softwarepegel auf 100 %. Der Regler verändert das Pulsverhältnis der einzelnen Töne bis höchstens 50 % und verwendet eine nichtlineare Kennlinie. 100 % am Regler entspricht der maximalen vorgesehenen Ansteuerung. Die tatsächliche Lautstärke hängt auch von Frequenz, Gehäuse und Lautsprecher ab. [micro:bit erklärt die PWM-Tonerzeugung](https://support.microbit.org/support/solutions/articles/19000125291-how-the-micro-bit-produces-sound-via-pwm).

Im Reiter **Klang** einen Sound auswählen, mit **Am Mac anhören** testen und den Regler mit **Pegel übernehmen** an den Proxi senden. Bei abweichendem Reglerwert lässt sich der neue Pegel auch direkt mit der Spieltaste übernehmen. Der gewählte Klang wird nach Bestätigung des Pegels abgespielt. Hörproben funktionieren bei verbundener, ruhender Xbox. Ab Build 33 funktionieren Hörprobe und IR-Umschaltung auch während der Anzeige H. Es dürfen weder Automatik noch Kalibrierung laufen. Das Dashboard ändert die Systemlautstärke des Mac nicht. Die Einstellung am Proxi gilt bis zum Neustart. **0 % schaltet auch Warnsignale stumm.** Während FFT-Aufnahme und Motorfeldmessung bleiben die Töne aus.

Die vier Gamepad-Tasten spielen **Frage & Antwort** (A), **Klick** (B), **Pixeltriller** (X) und **Radar** (Y). Die Hörprobe enthält außerdem die Motive für Start, Kopplung, Verbindung, Trennung, Fehler, Kalibrierung und Erfolg. Die digitale Vorschau wird aus den gleichen C-Tonfolgen erzeugt, ohne die Gehäuseakustik nachzubilden.

```bash
.venv/bin/python tools/proxi_sounds.py Proxi-Klangprobe.wav
```
