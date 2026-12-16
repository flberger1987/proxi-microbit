# Tanzmodus ab Build 43

## Start in der Telemetrie

1. Im Reiter **Tanz** das gewünschte Stück auswählen. Für eine Einzeldrehung stattdessen den Zielkurs eingeben und **Kurs wählen** anklicken. Die Xbox muss verbunden sein. Sticks und Tasten loslassen. Falls H erscheint, die grüne A-Taste einmal kurz drücken und loslassen.
2. Den echten Proxi auf eine freie, ebene Bodenfläche stellen. Abstand zu Kanten halten, vorn und hinten Platz lassen und das Kabel locker führen. **Vorschau am Mac** spielt Bild und Ton ohne Bewegung ab.
3. **Am Proxi starten** anklicken. Erst nach Prüfung des Aufbaus die Schaltfläche **Fläche frei · Start bestätigen** anklicken. Dafür bleiben acht Sekunden. Die Firmware prüft Freiraum, Funk, Xbox und Sensoren erneut. Ein Klick, ein schneller Doppelklick oder eine Auswahl allein lösen keine Bewegung aus.
4. Zum Stoppen **Tanz stoppen**, einmal Menü auf der Xbox oder B am micro:bit drücken. Bei einem Start über den Mac bleibt der Reiter **Tanz** geöffnet. Ein Tabwechsel oder Ausbleiben der Bestätigungen stoppt die Bewegung. Für jeden weiteren Durchlauf erneut auswählen und bestätigen.

Das Dashboard zeigt den Grund für eine gesperrte Starttaste an. Bei einer älteren Firmware ist der Start per Dashboard nicht verfügbar. Die Verbindung zum Dashboard hat keine eigene Benutzerauthentifizierung. Das Gerät nur in kontrollierter Umgebung betreiben.

## Musik auf dem Proxi und geregelte Drehungen

1. **Freilauf** oder **Kehrtwende** im Reiter **Tanz** anklicken. **Vorschau am Mac** spielt das Stück ohne Bewegung. Die Simulation startet mit **Virtuell starten** auf der freien Fläche bei 1×. Die gemessenen Bewegungen werden dabei als Simulation gekennzeichnet.
2. Für den echten Tanz den Proxi auf ebenen, griffigen Boden stellen. Das Visier rundum freihalten, vor beiden IR-Sensoren mindestens 40 cm. Hinten und an Kanten fehlen Sensoren. Beim Drehen darf kein Kabel spannen. Auf einem Ständer kann der Proxi seinen Kurs nicht ändern. Die Regelung erkennt ausbleibende Drehung und bricht ab.
3. Xbox und Telemetrie verbinden, Sticks und Trigger loslassen. Falls H erscheint, die grüne A-Taste kurz antippen und loslassen. Den Reiter **Tanz** geöffnet lassen. Ab **Bereit** wie oben beschrieben am Mac starten. Alternativ auf der Xbox zweimal kurz Menü ☰ innerhalb von 0,6 s drücken. **Teilen** wechselt zu einer der drei eigenständigen Folgen. Der erste Schlag folgt nach einer Sekunde Vorlauf. Der Proxi spielt die einstimmige Fassung über seinen eingebauten Lautsprecher. Die Lautstärke wird unter **Klang** eingestellt. Das Dashboard bleibt während eines echten Tanzes stumm. Die Stereofassung läuft nur in der lokalen Vorschau und im Simulator. Der Proxi zeigt die LED-Bilder und führt den Bewegungsablauf aus.
4. Zum Abbruch einmal Menü oder B am micro:bit drücken. **Tanz stoppen** im Dashboard bricht ebenfalls ab. Die beiden langen Stücke und die Einzeldrehung stoppen auch beim Wechsel des Reiters oder spätestens nach 700 ms ohne neue Freigabe vom Mac. Nach dem Abbruch wieder neutral stellen und die Folge neu auswählen.

| Stück | Musik | Bewegung |
|---|---|---|
| Freilauf | 73,15 s · 120 BPM · e-Moll | 36 Takte. Sechs Vorwärts- und Rückwärtspaare, Drehungen bis ±9° relativ zur Startrichtung. |
| Kehrtwende | 32,50 s · 120 BPM · d-Moll | 16 Takte. Erst +10° und +20°, ein Schrittpaar, zurück über +10° auf 0°. Danach folgt die gespiegelte Figur. Insgesamt vier Schrittpaare. |

### Zielkurs

Für eine einzelne Drehung **Zielkurs** zwischen 0 und 359 Grad einstellen und **Kurs wählen** drücken. Das ist der absolute Winkel im Kompass des Proxi. Für die Choreografie beziehen sich die Zahlen auf die beim Start gemessene Richtung. Positive Differenzen bedeuten links, negative rechts. Die Drehung über den Nullpunkt nutzt den kürzeren Weg. Den Start am Mac bestätigen oder zweimal kurz Menü auf der Xbox drücken. Erst mit einem kleinen Winkel testen, etwa vom Istwert 355° auf 5°. Die Firmware endet nach dem Einregeln oder nach 16 Sekunden. Der Roboter fährt anschließend nicht los.

Der lokale Regler vergleicht den gefilterten Kurs mit dem Ziel, reduziert nahe dem Ziel die Leistung und schätzt den Auslauf aus der Drehrate. Bei einer Einzeldrehung wartet er nach dem Abschalten mindestens 550 ms. Er akzeptiert bis zu 3° Filterfehler, bis zu 5° Abweichung der direkten magnetischen Beobachtung und weniger als 5°/s Drehrate. Für kurze Drehungen bemisst der Regler den ersten Impuls nach dem gemessenen Drehweg. Bei 9° und Sanft sind anfangs etwa 150 ms vorgesehen. Nach mindestens 550 ms ohne Motorleistung kann der Proxi den Restwinkel einmal pro Takt nachregeln. Die Messung nach dem Abschalten dient zur Anpassung der folgenden Impulsdauer. Bei langsamem Antrieb wird die Auslaufzeit nachgeführt. Er verwirft den gelernten Wert beim nächsten Start. Ein unplausibler Kurs am Taktende, ein ausbleibender Drehfortschritt oder ein Hindernis stoppt die Folge. Die beiden Winkelwerte nutzen denselben Magnetometer. Es gibt keinen unabhängigen Drehsensor.

### Aufnahme und Zeitvergleich

Bei den beiden langen Stücken und dem Zielkurs speichert die App nach Ende oder Abbruch eine CSV unter **messungen/tanz/**. Sie enthält Zeit, Takt, Soll- und Istkurs, Winkelfehler, Drehrate, aus dem Motorbefehl berechneten Tastgrad, IR-Abstände, Playerposition und Abbruchgrund. Die Schaltfläche REC ist dafür nicht nötig. Die App zeichnet dabei weder Ton noch Kamerabilder auf. Die Aufzeichnung kann keine tatsächliche Schrittlänge messen.

Der Proxi gibt das Zeitraster vor. Bei echter Bewegung erzeugt die Firmware die Melodie in 5-ms-Schritten auf dem Gerät. Die Spalten für Playerposition und macOS-Zeitversatz bleiben dann leer. Die Simulation nutzt den Stereoplayer. Die gemeldete Position dieses Players hat eine eigene Zeitbasis, die in der Simulation laufend nachgeführt wird. Die CSV erfasst keine akustische Laufzeit der Lautsprecher.

### Toleranz bei den Tänzen

Die kleinen Drehungen von Freilauf gehen von der ursprünglichen Startrichtung aus. Bei höchstens 5° Abweichung bleibt der Motor aus. Nach einem Impuls wartet der Regler mindestens 550 ms. Er lässt höchstens einen kurzen Korrekturversuch im verbleibenden Takt zu. Für die schnelle Drehantwort vom Bodenversuch liegen die Obergrenzen bei 200 ms für den Hauptimpuls und 100 ms für die Korrektur, jeweils im 50-ms-Raster. Die Firmware lernt aus den Hauptimpulsen getrennt für links und rechts. Bei einem anhand der ersten Probe erkannten langsamen Antrieb steht die bisherige Regelung mit längerem Anlauf zur Verfügung.

Am Taktende darf der gefilterte Kurs um bis zu 10° und die direkte magnetische Beobachtung um bis zu 12° abweichen. Bei größeren Abweichungen stoppt die Folge. Die Toleranz gilt nur für die Tänze. **Zielkurs** bleibt genauer. Abstände und Zeitüberwachung sind unverändert.

### Schrittstöße

Die Telemetrie protokolliert die Beschleunigung in mg und die Gültigkeit des Kompasses getrennt. Hier bedeutet mg ein Tausendstel der Erdbeschleunigung. Die Firmware verwirft nach dem Einschalten die ersten drei Magnetometerwerte, bevor sie eine Feldreferenz einliest.

Bei einem kurzen, mäßigen Stoß im Schrittpaar schaltet die Firmware den aktuellen Gehimpuls ab. Er wird nicht nachgeholt. Bei starkem oder anhaltendem Stoß bricht sie ab und meldet die Erschütterung separat. Bei fehlendem Kompasswert, zu geringem Frontabstand oder ausbleibender Telemetrie greifen die bisherigen Stopps.

### Motorgeräusche

**Sanft** steuert die Motoren mit höchstens 68 % PWM an. Ein Gehimpuls dauert 400 ms. Im Normalprofil sind es 300 ms mit 88 % PWM und bis zu 84 % beim Drehen. Nahe dem Ziel wird die Drehleistung weiter reduziert. Bei unvollständigem Schritt die Folge beenden und mit ausgeschalteter Option vergleichen.

Bei acht kurzen Prüfstandsimpulsen ohne Bodenlast lag der gemessene Pegel mit 68 % PWM gegenüber dem Normalwert rechts um 3,1 dB, links um 2,4 dB und vorwärts um 2,3 dB niedriger. Rückwärts stieg er um 1,7 dB. Pro Richtung gibt es ein Paar mit gleicher Ansteuerdauer. Die Aussage gilt für die Aufnahmen dieses Aufbaus. Das Geräusch mit Bodenlast und das Verhalten bei den unterschiedlichen Impulszeiten der beiden Tanzprofile sind noch offen.

### Bodenversuch mit Build 43

Freilauf lief mit Sanft vollständig durch. Sechs Vorwärts- und sechs Rückwärtsimpulse wurden protokolliert. Die mittlere absolute Kursabweichung an den 26 Taktenden mit Ziel lag bei 1,9°, die größte bei 5,3°. Der Startkurs lag bei 149,5°, der letzte Messwert bei 147,6°. Beide Motoren und der Ton waren nach dem regulären Ende aus. Die Telemetrie belegt keinen exakten Fahrweg. Die Einzeldrehung und Kehrtwende wurden separat am virtuellen Proxi geprüft.

## Drei eigenständige Tänze auf dem Proxi

Pendel bleibt auf der Stelle. Doppelbeat und Orbit enthalten jeweils zwei kurze Schrittpaare. Jedes Paar besteht aus einem Vorwärtsimpuls, einem ganzen Pausenschlag und einem Rückwärtsimpuls. Geh- und Drehmotor laufen abwechselnd. Die LED-Matrix zeigt zwei Bilder pro Schlag. Der Lautsprecher setzt bei jedem Motorstart mindestens eine Sechzehntel aus. Der Tanz endet nach einem Durchgang. Auch bei symmetrischen Impulszeiten kann sich die Ausrichtung durch Boden und Reibung verändern.

### Start ohne Musik vom Mac

1. Den Proxi auf einer ebenen, freien Fläche mit Abstand zu Kanten aufstellen. Für den ersten Funktionstest besser aufbocken und die Beine frei lassen. Der Roboter erkennt keine Absturzkanten.
2. Xbox verbinden, Sticks und Trigger loslassen. Falls die Matrix H zeigt, kurz die grüne A-Taste antippen und die Augen abwarten. Beide IR-Sensoren müssen bei Pendel mehr als 25 cm, bei Doppelbeat und Orbit mindestens 40 cm messen. Seitlich und hinter dem Roboter ausreichend Platz lassen. Er hat hinten keine Abstandssensoren. Die Rückfahrt gleicht den Vorwärtsweg nur ungefähr aus.
3. **Teilen** wechselt zwischen den drei Folgen. Die Matrix zeigt die Nummer. Alternativ im Dashboard unter **Tanz** eine Karte auswählen. Die Auswahl startet keine Bewegung.
4. Zum Start die **Menü-Taste ☰ zweimal innerhalb von 0,6 Sekunden** kurz drücken und zwischendurch loslassen. Ein gehaltener Knopf zählt nur einmal.
5. Zum Stoppen genügt **einmal Menü** oder **B am micro:bit**. Danach die Steuerung neutral stellen.

| Nr. | Folge | Tempo | Länge | Bewegung, Licht und Klang |
|---|---|---|---|---|
| 1 | Pendel | 100 BPM | 32 Schläge · 19,2 s | 22 Drehimpulse. D-Moll-Motiv mit Tonhöhenrutschen, Blickwechsel, Motor-Solo und Herz-Finale. |
| 2 | Doppelbeat | 120 BPM | 40 Schläge · 20,0 s | 22 Drehimpulse und 2 Schrittpaare vor und zurück. Tiefer E-Moll-Puls, Oktaven, Schlagzeugpause und Blitzmuster. |
| 3 | Orbit | ca. 143 BPM | 48 Schläge · 20,16 s | 30 Drehimpulse und 2 Schrittpaare vor und zurück. Kreisende Lichtspur, gebrochene Akkorde, Motor-Solo und Sternenfinale. |

## Zusammenspiel mit den Motoren

Der Proxi lässt beim Anlaufen jedes Motors eine Lücke in der Melodie. Der Antrieb setzt den rhythmischen Akzent, höhere Töne folgen auf den Zwischenzählzeiten. In den Motor-Soli bleiben einzelne Schläge vollständig ohne Lautsprecherton. Für den Klang gibt es keine zusätzlichen Motorbefehle.

Orbit verwendet 420 ms je Schlag. Das entspricht 2,38 Hz. Als Anhaltspunkt diente die gemessene Schwingung von 2,36 Hz beim Vorwärtsgehen unter Last bei 60 % PWM. Diese Beschleunigungsmessung beschreibt den Takt der Mechanik. Die tatsächliche Geschwindigkeit bei 88 % PWM kann davon abweichen.

## Entstehung der Musik

Für die Komposition wurden sechs Motorgeräusche am aufgebockten Proxi mit eingeschalteter Batterie aufgenommen. Die kurzen Impulse für links, rechts, vorwärts und rückwärts liefern den Auftakt. Die längeren Aufnahmen vom Gehen und Drehen bei 100 % PWM sind im Mittelteil zu hören. Das Stück in e-Moll hat 36 Takte bei 120 BPM. Das Leitmotiv stammt aus Doppelbeat.

Die Firmware antwortet auf die Motoranschläge mit kurzen Tönen. Dazu werden markante Frequenzen aus den Aufnahmen um eine bis drei Oktaven abgesenkt. Die Werte hängen vom Aufbau, der Versorgung und der Last ab.

| Bewegung | Frequenz in der Aufnahme | Antwort des Lautsprechers |
|---|---:|---:|
| Links | 3.585 Hz | 448 Hz |
| Rechts | 3.629 Hz | 907 Hz |
| Vorwärts | 1.706 Hz | 853 Hz |
| Rückwärts | 2.104 Hz | 526 Hz |
| Schneller Gang | 3.133 Hz | 783 Hz |
| Schnelle Drehung | 1.636 Hz | 818 Hz |

Die Stereofassung ist ein eigenständiges Musikstück für den Mac. Der micro:bit spielt die einstimmigen Tonfolgen aus der Firmware, während die echten Motoren die rhythmischen Geräusche erzeugen. Die bearbeiteten Aufnahmen liegen in `tools/assets/proxi_motors/`.

Mit der Python-Umgebung aus der README lässt sich der Stereomix offline erzeugen. Vom Projektverzeichnis aus ausführen und einen freien Dateinamen wählen.

```sh
.venv/bin/python music/freilauf.py Freilauf.wav
```

Der Aufruf erzeugt eine Stereodatei mit 48 kHz und 16 Bit. Er nutzt die sechs WAV-Dateien im Projekt. Mikrofon, Bluetooth und USB bleiben dabei unbenutzt.

## Anzeige und Vorschau

**Vorschau am Mac** spielt Bild und Ton lokal. Mit **Motorgeräusche an/aus** lassen sich die Aufnahmen vor dem Abspielen am Mac ein- und ausschalten. Die Einstellung ändert die Antriebssteuerung am Roboter nicht. Die tatsächliche LED-Matrix am Gerät ist einfarbig. Der Reiter zeigt jeweils acht Schläge. Pfeile nach links und rechts markieren Drehimpulse, ↑ und ↓ markieren die Schritte vor und zurück. Punkte stehen für Pausen. Die Live-Ansicht wird aus der gemeldeten Position in der Folge berechnet. Der Ton am Gerät folgt dem unter **Klang** eingestellten Pegel. Die Mac-Vorschau hat einen eigenen festen Pegel.

**Tanz stoppen** beendet eine laufende Vorschau oder den Tanz am Proxi. Ein Tabwechsel beendet die Vorschau und alle am Mac gestarteten Bewegungen. Die drei eigenständigen Folgen laufen bei Xbox-Start unabhängig vom aktiven Reiter. Die Xbox kann den Tanz auch ohne geöffnetes Dashboard auslösen. **Virtuell starten** ist ausschließlich im Simulator sichtbar. Für den Test dort **Freie Fläche** und 1× wählen. Die virtuelle Xbox sendet die beiden Tastendrücke an die Host-Firmware.

## Abbruch und Wiederanlauf

- Stick, Trigger oder Steuerkreuz stoppen. Der Proxi übernimmt den manuellen Befehl erst nach erneuter Neutralstellung. Teilen wechselt die Folge nur außerhalb eines laufenden Tanzes.
- LB + RB, beide Sticktasten zusammen, B am micro:bit, Esc und Leertaste bleiben Stoppbefehle. Auch eine Richtungstaste der CHERRY unterbricht einen Tanz.
- Die Firmware prüft vor dem Start und während der Folge die IR-Werte, den Kurs und die Funkverbindung. Bei Hindernis innerhalb der Stoppschwelle, fehlenden Sensordaten, Verbindungsabbruch oder einer Zeitüberschreitung stoppt der Antrieb. Ein Abbruch wegen veralteter IR-Daten, fehlendem Kurs oder Überschreitung der Taktzeit wird getrennt angezeigt. Ein abgebrochener Tanz muss erneut gestartet werden.
- Navigation, Kopplung, Kalibrierung, FFT, Prüfautomatik und Firmware-Update haben Vorrang. Die Drehimpulse dauern 150 bis 300 ms mit 84 oder 92 % PWM. Doppelbeat geht bei den Schlägen 7 und 27 je 300 ms vorwärts und bei 9 und 29 je 300 ms zurück. Orbit nutzt je 250 ms bei den Schlägen 9 und 32 vorwärts sowie 11 und 34 rückwärts. Für die Gehimpulse gelten 88 % PWM. Zwischen den Impulsen liegen mindestens 150 ms Sollpause. Die Zahl der Impulse beschreibt keine garantierte mechanische Schrittlänge. Die Ablaufsteuerung arbeitet in 50-ms-Schritten.

## Technische Schnittstelle

Ab Build 40 fragt der Mac nach der Bestätigung über DANCE:ARM mit angehängtem Auswahlindex eine einmal gültige Kennung an. DARM meldet Index, Profileinstellung und vierstellige Kennung zurück. Der Mac prüft die Auswahl und sendet DANCE:GO mit derselben Kennung. Sie gilt weniger als 900 ms auf der anfragenden Verbindung. Stoppen, ein Wechsel der Folge, manuelle Eingaben oder ein abgelaufener Versuch entwerten die Kennung. Der Mechanismus verhindert versehentliche Wiederholung und ersetzt keine Authentifizierung. Der Lauf braucht regelmäßig DANCE:K und wird unabhängig davon am Gerät überwacht.

Die Auswahl der langen Stücke erfolgt mit `DANCE:F1` oder `DANCE:R1`, die einer einzelnen Drehung beispielsweise mit `DANCE:H1030` für 30°. Die erste Ziffer ist das Profil (1 für Sanft, 0 für Normal). Die Wahl allein bewegt das Gerät nicht. `DANCE:K` bestätigt die Anwesenheit des Mac, `DANCE?` liest ausschließlich den Zustand. Für diese drei neuen Modi enthalten die Antworten zwei Zusatzfelder. Das erste ist die Startzeit in Millisekunden auf der Geräteuhr einschließlich Vorlauf, das zweite kodiert zweimal den absoluten Kurs plus Profilbit. Bei den Liedern bleibt der Kursteil null.

### Bisherige Folgen

Der bestehende BLE-Dienst unterstützt DANCE? für den Status, DANCE:0 bis DANCE:2 für die Auswahl und DANCE:STOP zum Abbrechen. Ab Build 40 ist zusätzlich ein bestätigter Start am Dashboard möglich. Die vier Antwortfelder nach DANCE sind der nullbasierte Index, der Zustand, die verstrichene Zeit in ms und die Bestätigung. Die Folgen und LED-Muster stehen zusammen mit den Tonfolgen in sound_bank.c. Der Mac nutzt dieselbe Quelle für die Vorschau.
