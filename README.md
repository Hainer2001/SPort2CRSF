# FrSky Smart.Port (S.Port) für ESP32-S3

Liest Telemetriedaten mehrerer FrSky-S.Port-Sensoren (FLVSS, FAS, Vario, GPS, ESC, …)
über **eine** Halbduplex-One-Wire-Leitung, gibt sie dekodiert über `Serial` aus und sendet sie
als **CRSF-Telemetrie** an einen **ELRS-Empfänger** – Anzeige auf einem **EdgeTX**-Sender.

## Funktionsweise
- **Physik:** 57600 Baud, 8N1, **invertiert**, Ruhepegel LOW. Invertierung erfolgt in der
  UART-Hardware des ESP32-S3 – kein externer Inverter nötig.
- **Halbduplex:** RX und TX liegen auf demselben GPIO. Zum Senden wird der TX-Ausgang
  über die GPIO-Matrix aufgeschaltet, danach wird der Pin wieder hochohmig (nur Eingang).
- **Master-Modus** (`SPORT_MASTER = true`): Der ESP32 pollt die Physical-IDs (0x00–0x1B)
  wie ein FrSky-Empfänger (`0x7E <ID>`), findet aktive Sensoren automatisch und fragt
  diese reihum ab; inaktive IDs werden regelmäßig neu gescannt.
- **Sniffer-Modus** (`SPORT_MASTER = false`): Nur mitlesen, wenn ein Empfänger Master ist.
- **Protokoll:** Byte-Stuffing (0x7D), CRC-Prüfung, Physical-ID-Parität, Dekodierung der
  gängigen Data-IDs (Alt, VSpd, Curr, VFAS, Zellen, Temp, RPM, Fuel, Acc, GPS, Airspeed,
  RB-Box, ESC, BEC). Unbekannte IDs werden als Rohwert ausgegeben.

## Verdrahtung
| S.Port-Sensor | ESP32-S3 |
|---|---|
| Signal (S) | GPIO 4 über ~1 kΩ Serienwiderstand, **kein Pull-up** (interner Pull-down genügt) |
| GND (−) | GND |
| + (Versorgung) | 5 V (Sensor-Versorgung, **nicht** an den ESP32-Pin) |

Hinweise:
- S.Port-Sensoren arbeiten auf der Signalleitung mit 3,3-V-Pegel. Sicherheitshalber den
  Pegel vorher messen; bei 5-V-Signalen einen Pegelwandler verwenden.
- Im Master-Modus **keinen Empfänger** am selben Bus betreiben (zwei Master kollidieren).

## CRSF-Telemetrie an ELRS-Empfänger → EdgeTX
Der ESP32 hängt am CRSF-UART des Empfängers wie sonst ein Flugcontroller.

| ELRS-Empfänger | ESP32-S3 |
|---|---|
| RX | GPIO 5 (`CRSF_TX_PIN`) |
| TX | GPIO 6 (`CRSF_RX_PIN`, nur Diagnose, optional) |
| GND | GND |
| 5 V | 5 V |

Empfänger-Einstellungen (ELRS-WebUI bzw. ELRS-Lua):
- *Serial Protocol*: **CRSF**, *UART baud*: **420000** (muss zu `CRSF_BAUD` passen).
- Telemetrie im Sender aktivieren (*Telem Ratio* nicht „Off“).

EdgeTX: *Modell → Telemetrie → Sensoren suchen*.

| S.Port-Wert | CRSF-Frame | EdgeTX-Sensor | Mindestversion |
|---|---|---|---|
| FLVSS-Zellen (bis 2 Sensoren) | 0x0E Cells | `Cels` (Einzelzellen) | ELRS 3.6, EdgeTX 2.11.2 |
| VFAS (sonst Zellsumme), Curr, mAh (integriert), Fuel | 0x08 Battery | `RxBt`, `Curr`, `Capa`, `Bat%` | ELRS 3.x |
| Alt + VSpd | 0x09 Baro (bzw. 0x07 Vario) | `Alt`, `VSpd` | ELRS 3.x |
| GPS | 0x02 GPS | `GPS`, `GSpd`, `Hdg`, `GAlt` | ELRS 3.x |
| Airspeed | 0x0A | `ASpd` | ELRS 3.6, EdgeTX 2.11.2 |
| T1, T2, ESC-Temp | 0x0D Temp | `Temp` | ELRS 3.6, EdgeTX 2.11.2 |
| RPM, ESC-RPM | 0x0C RPM | `RPM` | ELRS 3.6, EdgeTX 2.11.2 |

Hinweise:
- Mit ELRS **vor 3.6** werden nur GPS, Batterie, Baro/Vario weitergeleitet – die Einzelzellen
  fehlen dann, die Gesamtspannung kommt aber als `RxBt` an.
- Sobald der ESP32 Batterie-Frames sendet, meldet der Empfänger keine eigene `RxBt`-Spannung mehr.
- Die serielle Ausgabe zeigt „CRSF: … Empfänger verbunden“, wenn vom Empfänger gültige
  CRSF-Frames ankommen (TX des Empfängers an GPIO 6) – damit lassen sich Verdrahtung und Baudrate prüfen.
- Es wird nur gesendet, was in den letzten 2 s vom S.Port kam.

## Konfiguration
Alle Einstellungen in `SPort_ESP32S3/config.h` (Pin, UART, Modus, Poll-Timing, CRSF-Pins/Baudrate).

## Bauen & Flashen – Arduino IDE 1.8.x / 2.x
1. *Datei → Voreinstellungen → Zusätzliche Boardverwalter-URLs*:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
2. *Werkzeuge → Board → Boardverwalter*: „esp32“ von Espressif installieren
   (getestet mit 2.0.17 und 3.0.7).
3. `SPort_ESP32S3/SPort_ESP32S3.ino` öffnen (alle Dateien müssen im selben Ordner liegen).
4. Board: **ESP32S3 Dev Module**. Bei Ausgabe über den nativen USB-Port:
   *USB CDC On Boot → Enabled*. Serieller Monitor: 115200 Baud.

## Bauen & Flashen – PlatformIO
```
pio run -t upload
pio device monitor
```

## Struktur
Der gesamte Quellcode liegt im Sketch-Ordner `SPort_ESP32S3/` (PlatformIO nutzt ihn per `src_dir`):
- `SPortProtocol.*` – Parser, CRC, Physical-IDs (plattformunabhängig)
- `SPortTelemetry.*` – Dekodierung Data-ID → Wert/Einheit
- `SPortBus.*` – Halbduplex-UART-Treiber für ESP32-S3
- `CrsfTelemetry.*` – S.Port-Werte → CRSF-Frames (plattformunabhängig)
- `SPort_ESP32S3.ino` – Sensorsuche, Polling, CRSF-Ausgabe, serielle Ausgabe
- `test/host/test_sport.cpp` – PC-Test für Parser/Dekoder:
  `g++ -std=c++17 -I SPort_ESP32S3 test/host/test_sport.cpp SPort_ESP32S3/SPortProtocol.cpp SPort_ESP32S3/SPortTelemetry.cpp && ./a.out`
- `test/host/test_crsf.cpp` – PC-Test für die CRSF-Frames:
  `g++ -std=c++17 -I SPort_ESP32S3 test/host/test_crsf.cpp SPort_ESP32S3/CrsfTelemetry.cpp SPort_ESP32S3/SPortProtocol.cpp && ./a.out`

## Fehlersuche (CRC-Fehler)
- **Kein Pull-up** an der Signalleitung! Invertiertes S.Port ruht auf LOW; ein Pull-up
  erzeugt falsche Startbits → jede Antwort hat CRC-Fehler. Beim Start wird gewarnt.
- Im Master-Modus darf **kein Empfänger** am Bus hängen – sonst kollidieren zwei Master.
  Mit Empfänger: `SPORT_MASTER = false` (Sniffer).
- `SPORT_DEBUG_RAW = true` gibt die Rohbytes jeder Antwort in Hex aus
  (`RX OK : 7E <ID> 10 ...` bzw. `RX ERR: ...`).
- Erstes Byte nach `7E <ID>` ist nicht `10`/`00` → Signal kollidiert oder Pegel zu schwach.
  Nur Müll → Polarität prüfen (`SPORT_INVERTED`; bei externem Inverter auf `false`).
- Der Zähler „CRC-Fehler“ ist kumuliert – entscheidend ist das Verhältnis zu „Frames OK“.

## Lizenz

Copyright (c) 2026 Hainer2001

Dieses Projekt steht unter der GNU General Public License v3.0 oder neuer (GPL-3.0-or-later), siehe [LICENSE](LICENSE).
