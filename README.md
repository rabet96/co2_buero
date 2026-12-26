# co2_buero

CO2-Ampel für ESP32 (Dev Module) – Büro/Raum-Überwachung.

- **MH-Z19B**: CO2 über PWM (Interrupt-erfasst), Infos über UART2
- **DHT22**: Temperatur und Luftfeuchte
- **SSD1306 OLED** (I2C): Display mit Seitenwechsel, Wächter initialisiert bei I2C-Fehlern neu
- **LEDs**: CO2-Ampel (Grün < 700 ppm, Gelb < 1400 ppm, sonst Rot) plus Feuchte-Warnung
- **MQTT**: Versand der Werte an einen Broker (Standard: Raspberry at 192.168.178.44)
- **Monitor**: HTTPS-POST an monitor3.uedasoft.com
- **Webserver**: OTA-Update mit HTTP-Basic-Auth

## sketch

`co2_buero.ino` – aktueller Stand:

- CO2-Messung alle 2 Minuten
- MQTT-Versand alle 10 Minuten, **nur wenn mit WLAN „LAUNCHPAD“ verbunden**; sonst wird der Termin übersprungen (kein Nachholen)
- Display + LEDs zeitgesteuert ein/aus

Zugangsdaten (WLAN, Admin-Login) und Pondslider-Monitor-ValueIDs gehören in `secrets.h` (Vorlage: `secrets.example.h`) und sind nicht versioniert.
