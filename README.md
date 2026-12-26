# co2_buero

CO2-Ampel für ESP32 (Dev Module) – Uni/Büro-Überwachung.

- **MH-Z19B (PWM an Pin 5, Interrupt-erfasst)**: CO2-Messung alle 2 Minuten; serielle Verbindung nur für Infos in `setup()`
- **DHT22**: Temperatur und Luftfeuchte (eigene Routine mit Mikrosekunden-Timeouts), Messzyklus beim Display-Seitenwechsel
- **SSD1306 OLED** (I2C): Display mit Seitenwechsel und I2C-Wächter
- **LEDs**: CO2-Ampel (Grün <= 700 ppm, Gelb <= 1400 ppm, sonst Rot); interne Status-LED (GPIO 2) bleibt aus
- **WLAN**: eduroam (WPA2-Enterprise) zuerst, danach Launchpad (WPA2-PSK, optional)
- **Monitor**: HTTPS-POST an monitor3.uedasoft.com alle 5 Minuten (TLS mit fester Root-CA GTS Root R4 verifiziert, benoetigt gueltige NTP-Zeit)

## secrets.h

Zugangsdaten (eduroam, Launchpad) und Pondslider-Monitor-ValueIDs gehören in `secrets.h`
(Vorlage: `secrets.example.h`) und sind per `.gitignore` nicht versioniert.
