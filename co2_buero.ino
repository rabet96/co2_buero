/* CO2-Ampel (Uni): Sensoren, OLED, LEDs, Pondslider-Monitor
   Board: ESP32 Dev Module (AZ WROOM 32)

   basiert auf 2021-01-14 Heiko (unsinnsbasis.de)
    - MH-Z19B: CO2 (seriell) und Temperatur
    - DHT22:   Temperatur und Luftfeuchte

   V24 - Monitor-HTTPS mit fester Verifizierung: WiFiClientSecure mit
         Root-CA GTS Root R4 (MONITOR_CA_CERT); ohne gueltige Zeit (NTP)
         wird nicht gesendet, naechster Versuch nach 5 min.

   V23 - Status-LED des DevKit (GPIO 2) wird in setup() ausgeschaltet.

   V22 - CO2-Messung wieder per PWM (Pin 5, grün) statt seriell:
         Interrupt-erfasst wie im Wohnzimmer-Sketch, nicht blockierend.
         Serielle Verbindung (RX2/TX2) dient nur noch den Infos in setup().
         Die MH-Z19B-eigene Temperatur entfällt (Temperatur kommt vom DHT22).

   V21 - CO2-Messung alle 2 min über eigenen Intervall (MH-Z19B seriell);
         DHT22 bleibt beim Display-Seitenwechsel. Pondslider-ValueIDs stehen
         in secrets.h (MON_VALUEID_CO2/TEMP/HUM). MQTT ist in V18 entfernt
         und in diesem Sketch nicht enthalten.

   V20 - Absturzfix: Die Adafruit-DHT-Bibliothek sperrt beim Lesen die Interrupts und
         wartet auf einen nicht antwortenden Sensor so lange, dass der Interrupt-Watchdog
         auslöste (Neustartschleife). Ersetzt durch eigene DHT22-Routine mit
         Mikrosekunden-Timeouts (Sperre max. ~5 ms, ohne Sensor ~0,1 ms).

   V19 - WLAN: zuerst eduroam, ist es nicht vorhanden (oder klappt die Anmeldung
         nicht), danach Launchpad (WIFI_SSID/WIFI_PASSWORD aus secrets.h).
         Suche und Verbindungsaufbau laufen nicht blockierend, auch nach einem
         Verbindungsabbruch wird wieder in dieser Reihenfolge gewählt.

   V18 - Umbau von V17:
    - Zugangsdaten und CA-Zertifikat für eduroam stehen in secrets.h
      (Vorlage: secrets.example.h); Serverzertifikat wird geprüft.
    - loop() blockiert nicht mehr (kein delay(900/3500), kein pulseIn).
      Der PWM-Wert wurde nur geloggt, nicht angezeigt/gesendet -> entfernt.
    - Display: Seitenwechsel per millis(); Wächter prüft I2C und initialisiert
      das SSD1306 bei Fehlern, regelmäßig und nach jedem Senden neu.
    - Monitor-Senden funktioniert wieder: mqtt_send() und monitor_send()
      teilten sich in V17 eine Zeitvariable, dadurch wurde nie gesendet.
    - MQTT und Webserver (in V17 auskommentiert / "launchpad") entfernt.

   Display + LEDs aus von 22:00 bis 06:59.
*/

#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>

/* ------------------------------------------------------------
   Secrets (eduroam-Zugang, CA-Zertifikat). Fehlt secrets.h, wird mit
   Platzhaltern übersetzt (WLAN verbindet dann nicht).
   ------------------------------------------------------------ */
#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "secrets.h fehlt - bitte secrets.example.h nach secrets.h kopieren und ausfuellen"
#define WIFI_SSID_EDU "eduroam"
#define EAP_ANONYMOUS_IDENTITY "anonymous@example.com"
#define EAP_IDENTITY "BENUTZER@example.com"
#define EAP_PASSWORD "PASSWORT_EINTRAGEN"
#define EAP_VALIDATE_SERVER 0
static const char EAP_CA_CERT[] = "";
#endif
// Launchpad (normales WPA2-PSK-WLAN) ist optional: leere SSID = nicht verwenden
#ifndef WIFI_SSID
#define WIFI_SSID ""
#define WIFI_PASSWORD ""
#endif
#ifndef EAP_VALIDATE_SERVER
#define EAP_VALIDATE_SERVER 0
#endif

// Pondslider-Monitor ValueIDs: in secrets.h eintragen (Fallback = Platzhalter)
#ifndef MON_VALUEID_CO2
#define MON_VALUEID_CO2 "VALUEID_PPM_EINTRAGEN"
#endif
#ifndef MON_VALUEID_TEMP
#define MON_VALUEID_TEMP "VALUEID_TEMP_EINTRAGEN"
#endif
#ifndef MON_VALUEID_HUM
#define MON_VALUEID_HUM "VALUEID_HUM_EINTRAGEN"
#endif

/* ------------------------------------------------------------
   Konfiguration
   ------------------------------------------------------------ */
#define SERIAL_BAUDRATE 115200

constexpr uint32_t INTERVAL_MONITOR_MS = 300000UL;  // Monitor senden (5 Minuten)
constexpr uint32_t INTERVAL_CO2_MS = 120000UL;      // CO2-Messung (2 Minuten)

// Displayzeiten
constexpr uint32_t PAGE_ENV_MS = 5000;  // Seite 1: Datum, IP, Temp, Feuchte
constexpr uint32_t PAGE_CO2_MS = 5000;  // Seite 2: CO2

// Display-Wächter
constexpr uint32_t DISPLAY_REINIT_MS = 60000UL;  // SSD1306 regelmäßig neu initialisieren (0 = aus)
constexpr uint32_t DISPLAY_RETRY_MS = 5000UL;    // Neuversuch, wenn Display fehlt

// WLAN
constexpr uint32_t WIFI_BOOT_WAIT_MS = 45000UL;         // beim Start so lange auf ein WLAN warten
constexpr uint32_t WIFI_SCAN_TIMEOUT_MS = 15000UL;       // Netzsuche abbrechen
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000UL;    // Anmeldung abbrechen (eduroam braucht bis ~10 s)
constexpr uint32_t WIFI_RETRY_MS = 10000UL;              // Pause, wenn kein bekanntes Netz gefunden wurde
constexpr uint32_t WIFI_RESTART_MS = 300000UL;           // ohne WLAN so lange -> Neustart
constexpr bool HOME_CONFIGURED = sizeof(WIFI_SSID) > 1;  // Launchpad in secrets.h eingetragen?

// Ein-/Ausschaltzeit Display + LEDs
constexpr uint8_t H_AN = 7;    // ab 07:00
constexpr uint8_t H_AUS = 21;  // bis 21:59
#define TZ_POSIX "CET-1CEST,M3.5.0,M10.5.0/3"

/* ------------------------------------------------------------
   DHT22. - Temperatur und Feuchte
   ------------------------------------------------------------ */
#define DHTPIN 26
float temp = NAN, hum = NAN;
static portMUX_TYPE dhtMux = portMUX_INITIALIZER_UNLOCKED;
const char* dhtError = "";

// Wartet, solange der Pin 'level' hat. Rückgabe: Dauer in µs, -1 bei Timeout.
static inline int32_t dhtWaitWhile(int level, uint32_t timeoutUs) {
  uint32_t start = micros();
  while (digitalRead(DHTPIN) == level) {
    if (micros() - start > timeoutUs) return -1;
  }
  return (int32_t)(micros() - start);
}

// DHT22 lesen. Interrupts sind nur während der ~5 ms Datenübertragung gesperrt;
// antwortet kein Sensor, bricht die Routine nach ~100 µs ab.
bool dhtRead(float& t, float& h) {
  uint8_t data[5] = { 0, 0, 0, 0, 0 };

  pinMode(DHTPIN, OUTPUT);  // Startsignal: >= 1 ms LOW, dann kurz HIGH
  digitalWrite(DHTPIN, LOW);
  delay(2);
  digitalWrite(DHTPIN, HIGH);
  delayMicroseconds(30);
  pinMode(DHTPIN, INPUT_PULLUP);

  const char* err = nullptr;
  portENTER_CRITICAL(&dhtMux);
  do {
    if (dhtWaitWhile(HIGH, 100) < 0) { err = "keine Antwort (Sensor/Verkabelung?)"; break; }  // Sensor zieht LOW
    if (dhtWaitWhile(LOW, 120) < 0) { err = "Timeout Antwort-LOW"; break; }                   // ~80 µs
    if (dhtWaitWhile(HIGH, 120) < 0) { err = "Timeout Antwort-HIGH"; break; }                 // ~80 µs
    for (int i = 0; i < 40; i++) {
      if (dhtWaitWhile(LOW, 100) < 0) { err = "Timeout Bit-LOW"; break; }  // ~50 µs
      int32_t hi = dhtWaitWhile(HIGH, 120);                                // 26-28 µs = 0, ~70 µs = 1
      if (hi < 0) { err = "Timeout Bit-HIGH"; break; }
      data[i / 8] <<= 1;
      if (hi > 45) data[i / 8] |= 1;
    }
  } while (false);
  portEXIT_CRITICAL(&dhtMux);
  pinMode(DHTPIN, INPUT_PULLUP);  // Leitung im Ruhezustand HIGH

  if (!err && (uint8_t)(data[0] + data[1] + data[2] + data[3]) != data[4]) err = "Pruefsumme falsch";
  if (!err) {
    float hh = ((data[0] << 8) | data[1]) * 0.1f;
    float tt = (((data[2] & 0x7F) << 8) | data[3]) * 0.1f;
    if (data[2] & 0x80) tt = -tt;
    if (hh < 0 || hh > 100 || tt < -40 || tt > 80) err = "Wert unplausibel";
    else {
      h = hh;
      t = tt;
    }
  }
  dhtError = err ? err : "";
  return err == nullptr;
}
// Korrekturwerte, werden ADDIERT (V17: temp_adjust 2 / hum_adjust 10 wurden abgezogen).
// Name bewusst nicht TEMP_ADJUST: das ist ein Makro in MHZ19.h (= 40)!
constexpr float DHT_TEMP_OFFSET = -2.0f;
constexpr float DHT_HUM_OFFSET = -10.0f;

/* ------------------------------------------------------------
   MH-Z19B (UART2). - CO2
   ------------------------------------------------------------ */
#include <MHZ19.h>
#define RX2 16              // nur noch für Infos (Firmware/Messbereich), Messwert per PWM
#define TX2 17
#define MHZ19_BAUDRATE 9600
#define MHZ19_PROTOCOL SERIAL_8N1
#define MHZ19_PWM_PIN 5     // grün: PWM-Messwert
#define MHZ19_RANGE 5000
MHZ19 mhz19b;
int co2_ppm = 0;

// PWM-Erfassung per Interrupt (nicht blockierend)
static portMUX_TYPE pwmMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t isrRiseUs = 0, isrHighUs = 0;
static volatile bool isrTainted = false;
static volatile uint32_t pwmHighUs = 0, pwmPeriodUs = 0;  // letzter gültiger Zyklus
static volatile bool pwmValid = false;
static volatile bool dhtBusy = false;  // DHT-Lesen sperrt Interrupts -> Zyklus verwerfen

void IRAM_ATTR pwmIsr() {
  uint32_t now = micros();
  if (digitalRead(MHZ19_PWM_PIN)) {  // steigende Flanke: vorigen Zyklus abschließen
    if (isrRiseUs != 0 && isrHighUs != 0 && !isrTainted && !dhtBusy) {
      uint32_t period = now - isrRiseUs;
      if (period >= 950000UL && period <= 1050000UL) {  // MH-Z19B: ~1004 ms
        portENTER_CRITICAL_ISR(&pwmMux);
        pwmHighUs = isrHighUs;
        pwmPeriodUs = period;
        pwmValid = true;
        portEXIT_CRITICAL_ISR(&pwmMux);
      }
    }
    isrRiseUs = now;
    isrHighUs = 0;
    isrTainted = dhtBusy;
  } else if (isrRiseUs != 0) {  // fallende Flanke: Länge des HIGH-Pegels
    isrHighUs = now - isrRiseUs;
    if (dhtBusy) isrTainted = true;
  }
}

/* ------------------------------------------------------------
   SSD1306-OLED (I2C)
   ------------------------------------------------------------ */
#include <Adafruit_SSD1306.h>
#define DISPLAY_I2C_ADDRESS 0x3C
#define DISPLAY_WIDTH 128
#define DISPLAY_HEIGHT 64
Adafruit_SSD1306 display(DISPLAY_WIDTH, DISPLAY_HEIGHT, &Wire, -1);

enum Page : uint8_t { PAGE_ENV = 0, PAGE_CO2 = 1 };
Page currentPage = PAGE_CO2;  // erster Wechsel startet mit Seite 1
uint32_t pageSinceMs = 0;
bool displayOk = false;
bool displayOff = false;
bool displayRecoverRequested = false;
uint32_t displayLastInitMs = 0;
uint32_t displayLastTryMs = 0;

/* ------------------------------------------------------------
   LEDs (CO2-Ampel)
   ------------------------------------------------------------ */
#define LED_GREEN 32
#define LED_YELLOW 33
#define LED_RED 25
#define LED_STATUS 2  // interne Status-LED des DevKit, bleibt aus (LOW = aus)
#define LIMIT_GREEN 700
#define LIMIT_YELLOW 1400

/* ------------------------------------------------------------
   Zeit (ezTime)
   ------------------------------------------------------------ */
#include <ezTime.h>
Timezone myTZ;
bool offTime = false;  // true = Display + LEDs aus

/* ------------------------------------------------------------
   WLAN (eduroam, WPA2-Enterprise), Monitor
   ------------------------------------------------------------ */
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include "esp_eap_client.h"

enum Net : uint8_t { NET_NONE, NET_EDU, NET_HOME };
enum WifiPhase : uint8_t { WP_IDLE, WP_SCAN, WP_CONNECTING };
Net wifiNet = NET_NONE;         // gerade versuchtes/verbundenes Netz
Net wifiLastFailed = NET_NONE;  // zuletzt gescheitertes Netz (wird dann nachrangig behandelt)
WifiPhase wifiPhase = WP_IDLE;
uint32_t wifiPhaseSinceMs = 0;
uint32_t wifiNextTryMs = 0;

bool servicesStarted = false;
bool wifiLost = false;
uint32_t wifiLostSinceMs = 0;
uint32_t previousMillis_monitor = 0;
uint32_t previousMillis_co2 = 0;

/* Pondslider-Monitor: POST valueid, value */
const char* MONITOR_URL = "https://monitor3.uedasoft.com/postvalue.php";
// ValueIDs (ppm/temp/hum) kommen aus secrets.h: MON_VALUEID_CO2/TEMP/HUM

// Root-CA der Server-Kette (GTS Root R4, oeffentlich) fuer die TLS-Pruefung
static const char MONITOR_CA_CERT[] =
  "-----BEGIN CERTIFICATE-----\n"
  "MIIDejCCAmKgAwIBAgIQf+UwvzMTQ77dghYQST2KGzANBgkqhkiG9w0BAQsFADBX\n"
  "MQswCQYDVQQGEwJCRTEZMBcGA1UEChMQR2xvYmFsU2lnbiBudi1zYTEQMA4GA1UE\n"
  "CxMHUm9vdCBDQTEbMBkGA1UEAxMSR2xvYmFsU2lnbiBSb290IENBMB4XDTIzMTEx\n"
  "NTAzNDMyMVoXDTI4MDEyODAwMDA0MlowRzELMAkGA1UEBhMCVVMxIjAgBgNVBAoT\n"
  "GUdvb2dsZSBUcnVzdCBTZXJ2aWNlcyBMTEMxFDASBgNVBAMTC0dUUyBSb290IFI0\n"
  "MHYwEAYHKoZIzj0CAQYFK4EEACIDYgAE83Rzp2iLYK5DuDXFgTB7S0md+8Fhzube\n"
  "Rr1r1WEYNa5A3XP3iZEwWus87oV8okB2O6nGuEfYKueSkWpz6bFyOZ8pn6KY019e\n"
  "WIZlD6GEZQbR3IvJx3PIjGov5cSr0R2Ko4H/MIH8MA4GA1UdDwEB/wQEAwIBhjAd\n"
  "BgNVHSUEFjAUBggrBgEFBQcDAQYIKwYBBQUHAwIwDwYDVR0TAQH/BAUwAwEB/zAd\n"
  "BgNVHQ4EFgQUgEzW63T/STaj1dj8tT7FavCUHYwwHwYDVR0jBBgwFoAUYHtmGkUN\n"
  "l8qJUC99BM00qP/8/UswNgYIKwYBBQUHAQEEKjAoMCYGCCsGAQUFBzAChhpodHRw\n"
  "Oi8vaS5wa2kuZ29vZy9nc3IxLmNydDAtBgNVHR8EJjAkMCKgIKAehhxodHRwOi8v\n"
  "Yy5wa2kuZ29vZy9yL2dzcjEuY3JsMBMGA1UdIAQMMAowCAYGZ4EMAQIBMA0GCSqG\n"
  "SIb3DQEBCwUAA4IBAQAYQrsPBtYDh5bjP2OBDwmkoWhIDDkic574y04tfzHpn+cJ\n"
  "odI2D4SseesQ6bDrarZ7C30ddLibZatoKiws3UL9xnELz4ct92vID24FfVbiI1hY\n"
  "+SW6FoVHkNeWIP0GCbaM4C6uVdF5dTUsMVs/ZbzNnIdCp5Gxmx5ejvEau8otR/Cs\n"
  "kGN+hr/W5GvT1tMBjgWKZ1i4//emhA1JG1BbPzoLJQvyEotc03lXjTaCzv8mEbep\n"
  "8RqZ7a2CPsgRbuvTPBwcOMBBmuFeU88+FSBX6+7iP0il8b4Z0QFqIwwMHfs/L6K1\n"
  "vepuoxtGzi4CZ68zJpiq1UvSqTbFJjtbD4seiMHl\n"
  "-----END CERTIFICATE-----\n";

/* ------------------------------------------------------------
   Hilfsfunktionen
   ------------------------------------------------------------ */
static bool timeIsValid() {
  return timeStatus() != timeNotSet;
}

static const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "Power-On";
    case ESP_RST_EXT: return "extern";
    case ESP_RST_SW: return "Software-Reset";
    case ESP_RST_PANIC: return "PANIC/Absturz";
    case ESP_RST_INT_WDT: return "Interrupt-Watchdog";
    case ESP_RST_TASK_WDT: return "Task-Watchdog";
    case ESP_RST_WDT: return "Watchdog";
    case ESP_RST_DEEPSLEEP: return "Deep-Sleep";
    case ESP_RST_BROWNOUT: return "BROWNOUT (Spannungseinbruch)";
    default: return "unbekannt";
  }
}

/* ------------------------------------------------------------
   eduroam
   ------------------------------------------------------------ */
void connectEduroam() {
  esp_eap_client_set_identity((const uint8_t*)EAP_ANONYMOUS_IDENTITY, strlen(EAP_ANONYMOUS_IDENTITY));
  esp_eap_client_set_username((const uint8_t*)EAP_IDENTITY, strlen(EAP_IDENTITY));
  esp_eap_client_set_password((const uint8_t*)EAP_PASSWORD, strlen(EAP_PASSWORD));
#if EAP_VALIDATE_SERVER
  // Serverzertifikat prüfen. Die Uhr ist beim Start noch nicht gestellt (NTP kommt erst
  // nach dem WLAN) -> Gültigkeitsdatum des Zertifikats nicht prüfen.
  esp_eap_client_set_ca_cert((const uint8_t*)EAP_CA_CERT, strlen(EAP_CA_CERT) + 1);
  esp_eap_client_set_disable_time_check(true);
#endif
  esp_wifi_sta_enterprise_enable();
  WiFi.begin(WIFI_SSID_EDU);
}

void connectLaunchpad() {
  esp_wifi_sta_enterprise_disable();  // normales WPA2-PSK, kein Enterprise
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

/* ------------------------------------------------------------
   Messen
   ------------------------------------------------------------ */
// Nimmt den letzten gültigen PWM-Zyklus: CO2 = Range * (Th - 2ms) / (Zyklus - 4ms)
bool pwmReadCo2(int& ppm) {
  uint32_t high, period;
  bool ok;
  portENTER_CRITICAL(&pwmMux);
  high = pwmHighUs;
  period = pwmPeriodUs;
  ok = pwmValid;
  portEXIT_CRITICAL(&pwmMux);
  if (!ok) return false;
  float th = high / 1000.0f, tc = period / 1000.0f;
  float v = MHZ19_RANGE * (th - 2.0f) / (tc - 4.0f);
  if (v < 0) v = 0;
  if (v > MHZ19_RANGE) v = MHZ19_RANGE;
  ppm = (int)lroundf(v);
  return true;
}

void measureCo2() {
  int ppm;
  if (pwmReadCo2(ppm)) {
    co2_ppm = ppm;
    Serial.print("MH-Z19 CO2 pwm: ");
    Serial.println(co2_ppm);
  } else {
    Serial.println("MH-Z19 PWM: noch kein gueltiger Zyklus (alter Wert bleibt)");
  }

  int serialPpm = mhz19b.getConcentration();
  if (serialPpm >= 0) {
    Serial.print("MH-Z19 CO2 seriell: ");
    Serial.println(serialPpm);
  } else {
    Serial.println("MH-Z19 seriell: Messwert nicht verfuegbar");
  }
}

void measureDht() {
  // DHT22
  float t = NAN, h = NAN;
  dhtBusy = true;  // DHT-Lesen sperrt Interrupts -> PWM-Zyklus verwerfen
  bool dhtOk = dhtRead(t, h);
  dhtBusy = false;
  if (dhtOk) {
    temp = t + DHT_TEMP_OFFSET;
    hum = h + DHT_HUM_OFFSET;
    Serial.printf("DHT22 - Temperatur:  roh %.1f  Korrektur %+.1f  -> %.1f C\n", t, DHT_TEMP_OFFSET, temp);
    Serial.printf("DHT22 - Luftfeuchte: roh %.1f  Korrektur %+.1f  -> %.1f %%\n", h, DHT_HUM_OFFSET, hum);
  } else {
    Serial.printf("DHT22 Fehler: %s (alte Werte bleiben)\n", dhtError);
  }
}

/* ------------------------------------------------------------
   Display. - Temp und Hum analog Wohnzimmer
   ------------------------------------------------------------ */
bool displayProbe() {
  Wire.beginTransmission(DISPLAY_I2C_ADDRESS);
  return Wire.endTransmission() == 0;
}

void drawPageEnv() {
 display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  /* TEST: kein Datum und IP
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(timeIsValid() ? myTZ.dateTime("D, d.m.Y") : String("--"));
  display.setCursor(0, 10);
  if (WiFi.status() == WL_CONNECTED) display.print(WiFi.localIP());
  else display.print("kein WLAN");
  */
  // 128x64 in zwei Zeilen à 32 px: Beschriftung (8 px) darüber, Wert Größe 3 (24 px) darunter.

  // Zeile 1: Temperatur
  /* keine Beschriftung mehr, dafür TEMP in Zeile 0
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("Temperatur");
  display.setTextSize(3);
  display.setCursor(0, 8);
  */
 // Zeile 1: Temperatur
  display.setTextSize(3);
  display.setCursor(0, 0);
  display.print(temp, 1);
  int16_t x = display.getCursorX() + 4;
  display.drawCircle(x + 3, 4, 3, SSD1306_WHITE);  // Grad-Symbol gezeichnet
  display.setTextSize(2);
  display.setCursor(x + 10, 8);
  display.print("C");

  // Zeile 2: Luftfeuchte
/* kein Kopfzeile
  display.setTextSize(1);
  display.setCursor(0, 32);
  display.print("Feuchte");
  */
  // Zeile 2: Luftfeuchte
  display.setTextSize(3);
  display.setCursor(0, 32);
  display.print(hum, 1);
  x = display.getCursorX() + 4;
  display.setTextSize(2);
  display.setCursor(x, 40);
  display.print("%");
  display.display();
}

void drawPageCo2() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(10, 0);
  display.print(timeIsValid() ? myTZ.dateTime("G:i T ~(O~)") : String("--:--"));
  display.setCursor(30, 22);
  display.setTextSize(4);
  display.print(co2_ppm);
  display.setTextSize(1);
  display.setCursor(30, 56);
  display.print("Co2 / ppm ");
  display.display();
}

void drawCurrentPage() {
  if (!displayOk || displayOff) return;
  if (currentPage == PAGE_ENV) drawPageEnv();
  else drawPageCo2();
}

// Display neu initialisieren (nach Spannungseinbruch/I2C-Fehler bleibt es sonst dauerhaft dunkel)
bool displayInit() {
  if (!display.begin(SSD1306_SWITCHCAPVCC, DISPLAY_I2C_ADDRESS, true, false)) return false;
  display.clearDisplay();
  display.display();
  return true;
}

void displayRecover(bool resetBus) {
  if (resetBus) {
    Wire.end();
    delay(5);
    Wire.begin();
  }
  displayOk = displayInit();
  displayLastInitMs = millis();
  displayRecoverRequested = false;
  if (displayOk) {
    if (displayOff) display.ssd1306_command(SSD1306_DISPLAYOFF);
    else drawCurrentPage();
  } else {
    Serial.println("SSD1306 nicht gefunden");
  }
}

// einmal pro Sekunde
void displayService(uint32_t now) {
  if (!displayOk) {
    if (now - displayLastTryMs >= DISPLAY_RETRY_MS) {
      displayLastTryMs = now;
      displayRecover(true);
    }
    return;
  }
  if (!displayProbe()) {
    Serial.println("Display: I2C ohne Antwort -> Bus + Display neu initialisieren");
    displayRecover(true);
    return;
  }
  if (displayRecoverRequested || (DISPLAY_REINIT_MS && now - displayLastInitMs >= DISPLAY_REINIT_MS)) {
    displayRecover(false);
  }
}

// Seitenwechsel ohne delay: 3,5 s Seite 1, dann CO2 bis zum nächsten Zyklus
void displayPageService(uint32_t now) {
  uint32_t dur = (currentPage == PAGE_ENV) ? PAGE_ENV_MS : PAGE_CO2_MS;
  if (now - pageSinceMs < dur) return;
  pageSinceMs = now;
  currentPage = (currentPage == PAGE_ENV) ? PAGE_CO2 : PAGE_ENV;
  if (currentPage == PAGE_ENV) measureDht();  // DHT für Seite 1; CO2 läuft über INTERVAL_CO2_MS
  drawCurrentPage();
}

/* ------------------------------------------------------------
   LEDs, Ein-/Ausschaltzeit
   ------------------------------------------------------------ */
void updateLeds() {
  if (offTime) {
    digitalWrite(LED_RED, LOW);
    digitalWrite(LED_GREEN, LOW);
    digitalWrite(LED_YELLOW, LOW);
    return;
  }
  // grün bis 700 ppm, gelb bis 1400 ppm, rot darüber (Grenzwerte jeweils inklusive)
  digitalWrite(LED_GREEN, co2_ppm <= LIMIT_GREEN);
  digitalWrite(LED_YELLOW, co2_ppm > LIMIT_GREEN && co2_ppm <= LIMIT_YELLOW);
  digitalWrite(LED_RED, co2_ppm > LIMIT_YELLOW);
}

void updateTimeState() {
  bool off = false;
  if (timeIsValid()) {
    uint8_t h = myTZ.hour();
    off = (h < H_AN || h > H_AUS);
  }
  if (off == offTime) return;
  offTime = off;
  displayOff = off;  // vor dem Zeichnen setzen, drawCurrentPage() prüft es
  Serial.println(offTime ? "Display + LEDs aus" : "Display + LEDs an");
  if (displayOk) {
    if (offTime) {
      display.ssd1306_command(SSD1306_DISPLAYOFF);
    } else {
      display.ssd1306_command(SSD1306_DISPLAYON);
      drawCurrentPage();
    }
  }
}

/* ------------------------------------------------------------
   Monitor senden
   ------------------------------------------------------------ */
void monitorSend() {
  if (WiFi.status() != WL_CONNECTED) return;  // bleibt fällig, bis WLAN wieder da ist
  previousMillis_monitor = millis();
  if (!timeIsValid()) {
    Serial.println("Monitor: keine gueltige Zeit - TLS-Zertifikatspruefung nicht moeglich");
    return;  // naechster Versuch in 5 min
  }

  WiFiClientSecure client;  // HTTPS mit fester Root-CA (GTS Root R4)
  client.setCACert(MONITOR_CA_CERT);
  HTTPClient http;
  String httpRequestData;
  int httpResponseCode;

  // CO2
  http.begin(client, MONITOR_URL);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  httpRequestData = "valueid=" + String(MON_VALUEID_CO2) + "&value=" + String(co2_ppm);
  httpResponseCode = http.POST(httpRequestData);
  Serial.print("gesendete Co2-Daten an Monitor: ");
  Serial.println(httpRequestData);
  Serial.print("HTTP Response code from Monitor: ");
  Serial.println(httpResponseCode);
  Serial.println(" ");
  http.end();

  // Temperatur
  if (!isnan(temp)) {
    http.begin(client, MONITOR_URL);
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");
    httpRequestData = "valueid=" + String(MON_VALUEID_TEMP) + "&value=" + String(temp, 2);
    httpResponseCode = http.POST(httpRequestData);
    Serial.print("gesendete Temperatur an Monitor: ");
    Serial.println(httpRequestData);
    Serial.print("HTTP Response code from Monitor: ");
    Serial.println(httpResponseCode);
    Serial.println(" ");
    http.end();
  }

  // Luftfeuchte
  if (!isnan(hum)) {
    http.begin(client, MONITOR_URL);
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");
    httpRequestData = "valueid=" + String(MON_VALUEID_HUM) + "&value=" + String(hum, 2);
    httpResponseCode = http.POST(httpRequestData);
    Serial.print("gesendete Feuchtigkeit an Monitor: ");
    Serial.println(httpRequestData);
    Serial.print("HTTP Response code from Monitor: ");
    Serial.println(httpResponseCode);
    Serial.println(" ");
    http.end();
  }

  displayRecoverRequested = true;  // WLAN-Stromspitzen: Display danach neu initialisieren
}

/* ------------------------------------------------------------
   WLAN-Überwachung
   ------------------------------------------------------------ */
void onWifiConnected() {
  Serial.print("WiFi connected: ");
  Serial.print(WiFi.SSID());
  Serial.print(", IP address: ");
  Serial.println(WiFi.localIP());
  Serial.println("Zeit per NTP holen ...");
  waitForSync(10);  // max. 10 s
  Serial.print("Zeit Deutschland: ");
  Serial.println(myTZ.dateTime());
  servicesStarted = true;
  displayRecoverRequested = true;
}

// Nicht blockierend. Reihenfolge: eduroam, dann Launchpad.
// Ein Netz, bei dem die Anmeldung gerade scheiterte, wird nachrangig behandelt.
void wifiService(uint32_t now) {
  if (WiFi.status() == WL_CONNECTED) {
    wifiLost = false;
    wifiPhase = WP_IDLE;
    wifiLastFailed = NET_NONE;
    if (!servicesStarted) onWifiConnected();
    return;
  }

  if (!wifiLost) {
    wifiLost = true;
    wifiLostSinceMs = now;
  } else if (now - wifiLostSinceMs >= WIFI_RESTART_MS) {
    Serial.println("WLAN seit 5 min weg -> Neustart");
    ESP.restart();
  }

  switch (wifiPhase) {
    case WP_IDLE:
      if ((int32_t)(now - wifiNextTryMs) < 0) return;
      Serial.println("WLAN-Suche ...");
      if (WiFi.scanNetworks(true) == WIFI_SCAN_FAILED) {  // asynchron
        wifiNextTryMs = now + WIFI_RETRY_MS;
        return;
      }
      wifiPhase = WP_SCAN;
      wifiPhaseSinceMs = now;
      break;

    case WP_SCAN: {
      int n = WiFi.scanComplete();
      if (n == WIFI_SCAN_RUNNING) {
        if (now - wifiPhaseSinceMs >= WIFI_SCAN_TIMEOUT_MS) {
          WiFi.scanDelete();
          wifiPhase = WP_IDLE;
          wifiNextTryMs = now + WIFI_RETRY_MS;
        }
        return;
      }
      bool eduFound = false, homeFound = false;
      for (int i = 0; i < n; i++) {
        String ssid = WiFi.SSID(i);
        if (ssid == WIFI_SSID_EDU) eduFound = true;
        if (HOME_CONFIGURED && ssid == WIFI_SSID) homeFound = true;
      }
      WiFi.scanDelete();

      Net pick = NET_NONE;
      if (eduFound && wifiLastFailed != NET_EDU) pick = NET_EDU;
      else if (homeFound && wifiLastFailed != NET_HOME) pick = NET_HOME;
      else if (eduFound) pick = NET_EDU;
      else if (homeFound) pick = NET_HOME;

      if (pick == NET_NONE) {
        Serial.println("Weder eduroam noch Launchpad gefunden");
        wifiPhase = WP_IDLE;
        wifiNextTryMs = now + WIFI_RETRY_MS;
        return;
      }
      wifiNet = pick;
      WiFi.disconnect(false);
      if (pick == NET_EDU) {
        Serial.println("Verbinde eduroam ...");
        connectEduroam();
      } else {
        Serial.println("Verbinde Launchpad ...");
        connectLaunchpad();
      }
      wifiPhase = WP_CONNECTING;
      wifiPhaseSinceMs = now;
      break;
    }

    case WP_CONNECTING:
      if (now - wifiPhaseSinceMs >= WIFI_CONNECT_TIMEOUT_MS) {
        Serial.println(wifiNet == NET_EDU ? "eduroam: Anmeldung fehlgeschlagen" : "Launchpad: Anmeldung fehlgeschlagen");
        WiFi.disconnect(false);
        wifiLastFailed = wifiNet;
        wifiPhase = WP_IDLE;
        wifiNextTryMs = now;  // sofort das nächste Netz versuchen
      }
      break;
  }
}

/* ------------------------------------------------------------
   Testbild beim Start
   ------------------------------------------------------------ */
static void sweep(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
  display.drawLine(x0, y0, x1, y1, SSD1306_WHITE);
  display.display();
  delay(1);
}

void testdrawline() {
  const int16_t w = display.width(), h = display.height();
  int16_t i;
  display.clearDisplay();
  for (i = 0; i < w; i += 4) sweep(0, 0, i, h - 1);
  for (i = 0; i < h; i += 4) sweep(0, 0, w - 1, i);
  delay(250);
  display.clearDisplay();
  for (i = 0; i < w; i += 4) sweep(0, h - 1, i, 0);
  for (i = h - 1; i >= 0; i -= 4) sweep(0, h - 1, w - 1, i);
  delay(250);
  display.clearDisplay();
  for (i = w - 1; i >= 0; i -= 4) sweep(w - 1, h - 1, i, 0);
  for (i = h - 1; i >= 0; i -= 4) sweep(w - 1, h - 1, 0, i);
  delay(250);
  display.clearDisplay();
  for (i = 0; i < h; i += 4) sweep(w - 1, 0, 0, i);
  for (i = 0; i < w; i += 4) sweep(w - 1, 0, i, h - 1);
  Serial.println("Display Demo Ende");
}

/* ------------------------------------------------------------
   SETUP
   ------------------------------------------------------------ */
void setup() {
  Serial.begin(SERIAL_BAUDRATE);
  delay(500);
  Serial.println("\n\n--- Setup ---");
  Serial.print("Reset-Grund: ");
  Serial.println(resetReasonText());

  // Status-LED des DevKit ausschalten
  pinMode(LED_STATUS, OUTPUT);
  digitalWrite(LED_STATUS, LOW);

  // LEDs: alle an (Lampentest)
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_YELLOW, HIGH);
  Serial.println("LEDs initialisiert");

  // Display (fehlt es, läuft der Rest trotzdem; der Wächter versucht es weiter)
  Wire.begin();
  if (displayInit()) {
    displayOk = true;
    displayLastInitMs = millis();
    testdrawline();
    Serial.println("Display SSD1306 initialisiert");
  } else {
    Serial.println("SSD1306 nicht gefunden");
  }

  // Zeitzone (offline, kein Zeitzonen-Server nötig)
  myTZ.setPosix(String(TZ_POSIX));

  // WLAN: eduroam, sonst Launchpad. Beim Start bis zu 45 s warten, danach macht loop() weiter.
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);  // Netzwahl übernimmt wifiService()
  WiFi.disconnect(false);
  if (displayOk) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print("Suche WLAN ...");
    display.display();
  }
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_BOOT_WAIT_MS) {
    wifiService(millis());
    delay(100);
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? "WLAN verbunden" : "noch kein WLAN - loop() macht weiter");

  // Sensoren
  pinMode(DHTPIN, INPUT_PULLUP);
  Serial.println("Initialisierung DHT22");

  Serial2.begin(MHZ19_BAUDRATE, MHZ19_PROTOCOL, RX2, TX2);
  mhz19b.begin(Serial2);
  char version[4];
  mhz19b.getVersion(version);
  Serial.print("--------------------\nMH-Z19B Firmware Version: ");
  for (int i = 0; i < 4; i++) {
    Serial.print(version[i]);
    if (i == 1) Serial.print(".");
  }
  Serial.print("\nMH-Z19B Messbereich: ");
  Serial.println(mhz19b.getRange());
  Serial.print("MH-Z19B Autokalibrierung (ABC): ");
  Serial.println(mhz19b.getABC() ? "AN" : "AUS");
  Serial.println("--------------------");

  // LED-Test beenden
  digitalWrite(LED_RED, LOW);
  delay(500);
  digitalWrite(LED_YELLOW, LOW);
  delay(500);
  digitalWrite(LED_GREEN, LOW);

  // CO2-Messung per PWM (Interrupt, nicht blockierend)
  pinMode(MHZ19_PWM_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(MHZ19_PWM_PIN), pwmIsr, CHANGE);

  // erste Messung: auf ersten gültigen PWM-Zyklus warten (max. 3 s)
  t0 = millis();
  while (!pwmValid && millis() - t0 < 3000) delay(10);
  measureCo2();
  measureDht();

  uint32_t now = millis();
  previousMillis_co2 = previousMillis_monitor = now;
  pageSinceMs = now;
  currentPage = PAGE_ENV;  // Start mit Seite 1
  drawCurrentPage();
}

/* ------------------------------------------------------------
   LOOP - nichts blockiert länger als wenige ms (außer HTTPS-Senden, begrenzt durch Timeouts)
   ------------------------------------------------------------ */
void loop() {
  static uint32_t lastTickMs = 0, lastLogMs = 0;
  uint32_t now = millis();

  wifiService(now);
  if (servicesStarted && WiFi.status() == WL_CONNECTED) events();  // ezTime: NTP-Nachsynchronisation

  // einmal pro Sekunde: Zeitsteuerung, LEDs, Display-Wächter
  if (now - lastTickMs >= 1000) {
    lastTickMs = now;
    updateTimeState();
    updateLeds();
    displayService(now);
  }

  displayPageService(now);

  if (now - previousMillis_co2 >= INTERVAL_CO2_MS) {
    previousMillis_co2 = now;
    measureCo2();
  }
  if (now - previousMillis_monitor >= INTERVAL_MONITOR_MS) monitorSend();

  // Statuszeile alle 30 s
  if (now - lastLogMs >= 30000) {
    lastLogMs = now;
    Serial.printf("[%lus] T=%.1f H=%.1f CO2=%d | WiFi=%d %s RSSI=%d | Disp=%s%s | heap=%u\n",
                  (unsigned long)(now / 1000), temp, hum, co2_ppm,
                  (int)WiFi.status(), WiFi.status() == WL_CONNECTED ? WiFi.SSID().c_str() : "-", WiFi.RSSI(),
                  displayOk ? "ok" : "FEHLT", offTime ? "(aus)" : "", (unsigned)ESP.getFreeHeap());
  }

  delay(2);
}
