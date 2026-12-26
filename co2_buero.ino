/* CO2-Ampel: Sensoren abfragen, OLED, LEDs, MQTT, Pondslider-Monitor, Web-Update
   Board: ESP32 Dev Module (AZ WROOM 32)


  mit CLAUDE, 21.12.2026 

   basiert auf 2021-01-14 Heiko (unsinnsbasis.de)
    - MH-Z19B: CO2 (PWM) und Temperatur
    - DHT22:   Temperatur und Luftfeuchte

   V06 - Umbau gegen sporadisch ausgehendes Display:
    - loop() blockiert nicht mehr (kein delay(1000/900/3500), kein pulseIn,
      keine Endlosschleifen bei WLAN/MQTT). Alles läuft über millis().
    - CO2-PWM wird per Interrupt erfasst statt per pulseIn (blockierte bis ~3 s).
    - Display: Seitenwechsel als Zustandsautomat; Wächter prüft die I2C-Verbindung
      und initialisiert das SSD1306 bei Fehlern, regelmäßig und nach jedem
      Netzwerk-Senden (Stromspitzen!) neu.
      manuell Zeit angwpasst auf 5000
    - Zugangsdaten, Admin-Login und Monitor-ValueIDs in secrets.h (siehe secrets.example.h).
    - Webserver: echte HTTP-Basic-Auth statt Passwortprüfung im Browser.

   V07 - MQTT nur bei WLAN "LAUNCHPAD":
    - CO2-Messung alle 2 min (INTERVAL_CO2_MS = 120000),
    - MQTT senden nur, wenn mit SSID "LAUNCHPAD" verbunden (MQTT_WIFI_SSID);
      sonst wird der Sendetermin uebersprungen (kein nachtraegliches Senden).
   Unverändert: MQTT und Monitor alle 10 min,
                Display 5s Temp/Feuchte, danach 5s CO2,
                Display + LEDs aus von 20:00 bis 06:59.
*/

#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>

/* ------------------------------------------------------------
   Secrets (WLAN, Admin-Login, Monitor-ValueIDs). Fehlt secrets.h, wird mit
   Platzhaltern übersetzt (WLAN verbindet dann nicht).
   ------------------------------------------------------------ */
#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "secrets.h fehlt - bitte secrets.example.h nach secrets.h kopieren und ausfuellen"
#define WIFI_SSID "SSID_EINTRAGEN"
#define WIFI_PASSWORD "PASSWORT_EINTRAGEN"
#define ADMIN_USER "admin"
#define ADMIN_PASSWORD "bitte-aendern"
#define MON_VALUEID_CO2 "VALUEID_PPM_EINTRAGEN"
#define MON_VALUEID_TEMP "VALUEID_TEMP_EINTRAGEN"
#define MON_VALUEID_HUM "VALUEID_HUM_EINTRAGEN"
#endif

#ifndef MQTT_SERVER
#define MQTT_SERVER "192.168.178.44"  // raspberry
#endif

// MQTT nur senden, wenn mit dieser SSID verbunden (sonst: Termin ueberspringen)
#ifndef MQTT_WIFI_SSID
#define MQTT_WIFI_SSID "LAUNCHPAD"
#endif

/* ------------------------------------------------------------
   Konfiguration
   ------------------------------------------------------------ */
#define SERIAL_BAUDRATE 115200

// --- Intervalle ---
constexpr uint32_t INTERVAL_CO2_MS = 120000UL;      // CO2-Messung (2 Minuten)
constexpr uint32_t INTERVAL_MQTT_MS = 600000UL;     // MQTT senden (10 Minuten)
constexpr uint32_t INTERVAL_MONITOR_MS = 600000UL;  // Monitor senden (10 Minuten)

// --- Displayzeiten (unverändert) ---
constexpr uint32_t PAGE_ENV_MS = 5000;  // Seite 1: Temp + Feuchte
constexpr uint32_t PAGE_CO2_MS = 5000;  // Seite 2: CO2 (bisher: delay 900 + 1000 + Messzeit)

// --- Display-Wächter ---
constexpr uint32_t DISPLAY_REINIT_MS = 60000UL;  // SSD1306 regelmäßig neu initialisieren (0 = aus)
constexpr uint32_t DISPLAY_RETRY_MS = 5000UL;    // Neuversuch, wenn Display fehlt

// --- Netzwerk ---
constexpr uint32_t WIFI_RESTART_MS = 300000UL;  // ohne WLAN so lange -> Neustart
constexpr uint32_t WIFI_BOOT_WAIT_MS = 20000UL;
constexpr uint32_t MQTT_RETRY_MS = 15000UL;
// Sendeleistung begrenzen senkt Stromspitzen (Brownout-Verdacht). 0 = Standard
#define WIFI_TX_POWER_LIMIT 0  // z.B. WIFI_POWER_11dBm

// --- Ein-/Ausschaltzeit Display + LEDs ---
constexpr uint8_t H_AN = 7;    // ab 07:00
constexpr uint8_t H_AUS = 19;  // bis 21:59
#define TZ_POSIX "CET-1CEST,M3.5.0,M10.5.0/3"

/* ------------------------------------------------------------
   DHT22
   ------------------------------------------------------------ */
#include <Adafruit_Sensor.h>
#include <DHT.h>
#define DHTPIN 26  // Kabel weiss
#define DHTTYPE DHT22
DHT dht(DHTPIN, DHTTYPE);
float temp = NAN, hum = NAN;
// Korrekturwerte (Name bewusst nicht TEMP_ADJUST: das ist ein Makro in MHZ19.h = 40!), werden ADDIERT: +1.5 = Anzeige 1,5 höher, -2.0 = Anzeige 2 niedriger
constexpr float DHT_TEMP_OFFSET = 0.0f;
constexpr float DHT_HUM_OFFSET = 0.0f;

/* ------------------------------------------------------------
   MH-Z19B (UART2 für Infos, PWM für Messwert)
   ------------------------------------------------------------ */
#include <MHZ19.h>
#define RX2 16          // gelb
#define TX2 17          // blaun
#define MHZ19_BAUDRATE 9600
#define MHZ19_PROTOCOL SERIAL_8N1
#define MHZ19_RANGE 5000
#define MHZ19_PWM_PIN 5 // grün
MHZ19 mhz19b;
int co2_pwm = 0;  // PWM wird genutzt (braunes Kabel)

// PWM-Erfassung per Interrupt
static portMUX_TYPE pwmMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t isrRiseUs = 0, isrHighUs = 0;
static volatile bool isrTainted = false;
static volatile uint32_t pwmHighUs = 0, pwmPeriodUs = 0;  // letzter gültiger Zyklus
static volatile bool pwmValid = false;
static volatile bool dhtBusy = false;  // DHT-Lesen sperrt Interrupts ~4 ms -> Zyklus verwerfen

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
Page currentPage = PAGE_CO2;  // erster Wechsel in loop() startet mit Seite 1
uint32_t pageSinceMs = 0;
bool displayOk = false;
bool displayOff = false;
bool displayRecoverRequested = false;
uint32_t displayLastInitMs = 0;
uint32_t displayLastTryMs = 0;

/* ------------------------------------------------------------
   LEDs
   ------------------------------------------------------------ */
#define LED_GREEN 32
#define LED_YELLOW 33
#define LED_RED 25
#define LED_H_YELLOW 2  // = interne LED
#define LED_H_RED 15
#define LIMIT_GREEN 700
#define LIMIT_YELLOW 1400
#define LIMIT_HUM1 60
#define LIMIT_HUM2 65

/* ------------------------------------------------------------
   Zeit (ezTime)
   ------------------------------------------------------------ */
#include <ezTime.h>
Timezone myTZ;
bool offTime = false;  // true = Display + LEDs aus

/* ------------------------------------------------------------
   WLAN, MQTT, Webserver
   ------------------------------------------------------------ */
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClient.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <ArduinoOTA.h>

const char* hostlcl = "esp32_co2";
WiFiClient espClient;
PubSubClient client(espClient);
WebServer server(80);

bool servicesStarted = false;
uint32_t wifiLostSinceMs = 0;
bool wifiLost = false;
uint32_t restartAtMs = 0;
bool otaAuthOk = false;

#define MQTT_CLIENT_ID "esp32_co2"
char co2String[12], tempString[12], humString[12];
uint32_t lastMqttTryMs = (uint32_t)(0 - MQTT_RETRY_MS);

uint32_t previousMillis_co2 = 0;
uint32_t previousMillis_mqtt = 0;
uint32_t previousMillis_monitor = 0;

/* Style + Update-Seite */
String style =
  "<style>#file-input,input{width:100%;height:44px;border-radius:4px;margin:10px auto;font-size:15px}"
  "input{background:#f1f1f1;border:0;padding:0 15px}body{background:#3498db;font-family:sans-serif;font-size:14px;color:#777}"
  "#file-input{padding:0;border:1px solid #ddd;line-height:44px;text-align:left;display:block;cursor:pointer}"
  "#bar,#prgbar{background-color:#f1f1f1;border-radius:10px}#bar{background-color:#3498db;width:0%;height:10px}"
  "form{background:#fff;max-width:258px;margin:75px auto;padding:30px;border-radius:5px;text-align:center}"
  ".btn{background:#3498db;color:#fff;cursor:pointer}</style>";

String serverIndex =
  "<script src='https://ajax.googleapis.com/ajax/libs/jquery/3.2.1/jquery.min.js'></script>"
  "<title>CO2 Wohnzimmer</title>"
  "<form method='POST' action='#' enctype='multipart/form-data' id='upload_form'>"
  "<h1>CO2 Wohnzimmer</h1>"
  "<input type='file' name='update' id='file' onchange='sub(this)' style=display:none>"
  "<label id='file-input' for='file'>   Choose file...</label>"
  "<input type='submit' class=btn value='Update'>"
  "<br><br>"
  "<div id='prg'></div>"
  "<br><div id='prgbar'><div id='bar'></div></div><br></form>"
  "<script>"
  "function sub(obj){"
  "var fileName = obj.value.split('\\\\');"
  "document.getElementById('file-input').innerHTML = '   '+ fileName[fileName.length-1];"
  "};"
  "$('form').submit(function(e){"
  "e.preventDefault();"
  "var form = $('#upload_form')[0];"
  "var data = new FormData(form);"
  "$.ajax({"
  "url: '/update',"
  "type: 'POST',"
  "data: data,"
  "contentType: false,"
  "processData:false,"
  "xhr: function() {"
  "var xhr = new window.XMLHttpRequest();"
  "xhr.upload.addEventListener('progress', function(evt) {"
  "if (evt.lengthComputable) {"
  "var per = evt.loaded / evt.total;"
  "$('#prg').html('progress: ' + Math.round(per*100) + '%');"
  "$('#bar').css('width',Math.round(per*100) + '%');"
  "}"
  "}, false);"
  "return xhr;"
  "},"
  "success:function(d, s) {"
  "console.log('success!') "
  "},"
  "error: function (a, b, c) {"
  "}"
  "});"
  "});"
  "</script>"
  + style;

/* ------------------------------------------------------------
   Pondslider-Monitor
   [url]    https://monitor3.uedasoft.com/postvalue.php   (POST valueid, value, user)
   puff.roomy.0q@icloud.com
   ------------------------------------------------------------ */
const char* MONITOR_URL = "https://monitor3.uedasoft.com/postvalue.php";
// ValueIDs (ppm/temp/hum) kommen aus secrets.h: MON_VALUEID_CO2/TEMP/HUM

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
   Messen
   ------------------------------------------------------------ */
void measureDht() {
  dhtBusy = true;  // sperrt Interrupts ~4 ms -> PWM-Zyklus wird verworfen
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  dhtBusy = false;

  if (isnan(t)) {
    Serial.println("Fehler beim Lesen Temperatur DHT (alter Wert bleibt)");
  } else {
    temp = t + DHT_TEMP_OFFSET;
    Serial.printf("DHT22 - Temperatur:  roh %.1f  Korrektur %+.1f  -> %.1f \xC2\xB0""C\n", t, DHT_TEMP_OFFSET, temp);
  }
  if (isnan(h)) {
    Serial.println("Fehler beim Lesen Luftfeuchte DHT (alter Wert bleibt)");
  } else {
    hum = h + DHT_HUM_OFFSET;
    Serial.printf("DHT22 - Luftfeuchte: roh %.1f  Korrektur %+.1f  -> %.1f %%\n", h, DHT_HUM_OFFSET, hum);
  }
}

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
    co2_pwm = ppm;
    Serial.print("MH-Z19 CO2 pwm:        ");
    Serial.println(co2_pwm);
  } else {
    Serial.println("MH-Z19 PWM: noch kein gueltiger Zyklus (alter Wert bleibt)");
  }
}

/* ------------------------------------------------------------
   Display
   ------------------------------------------------------------ */
bool displayProbe() {
  Wire.beginTransmission(DISPLAY_I2C_ADDRESS);
  return Wire.endTransmission() == 0;
}

void drawPageEnv() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  // 128x64 in zwei Zeilen à 32 px: Beschriftung (8 px) darüber, Wert Größe 3 (24 px) darunter.
  // Breite im Worst Case "-10.5" = 5*18 = 90 px + Einheit < 128 px, nichts läuft mehr über. 
}

void drawPageCo2() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(10, 0);
  if (timeIsValid()) {
    display.print(myTZ.dateTime("G:i T ~(O~)"));
  } else {
    display.print("--:--");
  }
  display.setCursor(30, 22);
  display.setTextSize(4);
  display.print(co2_pwm);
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

// Display neu initialisieren (nach Spannungseinbruch/I2C-Fehler geht das Display sonst dauerhaft aus)
bool displayInit() {
  if (!display.begin(SSD1306_SWITCHCAPVCC, DISPLAY_I2C_ADDRESS, true, false)) return false;
  display.clearDisplay();
  display.dim(true);  // gedimmt wie bisher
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

// Seitenwechsel ohne delay: 3,5 s Temp/Feuchte, dann CO2 bis zum nächsten Zyklus
void displayPageService(uint32_t now) {
  uint32_t dur = (currentPage == PAGE_ENV) ? PAGE_ENV_MS : PAGE_CO2_MS;
  if (now - pageSinceMs < dur) return;
  pageSinceMs = now;
  currentPage = (currentPage == PAGE_ENV) ? PAGE_CO2 : PAGE_ENV;
  if (currentPage == PAGE_ENV) measureDht();  // wie bisher: ein Messzyklus pro Durchlauf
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
    digitalWrite(LED_H_RED, LOW);
    digitalWrite(LED_H_YELLOW, LOW);
    return;
  }
  // CO2-Ampel
  digitalWrite(LED_GREEN, co2_pwm < LIMIT_GREEN);
  digitalWrite(LED_YELLOW, co2_pwm >= LIMIT_GREEN && co2_pwm < LIMIT_YELLOW);
  digitalWrite(LED_RED, co2_pwm >= LIMIT_YELLOW);
  // Feuchte: rot > 65 %, gelb (> 60 %) bleibt wie bisher deaktiviert
  digitalWrite(LED_H_RED, hum > LIMIT_HUM2);
  digitalWrite(LED_H_YELLOW, LOW);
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
   Senden
   ------------------------------------------------------------ */
int postValue(const char* id, const String& value) {
  HTTPClient http;
  http.setConnectTimeout(3000);
  http.setTimeout(4000);
  if (!http.begin(MONITOR_URL)) return -1;
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  String body = "valueid=" + String(id) + "&value=" + value;
  int code = http.POST(body);
  Serial.print("Monitor: ");
  Serial.print(body);
  Serial.print(" -> HTTP ");
  Serial.println(code);
  http.end();
  return code;
}

void monitorSend() {
  if (WiFi.status() != WL_CONNECTED) return;  // bleibt fällig, bis WLAN wieder da ist
  previousMillis_monitor = millis();
  postValue(MON_VALUEID_CO2, String(co2_pwm));
  if (!isnan(temp)) postValue(MON_VALUEID_TEMP, String(temp, 2));
  if (!isnan(hum)) postValue(MON_VALUEID_HUM, String(hum, 2));
  displayRecoverRequested = true;  // TLS/WLAN-Stromspitzen: Display danach neu initialisieren
}

void mqttSend() {
  previousMillis_mqtt = millis();  // Intervall neu starten, auch wenn diese Runde ausfaellt (kein Nachholen)
  // nur senden, wenn mit MQTT_WIFI_SSID verbunden
  if (WiFi.status() != WL_CONNECTED || WiFi.SSID() != MQTT_WIFI_SSID) return;
  if (!client.connected()) return;  // MQTT nicht verbunden -> diese Runde auslassen
  if (!isnan(temp)) {
    dtostrf(temp, 1, 2, tempString);
    client.publish("esp32_co2/temperature", tempString);
    Serial.print("mqtt temperature: ");
    Serial.println(tempString);
  }
  if (!isnan(hum)) {
    dtostrf(hum, 1, 2, humString);
    client.publish("esp32_co2/humidity", humString);
    Serial.print("mqtt humidity:    ");
    Serial.println(humString);
  }
  dtostrf(co2_pwm, 1, 2, co2String);
  client.publish("esp32_co2/co2", co2String);
  Serial.print("mqtt co2:         ");
  Serial.println(co2String);
  displayRecoverRequested = true;
}

void mqttCallback(char* topic, byte* message, unsigned int length) {
  Serial.print("Message arrived on topic: ");
  Serial.print(topic);
  Serial.print(". Message: ");
  for (unsigned int i = 0; i < length; i++) Serial.print((char)message[i]);
  Serial.println();
}

// nicht blockierend: höchstens ein Verbindungsversuch alle MQTT_RETRY_MS
void mqttService(uint32_t now) {
  if (WiFi.status() != WL_CONNECTED) return;
  if (client.connected()) {
    client.loop();
    return;
  }
  if (now - lastMqttTryMs < MQTT_RETRY_MS) return;
  lastMqttTryMs = now;
  Serial.print("Attempting MQTT connection...");
  if (client.connect(MQTT_CLIENT_ID)) {
    Serial.println("connected");
    client.subscribe("esp32_co2/output");
  } else {
    Serial.print("failed, rc=");
    Serial.println(client.state());
  }
}

/* ------------------------------------------------------------
   Webserver (HTTP-Basic-Auth)
   ------------------------------------------------------------ */
bool requireAuth() {
  if (!server.authenticate(ADMIN_USER, ADMIN_PASSWORD)) {
    server.requestAuthentication(BASIC_AUTH, "CO2 Wohnzimmer");  // Titel im Login-Dialog
    return false;
  }
  return true;
}

void setupWebserver() {
  server.on("/", HTTP_GET, []() {
    if (!requireAuth()) return;
    server.sendHeader("Connection", "close");
    server.send(200, "text/html", serverIndex);
  });
  server.on("/serverIndex", HTTP_GET, []() {
    if (!requireAuth()) return;
    server.sendHeader("Connection", "close");
    server.send(200, "text/html", serverIndex);
  });
  server.on(
    "/update", HTTP_POST, []() {
      if (!otaAuthOk) {
        server.requestAuthentication(BASIC_AUTH, "CO2 Wohnzimmer");
        return;
      }
      server.sendHeader("Connection", "close");
      server.send(200, "text/plain", (Update.hasError()) ? "FAIL" : "OK");
      if (!Update.hasError()) restartAtMs = millis() + 1000;  // Antwort noch ausliefern
    },
    []() {
      HTTPUpload& upload = server.upload();
      if (upload.status == UPLOAD_FILE_START) {
        otaAuthOk = server.authenticate(ADMIN_USER, ADMIN_PASSWORD);
        if (!otaAuthOk) return;
        Serial.printf("Update: %s\n", upload.filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
      } else if (!otaAuthOk) {
        return;
      } else if (upload.status == UPLOAD_FILE_WRITE) {
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) Update.printError(Serial);
      } else if (upload.status == UPLOAD_FILE_END) {
        if (Update.end(true)) Serial.printf("Update Success: %u\nRebooting...\n", (unsigned)upload.totalSize);
        else Update.printError(Serial);
      }
    });
  server.begin();
}

// Dienste, die ein verbundenes WLAN brauchen - einmalig, sobald es da ist
void startServices() {
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  ArduinoOTA.setHostname(hostlcl);
  ArduinoOTA.setPassword(ADMIN_PASSWORD);
  ArduinoOTA.begin();

  if (!MDNS.begin(hostlcl)) Serial.println("Error setting up MDNS responder!");  // kein Stopp mehr
  else Serial.println("mDNS responder started");

  setupWebserver();

  Serial.println("Zeit per NTP holen ...");
  waitForSync(10);  // max. 10 s
  Serial.print("Zeit Deutschland: ");
  Serial.println(myTZ.dateTime());

  servicesStarted = true;
  displayRecoverRequested = true;
}

void wifiService(uint32_t now) {
  if (WiFi.status() == WL_CONNECTED) {
    wifiLost = false;
    if (!servicesStarted) startServices();
    return;
  }
  if (!wifiLost) {
    wifiLost = true;
    wifiLostSinceMs = now;
  } else if (now - wifiLostSinceMs >= WIFI_RESTART_MS) {
    Serial.println("WLAN seit 5 min weg -> Neustart");
    ESP.restart();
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

  // LEDs: alle an (Lampentest)
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_H_RED, OUTPUT);
  pinMode(LED_H_YELLOW, OUTPUT);
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_YELLOW, HIGH);
  digitalWrite(LED_H_RED, HIGH);
  digitalWrite(LED_H_YELLOW, HIGH);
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

  // WLAN (ohne Endlosschleife; Rest in loop())
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
#if WIFI_TX_POWER_LIMIT
  WiFi.setTxPower(WIFI_TX_POWER_LIMIT);
#endif
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_BOOT_WAIT_MS) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  Serial.println(WiFi.status() == WL_CONNECTED ? "WiFi connected" : "WiFi noch nicht verbunden - loop() macht weiter");

  // MQTT, Zeitzone (offline, kein Zeitzonen-Server nötig)
  client.setServer(MQTT_SERVER, 1883);
  client.setSocketTimeout(2);
  client.setCallback(mqttCallback);
  myTZ.setPosix(String(TZ_POSIX));

  // Sensoren
  dht.begin();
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

  pinMode(MHZ19_PWM_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(MHZ19_PWM_PIN), pwmIsr, CHANGE);

  // LED-Test beenden
  digitalWrite(LED_RED, LOW);
  delay(500);
  digitalWrite(LED_YELLOW, LOW);
  delay(500);
  digitalWrite(LED_GREEN, LOW);
  delay(500);
  digitalWrite(LED_H_RED, LOW);
  digitalWrite(LED_H_YELLOW, LOW);

  // erste Messung: auf ersten gültigen PWM-Zyklus warten (max. 3 s)
  t0 = millis();
  while (!pwmValid && millis() - t0 < 3000) delay(10);
  measureCo2();
  measureDht();

  uint32_t now = millis();
  previousMillis_co2 = previousMillis_mqtt = previousMillis_monitor = now;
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

  if (restartAtMs && (int32_t)(now - restartAtMs) >= 0) ESP.restart();

  wifiService(now);
  if (servicesStarted && WiFi.status() == WL_CONNECTED) {
    ArduinoOTA.handle();
    server.handleClient();
    events();  // ezTime: NTP-Nachsynchronisation
  }
  mqttService(now);

  // einmal pro Sekunde: Zeitsteuerung, LEDs, Display-Wächter
  if (now - lastTickMs >= 1000) {
    lastTickMs = now;
    updateTimeState();
    updateLeds();
    displayService(now);
  }

  displayPageService(now);

  // Intervalle
  if (now - previousMillis_co2 >= INTERVAL_CO2_MS) {
    previousMillis_co2 = now;
    measureCo2();
  }
  if (now - previousMillis_mqtt >= INTERVAL_MQTT_MS) mqttSend();
  if (now - previousMillis_monitor >= INTERVAL_MONITOR_MS) monitorSend();

  // Statuszeile alle 30 s
  if (now - lastLogMs >= 30000) {
    lastLogMs = now;
    Serial.printf("[%lus] T=%.1f H=%.1f CO2=%d | WiFi=%d RSSI=%d MQTT=%d | Disp=%s%s | heap=%u\n",
                  (unsigned long)(now / 1000), temp, hum, co2_pwm,
                  (int)WiFi.status(), WiFi.RSSI(), (int)client.connected(),
                  displayOk ? "ok" : "FEHLT", offTime ? "(aus)" : "", (unsigned)ESP.getFreeHeap());
  }

  delay(2);
}