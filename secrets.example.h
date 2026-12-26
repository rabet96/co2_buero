/* ------------------------------------------------------------
   secrets.example.h -> nach secrets.h kopieren und ausfuellen
   secrets.h ist per .gitignore vom Commit ausgeschlossen.
   ------------------------------------------------------------ */

// WLAN
#define WIFI_SSID "SSID_EINTRAGEN"
#define WIFI_PASSWORD "PASSWORT_EINTRAGEN"

// Admin-Login (Webserver + OTA)
#define ADMIN_USER "admin"
#define ADMIN_PASSWORD "bitte-aendern"

// Pondslider-Monitor ValueIDs (postvalue.php)
#define MON_VALUEID_CO2 "VALUEID_PPM_EINTRAGEN"    // ppm
#define MON_VALUEID_TEMP "VALUEID_TEMP_EINTRAGEN"  // temperatur
#define MON_VALUEID_HUM "VALUEID_HUM_EINTRAGEN"    // luftfeuchte
