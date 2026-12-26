/* ------------------------------------------------------------
   secrets.example.h -> nach secrets.h kopieren und ausfuellen
   secrets.h ist per .gitignore vom Commit ausgeschlossen.
   ------------------------------------------------------------ */

// eduroam (WPA2-Enterprise)
#define WIFI_SSID_EDU "eduroam"
#define EAP_ANONYMOUS_IDENTITY "anonymous@example.com"
#define EAP_IDENTITY "BENUTZER@example.com"
#define EAP_PASSWORD "PASSWORT_EINTRAGEN"
#define EAP_VALIDATE_SERVER 0
static const char EAP_CA_CERT[] = "";

// Launchpad (optionales WPA2-PSK-WLAN; leere SSID = nicht verwenden)
#define WIFI_SSID "LAUNCHPAD"
#define WIFI_PASSWORD "PASSWORT_EINTRAGEN"

// Pondslider-Monitor ValueIDs (postvalue.php)
#define MON_VALUEID_CO2 "VALUEID_PPM_EINTRAGEN"    // ppm
#define MON_VALUEID_TEMP "VALUEID_TEMP_EINTRAGEN"  // temperatur
#define MON_VALUEID_HUM "VALUEID_HUM_EINTRAGEN"    // luftfeuchte
