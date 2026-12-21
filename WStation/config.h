#ifndef CONFIG_H
#define CONFIG_H

// =============================================================================
// Configurazione delle credenziali per Blynk
// Questi parametri sono necessari per connettere il dispositivo a Blynk
// =============================================================================
#define BLYNK_TEMPLATE_ID ""       // Inserire l'ID del template Blynk
#define BLYNK_TEMPLATE_NAME ""     // Inserire il nome del template Blynk
#define BLYNK_AUTH_TOKEN ""        // Inserire il token di autenticazione Blynk

// =============================================================================
// Configurazione delle credenziali WiFi
// Utilizzate per connettere il dispositivo alla rete WiFi (fallback di Ethernet)
// =============================================================================
#define WIFI_SSID ""               // Inserire il nome della rete WiFi (SSID)
#define WIFI_PASS ""               // Inserire la password della rete WiFi

// =============================================================================
// Impostazioni per la connessione al broker MQTT
// Questi parametri permettono al dispositivo di comunicare tramite MQTT
// =============================================================================
const char* mqtt_server = "";          // Inserire l'indirizzo del server MQTT
const int mqtt_port = 1883;            // Porta del server MQTT (tipicamente 1883)
const char* mqtt_username = "";        // Inserire il nome utente MQTT
const char* mqtt_password = "";        // Inserire la password MQTT
const char* mqtt_topic_data = "";      // Topic MQTT pubblicazione dati JSON
const char* mqtt_topic_error = "";     // Topic MQTT pubblicazione stati/errori JSON

// =============================================================================
// Configurazione per l'invio dei dati a PWS Weather
// Esempio: https://pwsupdate.pwsweather.com/api/v1/submitwx?ID=XXX&PASSWORD=YYY
// =============================================================================
const char* serverUrl = "";            // Inserire l'URL del server PWS Weather

// =============================================================================
// Parametri generali della stazione
// =============================================================================
int ALTITUDINE = 0;                    // Altitudine del dispositivo in metri s.l.m.
const int DATA_READ_DELTA_MINUTES = 10;// Intervallo tra le letture complete (minuti)
static bool OFFLINE_MOD = false;       // true = modalita' test locale senza invio dati

// =============================================================================
// Parametri gestione e filtraggio pluviometro (100% API standard sicure)
// =============================================================================
const long double mlXReversal = 2.0L;                                             // ml d'acqua per svuotamento della vaschetta
const long double rainGaugeArea = 1.09L;                                          // Area bocca pluviometro in dm^2
const long double equivalentH = ((mlXReversal / 1000.0L) / rainGaugeArea) * 100.0L; // mm di pioggia per singolo scatto

// Parametri filtro software anti-disturbo / anti-rimbalzo
#define RAIN_DEBOUNCE_MS 600UL              // Dead-time minimo tra due scatti reali (ms)
#define RAIN_WAKE_TOTAL_SAMPLES 5           // Numero campioni digitalRead() immediati al wakeup
#define RAIN_WAKE_SAMPLE_INTERVAL_US 500UL  // Intervallo tra campioni al wakeup (us) -> 2 ms totali
#define RAIN_MIN_WAKE_SAMPLES 3             // Campioni HIGH minimi richiesti al wakeup (su 5)
#define RAIN_MIN_ACTIVE_PULSE_US 8000UL     // Durata minima impulso HIGH a MCU sveglio (8 ms)

// Timeout massimo di sicurezza anti-blocco (secondi)
#define MAX_AWAKE_SECONDS 90UL              // Riavvio di emergenza se rete/socket si bloccano oltre 90s
#define MAX_OTA_SECONDS 240UL               // Timeout esteso durante download firmware OTA (4 min)

// =============================================================================
// Autoriparazione (opzionale: se assenti valgono questi default)
// =============================================================================
#define SENSOR_ERROR_AFTER_CYCLES 2         // Cicli consecutivi in errore prima di segnalare "Errore" (prima e' "Avviso")
#define QUICK_RETRY_SECONDS 120             // Nuovo tentativo anticipato (s) quando un guasto compare per la prima volta
#define FROZEN_VALUE_CYCLES 6               // Letture identiche consecutive dopo cui un sensore e' considerato bloccato
#define SHT_HEATER_AFTER_CYCLES 6           // Cicli consecutivi a UR >= 99% prima del riscaldatore anti-condensa
#define SHT_HEATER_SECONDS 10               // Durata del riscaldatore anti-condensa SHT35 (s)
#define SERVICE_FAILS_BEFORE_PAUSE 3        // Fallimenti consecutivi di Blynk/PWSWeather prima di sospenderli
#define SERVICE_PAUSE_CYCLES 3              // Cicli di sospensione dopo fallimenti ripetuti
#define SERVICE_HANG_PAUSE_CYCLES 6         // Cicli di sospensione di un servizio che ha bloccato la stazione

#endif // CONFIG_H
