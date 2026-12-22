/*
  Stazione Meteo ESP32 con Ethernet/WiFi (Olimex ESP32-PoE-ISO)
  Autore originale: Anesi Christian
  Versione 0.6.2 (Safe Edition + Autoriparazione) - Stabilita' garantita, zero codice custom boot/IRAM,
                                  persistenza NVS anti-usura, filtro pluviometro,
                                  report diagnostico esteso e recupero automatico dei guasti

  Novita' v0.6.2:
  - PWSWeather: codice HTTP e motivo dell'ultimo errore restano nel report anche durante la
    sospensione dell'invio (prima il codice tornava a 0).

  Novita' v0.6.1:
  - PWSWeather: la risposta del server viene letta, scritta sul seriale e riportata nel campo
    pwserror (es. "invalid station ID or password"); un rifiuto non viene piu' ritentato.

  Novita' v0.6.0 - Autoriparazione: prima di segnalare un errore la stazione prova da sola a
  risolverlo, con interventi via via piu' incisivi, e scrive nel report cosa ha fatto.
  - SHT35: driver interno con verifica CRC di ogni lettura (la libreria precedente la ignorava),
    misura single-shot (meno autoriscaldamento), scala di recupero soft reset -> sblocco bus I2C,
    rilevamento valori bloccati e salti impossibili, riscaldatore anti-condensa dopo ore a 100% UR.
  - BMP280: controllo che il sensore sia ancora in modalita' normale (dopo un calo di tensione
    torna in sleep e ripete l'ultimo valore), soft reset, sblocco bus I2C, valori bloccati.
  - Bus I2C: sblocco della linea SDA tenuta bassa da un sensore (9 impulsi di clock + STOP,
    procedura standard NXP UM10204) eseguito solo quando serve, con API Arduino standard.
  - RTC: rilevamento salti d'orario confrontando il DS3231 con il timer interno dell'ESP32,
    con risincronizzazione NTP immediata; server NTP di riserva se pool.ntp.org non risponde.
  - Rete: secondo tentativo WiFi, riconnessione MQTT con attese crescenti, potenza WiFi ridotta
    dopo un brownout, nuovo tentativo rapido (2 min) quando un guasto compare per la prima volta.
  - Servizi: un servizio che blocca la stazione (riavvio anti-blocco o crash durante Blynk,
    NTP o PWSWeather) viene sospeso per alcuni cicli, cosi' il resto continua a funzionare;
    lo stesso dopo ripetuti fallimenti consecutivi. Dopo 3 riavvii anomali di fila la stazione
    entra in modalita' provvisoria (solo sensori e MQTT).
  - Dati: la pioggia di sessione non consegnata via MQTT viene conservata e reinviata.
  - Errori: un sensore che non risponde e' segnalato come "Avviso" al primo ciclo e come
    "Errore" solo se il guasto persiste (SENSOR_ERROR_AFTER_CYCLES, default 2).

  Novita' v0.5.0:
  - Report di stato MQTT esteso (topic mqtt_topic_error): stato complessivo, elenco errori/avvisi,
    sensori (con campioni validi), RTC (batteria tampone e temperatura interna), rete ETH/WiFi
    (interfaccia attiva, IP, velocita' link, RSSI), NTP, Blynk, PWSWeather, pluviometro,
    report persi, causa di reset/risveglio, timeout watchdog, memoria libera e durata veglia.
    Le chiavi storiche (shtstatus, bmpstatus, rtcstatus, ethstatus, wifistatus, blynkstatus)
    restano invariate per compatibilita' con Home Assistant e con il display.

  Caratteristiche di sicurezza e affidabilita' (Safe Edition):
  - ZERO Wake Stub in RTC IRAM e ZERO accessi diretti ai registri hardware SoC:
    usa esclusivamente API ufficiali standard Arduino/ESP-IDF compatibili con OTA senza rischi.
  - Watchdog di sicurezza indipendente (Ticker di sistema a 90s, esteso a 240s durante OTA):
    impedisce qualsiasi blocco permanente su chiamate di rete, DNS, socket TCP o bus I2C.
  - Eliminati tutti i reboot() distruttivi su errori sensori/RTC/rete presenti nella v0.3.0:
    nessun rischio di boot-loop se un sensore si scollega o manca temporaneamente Internet.
  - Filtro pluviometro a 5 livelli su GPIO 4 (senza modifiche ai pin):
      1) Pull-down interno attivo sia in Deep Sleep (rtc_gpio_pulldown_en) sia a MCU sveglio
      2) Campionamento multiplo immediato (digitalRead x5 in 2 ms) come prima istruzione di setup()
      3) Dead-time monotono anti-rimbalzo (600 ms) persistente tra cicli di sleep
      4) Protezione anti-loop su contatto reed bloccato chiuso (ghiaccio/detriti) con auto-ripristino
      5) Interrupt + verifica durata minima impulso (8 ms) durante le trasmissioni WiFi/Ethernet
  - Persistenza NVS (Preferences) con scrittura selettiva (wear-leveling friendly) e reset
    giornaliero sul cambio data reale (YYYYMMDD).
  - Filtro mediano a 5 campioni su SHT35 e BMP280 + reset pulito controller hardware I2C.
*/

#include "config.h"         // File di configurazione credenziali e costanti
#define BLYNK_PRINT Serial  // Abilita debug Blynk su Serial
#define BLYNK_FIRMWARE_VERSION "0.6.2"

// Fallback di retrocompatibilita' se si mantiene il vecchio config.h della v0.3.0
#ifndef RAIN_DEBOUNCE_MS
#define RAIN_DEBOUNCE_MS 600UL
#endif
#ifndef RAIN_WAKE_TOTAL_SAMPLES
#define RAIN_WAKE_TOTAL_SAMPLES 5
#endif
#ifndef RAIN_WAKE_SAMPLE_INTERVAL_US
#define RAIN_WAKE_SAMPLE_INTERVAL_US 500UL
#endif
#ifndef RAIN_MIN_WAKE_SAMPLES
#define RAIN_MIN_WAKE_SAMPLES 3
#endif
#ifndef RAIN_MIN_ACTIVE_PULSE_US
#define RAIN_MIN_ACTIVE_PULSE_US 8000UL
#endif
#ifndef MAX_AWAKE_SECONDS
#define MAX_AWAKE_SECONDS 90UL
#endif
#ifndef MAX_OTA_SECONDS
#define MAX_OTA_SECONDS 240UL
#endif

// Parametri autoriparazione (sovrascrivibili da config.h)
#ifndef SENSOR_ERROR_AFTER_CYCLES
#define SENSOR_ERROR_AFTER_CYCLES 2         // Cicli consecutivi in errore prima di segnalare "Errore"
#endif
#ifndef QUICK_RETRY_SECONDS
#define QUICK_RETRY_SECONDS 120             // Nuovo tentativo anticipato quando un guasto compare
#endif
#ifndef FROZEN_VALUE_CYCLES
#define FROZEN_VALUE_CYCLES 6               // Letture identiche consecutive = sensore bloccato
#endif
#ifndef SHT_HEATER_AFTER_CYCLES
#define SHT_HEATER_AFTER_CYCLES 6           // Cicli consecutivi a UR >= 99% prima del riscaldatore
#endif
#ifndef SHT_HEATER_SECONDS
#define SHT_HEATER_SECONDS 10               // Durata riscaldatore anti-condensa SHT35
#endif
#ifndef SERVICE_FAILS_BEFORE_PAUSE
#define SERVICE_FAILS_BEFORE_PAUSE 3        // Fallimenti consecutivi di Blynk/PWS prima della pausa
#endif
#ifndef SERVICE_PAUSE_CYCLES
#define SERVICE_PAUSE_CYCLES 3              // Cicli di pausa dopo fallimenti ripetuti
#endif
#ifndef SERVICE_HANG_PAUSE_CYCLES
#define SERVICE_HANG_PAUSE_CYCLES 6         // Cicli di pausa per un servizio che ha bloccato la stazione
#endif

// Librerie standard ufficiali
#include <BlynkSimpleEsp32.h>
#include <Arduino.h>
#include <Wire.h>
#include <RTClib.h>
#include <NTPClient.h>
#include <WiFiUdp.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <WiFi.h>
#include <Update.h>
#include <HTTPClient.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <Ticker.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include <driver/rtc_io.h>
#include <esp_sleep.h>
#include <esp_system.h>

// Configurazione hardware Ethernet (specifica per OLIMEX POE ISO - invariata)
#ifndef ETH_PHY_TYPE
#define ETH_PHY_TYPE ETH_PHY_LAN8720
#define ETH_PHY_ADDR 0
#define ETH_PHY_MDC 23
#define ETH_PHY_MDIO 18
#define ETH_PHY_POWER -1
#define ETH_CLK_MODE ETH_CLOCK_GPIO0_IN
#endif
#include <ETH.h>

// Pin pluviometro (invariato)
#define RAINGAUGE_PIN 4

// Costanti di sistema
static constexpr uint64_t US_TO_S_FACTOR = 1000000ULL;
static constexpr uint32_t RTC_STATE_MAGIC = 0x57533431UL;  // "WS41"
static constexpr float GRAD_TERMICO = 0.0065f;
static constexpr int SENSOR_MEDIAN_SAMPLES = 5;
static constexpr uint16_t MQTT_BUFFER_SIZE = 2048;     // Report diagnostico esteso (~1200 byte)
static constexpr size_t STATUS_PAYLOAD_SIZE = 1792;
static constexpr uint8_t SHT_I2C_ADDR = 0x44;
static constexpr uint8_t BMP_I2C_ADDR = 0x76;
static constexpr uint8_t RESET_REASON_SAFETY_TIMEOUT = 0xFE; // Codice interno: riavvio da supervisore anti-blocco

// Stati globali periferiche e rete
static volatile bool eth_connected = false;
static volatile bool wifi_connected = false;
static bool rtc_connected = false;
static bool sht_error = false;
static bool bmp_error = false;
static bool blynk_error = true;

// Valori di stato pubblicati nel report diagnostico (vocabolario condiviso con display e Home Assistant)
static const char* const ST_OK      = "Ok";
static const char* const ST_ERROR   = "Errore";
static const char* const ST_WARNING = "Avviso";
static const char* const ST_STANDBY = "Standby";
static const char* const ST_OFF     = "Off";
static const char* const ST_NA      = "N/D";

// Esito delle operazioni del ciclo corrente (usato solo per il report diagnostico)
enum NtpResult : uint8_t { NTP_NOT_ATTEMPTED = 0, NTP_SYNC_OK, NTP_SYNC_FAILED };
static NtpResult ntpResult = NTP_NOT_ATTEMPTED;
static bool wifiAttempted = false;     // true se il fallback WiFi e' stato tentato in questo ciclo
static bool pwsAttempted = false;      // true se l'invio a PWSWeather e' stato tentato
static bool pwsOk = false;             // esito ultimo invio PWSWeather
static int shtValidSamples = 0;        // campioni validi usati per la mediana SHT35
static int bmpValidSamples = 0;        // campioni validi usati per la mediana BMP280
static bool mqttDataOk = false;        // dati meteo consegnati al broker in questo ciclo
static bool shtHeaterPending = false;  // riscaldatore anti-condensa da attivare a fine ciclo
static bool forceNtpSync = false;      // orario RTC sospetto: risincronizzazione immediata
static char repairNow[96] = "";        // interventi di autoriparazione eseguiti in questo ciclo

// Servizi che possono essere sospesi temporaneamente se falliscono o bloccano la stazione
enum ServiceId : uint8_t { SVC_BLYNK = 0, SVC_NTP, SVC_PWS, SVC_COUNT };
static const char* const SERVICE_NAMES[SVC_COUNT] = { "BLYNK", "NTP", "PWS" };
static bool svcPausedNow[SVC_COUNT] = { false, false, false };

// Fase in corso, salvata in RAM RTC: dopo un blocco o un crash indica quale operazione l'ha causato
enum Phase : uint8_t { PH_SLEEP = 0, PH_BOOT, PH_NET, PH_BLYNK, PH_NTP, PH_SENSORS, PH_PWS, PH_MQTT };

// Oggetti hardware e servizi
RTC_DS3231 rtc;                       // Orologio RTC DS3231
Adafruit_BMP280 bmp;                  // Sensore pressione BMP280
Preferences prefs;                    // Memoria non volatile NVS
Ticker safetyWatchdog;                // Timer indipendente anti-blocco sistema

WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, "pool.ntp.org", 0);  // UTC puro (gestione CET/CEST interna)

WiFiClient mqttWiFiClient;
PubSubClient mqttClient(mqttWiFiClient);

// Variabili mantenute nella SRAM RTC durante il Deep Sleep
RTC_DATA_ATTR uint32_t rtcMagic = 0;
RTC_DATA_ATTR float WaterMm = 0.0f;
RTC_DATA_ATTR float WaterMmDaily = 0.0f;
RTC_DATA_ATTR float nvsSavedWaterMm = -1.0f;
RTC_DATA_ATTR float nvsSavedWaterDaily = -1.0f;
RTC_DATA_ATTR int nvsSavedDayKey = -1;
RTC_DATA_ATTR int RdLastMinutes = -1;
RTC_DATA_ATTR int LastDayKey = 0;            // Formato YYYYMMDD
RTC_DATA_ATTR int LastNtpSyncDayKey = 0;     // Ultimo giorno sincronizzazione NTP->RTC
RTC_DATA_ATTR uint64_t lastTipRtcMs = 0;     // Timestamp monotono ultimo scatto valido
RTC_DATA_ATTR uint64_t nextScheduledReadMs = 0;
RTC_DATA_ATTR uint8_t rtcArmedExt0Level = 1; // 1 = normale (attende HIGH), 0 = sblocco reed
RTC_DATA_ATTR uint32_t rtcRejectedSpikes = 0;
// Contatori diagnostici (azzerati solo alla perdita della RAM RTC, es. distacco alimentazione)
RTC_DATA_ATTR uint32_t rtcCycleCount = 0;      // Cicli di lettura completi dall'accensione
RTC_DATA_ATTR uint32_t rtcMissedReports = 0;   // Cicli consecutivi senza report MQTT pubblicato
RTC_DATA_ATTR uint32_t rtcSafetyResets = 0;    // Riavvii forzati dal supervisore anti-blocco
RTC_DATA_ATTR uint8_t rtcLastResetReason = 0;  // esp_reset_reason_t dell'ultimo avvio non da deep sleep
RTC_DATA_ATTR bool rtcSafetyResetPending = false; // true tra il timeout del supervisore e il successivo avvio
// Stato autoriparazione (azzerato solo alla perdita della RAM RTC)
RTC_DATA_ATTR uint8_t rtcPhase = PH_SLEEP;        // Fase in corso (letta dopo un riavvio anomalo)
RTC_DATA_ATTR uint8_t rtcAbnormalStreak = 0;      // Riavvii anomali consecutivi (crash/blocco)
RTC_DATA_ATTR bool rtcLowPowerMode = false;       // Attivato da un brownout: potenza WiFi ridotta
RTC_DATA_ATTR uint8_t rtcSvcFails[SVC_COUNT] = { 0, 0, 0 };  // Fallimenti consecutivi per servizio
RTC_DATA_ATTR uint8_t rtcSvcPause[SVC_COUNT] = { 0, 0, 0 };  // Cicli di sospensione residui
RTC_DATA_ATTR uint16_t rtcShtFailCycles = 0;      // Cicli consecutivi con SHT35 in errore
RTC_DATA_ATTR uint16_t rtcBmpFailCycles = 0;      // Cicli consecutivi con BMP280 in errore
RTC_DATA_ATTR float rtcShtLastT = NAN;            // Ultima temperatura valida (salti e blocchi)
RTC_DATA_ATTR float rtcShtLastH = NAN;
RTC_DATA_ATTR uint32_t rtcShtLastCycle = 0;
RTC_DATA_ATTR uint8_t rtcShtSameCount = 0;
RTC_DATA_ATTR uint8_t rtcShtSatCount = 0;         // Cicli consecutivi a umidita' satura
RTC_DATA_ATTR float rtcBmpLastRaw = NAN;          // Ultima pressione grezza valida (blocchi)
RTC_DATA_ATTR uint8_t rtcBmpSameCount = 0;
RTC_DATA_ATTR uint32_t rtcPrevUtcEpoch = 0;       // Orario RTC (UTC) e timer interno all'ultimo sleep
RTC_DATA_ATTR uint64_t rtcPrevMonoMs = 0;
RTC_DATA_ATTR bool rtcLastWasQuickRetry = false;  // Evita tentativi rapidi a catena
RTC_DATA_ATTR uint64_t rtcQuickRetryDueMs = 0;    // Scadenza del tentativo rapido programmato
// Ultimo esito PWSWeather, conservato nel deep sleep: resta leggibile anche mentre l'invio e' sospeso
RTC_DATA_ATTR int pwsLastHttpCode = 0;            // Codice HTTP (o errore HTTPClient negativo)
RTC_DATA_ATTR char pwsError[64] = "";             // Motivo dell'ultimo invio fallito
RTC_DATA_ATTR uint32_t rtcRepairCount = 0;        // Interventi di autoriparazione dall'accensione
RTC_DATA_ATTR char rtcLastRepair[48] = "";        // Ultimo intervento (con data/ora se disponibile)

// Variabili volatile per acquisizione scatti pluviometro a MCU sveglio
static volatile uint32_t isrPulseStartUs = 0;
static volatile uint32_t lastActiveTipUs = 0;
static volatile bool isrPulseCandidate = false;

// Variabili operative ciclo corrente
esp_sleep_wakeup_cause_t cause;
bool needFullRead = false;
float pressure = 0.0f;
float temperature = 0.0f;
float humidity = 0.0f;
DateTime now;

// Prototipi funzioni
void onSafetyTimeout();
void IRAM_ATTR onRainGaugeISR();
void pollRainFilter();
void safeDelay(uint32_t ms);
bool isNonEmptyStr(const char* s);
float getValidEquivalentH();
uint64_t getRtcMonotonicMs();
int getSafeDeltaMinutes();
int getDayKey(const DateTime& dt);
bool isDateTimeValid(const DateTime& dt);
void loadRainStateFromNVS();
void saveRainStateToNVS(bool forceWrite = false);
void checkAndApplyDayRollover(const DateTime& dt);
void recordValidRainTip();
void resetI2CController();
float computeMedian(float* arr, int n);
bool readSHT35Filtered();
bool readBMP280Filtered();
void onEvent(arduino_event_id_t event);
void connectToInternet();
int lastSundayOfMonth(int year, int month);
bool isItalianDST(int year, int month, int day, int utcHour);
DateTime utcEpochToItalianDateTime(time_t utcEpoch);
time_t italianDateTimeToUtcEpoch(const DateTime& localDt);
bool updateRTC();
void updateLocalTime();
float getDewPointC(float tempC, float hum);
float getDewPointF(float tempC, float hum);
void checkForOTA();
void sendDataViaHTTP(float sessionRainMm, float dailyRainMm);
bool connectToMQTT();
const char* resetReasonToStr(uint8_t reason);
const char* wakeCauseToStr(esp_sleep_wakeup_cause_t c);
void formatDayKey(int dayKey, char* out, size_t len);
bool publishStatusReport();
bool publishAllViaMQTT(float sessionRainMm, float dailyRainMm);
void enterDeepSleep(bool justCompletedFullRead, int quickRetrySeconds = 0);
void timeStamp();
void reboot();

/*==============================================================================
  SUPERVISIONE ANTI-BLOCCO (FAIL-SAFE WATCHDOG)
==============================================================================*/
// Eseguito dal task esp_timer se qualunque operazione blocca il sistema oltre il limite
void onSafetyTimeout() {
  rtcSafetyResets++;
  rtcSafetyResetPending = true;
  ESP.restart();
}

bool isNonEmptyStr(const char* s) {
  return (s != nullptr) && (s[0] != '\0');
}

/*==============================================================================
  GESTIONE PLUVIOMETRO E PERSISTENZA STATO (NVS + RTC)
==============================================================================*/
float getValidEquivalentH() {
  double val = (double)equivalentH;
  if (!isfinite(val) || val <= 0.0 || val > 10.0) {
    return 0.0f;
  }
  return (float)val;
}

uint64_t getRtcMonotonicMs() {
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  return ((uint64_t)tv.tv_sec * 1000ULL) + ((uint64_t)tv.tv_usec / 1000ULL);
}

int getSafeDeltaMinutes() {
  return (DATA_READ_DELTA_MINUTES > 0 && DATA_READ_DELTA_MINUTES <= 1440)
           ? DATA_READ_DELTA_MINUTES
           : 10;
}

int getDayKey(const DateTime& dt) {
  return (dt.year() * 10000) + (dt.month() * 100) + dt.day();
}

bool isDateTimeValid(const DateTime& dt) {
  return (dt.year() >= 2025 && dt.year() <= 2099 &&
          dt.month() >= 1 && dt.month() <= 12 &&
          dt.day() >= 1 && dt.day() <= 31 &&
          dt.hour() <= 23 && dt.minute() <= 59 && dt.second() <= 59);
}

void loadRainStateFromNVS() {
  if (prefs.begin("wstation", true)) {
    WaterMm = prefs.getFloat("waterMm", 0.0f);
    WaterMmDaily = prefs.getFloat("waterDaily", 0.0f);
    LastDayKey = prefs.getInt("lastDayKey", 0);
    prefs.end();

    if (!isfinite(WaterMm) || WaterMm < 0.0f || WaterMm > 500.0f) WaterMm = 0.0f;
    if (!isfinite(WaterMmDaily) || WaterMmDaily < 0.0f || WaterMmDaily > 2000.0f) WaterMmDaily = 0.0f;

    nvsSavedWaterMm = WaterMm;
    nvsSavedWaterDaily = WaterMmDaily;
    nvsSavedDayKey = LastDayKey;

    Serial.printf("[NVS] Stato ripristinato: sessione=%.3f mm, giornaliero=%.3f mm (giorno %d)\n",
                  WaterMm, WaterMmDaily, LastDayKey);
  }
}

void saveRainStateToNVS(bool forceWrite) {
  bool changed = forceWrite ||
                 (fabsf(WaterMm - nvsSavedWaterMm) > 0.0001f) ||
                 (fabsf(WaterMmDaily - nvsSavedWaterDaily) > 0.0001f) ||
                 (LastDayKey != nvsSavedDayKey);
  if (!changed) return;

  if (prefs.begin("wstation", false)) {
    if (forceWrite || fabsf(WaterMm - nvsSavedWaterMm) > 0.0001f) {
      prefs.putFloat("waterMm", WaterMm);
      nvsSavedWaterMm = WaterMm;
    }
    if (forceWrite || fabsf(WaterMmDaily - nvsSavedWaterDaily) > 0.0001f) {
      prefs.putFloat("waterDaily", WaterMmDaily);
      nvsSavedWaterDaily = WaterMmDaily;
    }
    if (forceWrite || LastDayKey != nvsSavedDayKey) {
      prefs.putInt("lastDayKey", LastDayKey);
      nvsSavedDayKey = LastDayKey;
    }
    prefs.end();
  }
}

void checkAndApplyDayRollover(const DateTime& dt) {
  if (!isDateTimeValid(dt)) return;
  int currentKey = getDayKey(dt);
  if (LastDayKey != 0 && currentKey != LastDayKey) {
    Serial.printf("[RAIN] Cambio data (%d -> %d): azzeramento pioggia giornaliera\n",
                  LastDayKey, currentKey);
    WaterMmDaily = 0.0f;
    LastDayKey = currentKey;
    saveRainStateToNVS();
  } else if (LastDayKey == 0) {
    LastDayKey = currentKey;
    saveRainStateToNVS();
  }
}

void recordValidRainTip() {
  float stepMm = getValidEquivalentH();
  if (stepMm <= 0.0f) return;

  if (rtc_connected) {
    DateTime currentDt = rtc.now();
    checkAndApplyDayRollover(currentDt);
  }

  WaterMm += stepMm;
  WaterMmDaily += stepMm;
  lastTipRtcMs = getRtcMonotonicMs();
  lastActiveTipUs = micros();
  saveRainStateToNVS();

  Serial.printf("[RAIN] Scatto valido (+%.3f mm) -> Sessione: %.3f mm | Giorno: %.3f mm\n",
                stepMm, WaterMm, WaterMmDaily);
}

void IRAM_ATTR onRainGaugeISR() {
  uint32_t nowUs = micros();
  if (!isrPulseCandidate && ((nowUs - lastActiveTipUs) >= (RAIN_DEBOUNCE_MS * 1000UL))) {
    isrPulseStartUs = nowUs;
    isrPulseCandidate = true;
  }
}

// Verifica impulsi pluviometro mentre l'ESP32 e' attivo (connessione rete, letture, invii)
void pollRainFilter() {
  if (!isrPulseCandidate) return;

  uint32_t elapsedUs = micros() - isrPulseStartUs;
  if (digitalRead(RAINGAUGE_PIN) == HIGH) {
    if (elapsedUs >= RAIN_MIN_ACTIVE_PULSE_US) {
      uint64_t nowMs = getRtcMonotonicMs();
      isrPulseCandidate = false;
      if (nowMs < lastTipRtcMs || (nowMs - lastTipRtcMs) >= RAIN_DEBOUNCE_MS) {
        recordValidRainTip();
      } else {
        rtcRejectedSpikes++;
      }
    }
  } else {
    // Tornato LOW prima della durata minima (8 ms): disturbo EMI/RF scartato
    isrPulseCandidate = false;
    rtcRejectedSpikes++;
  }
}

// Attesa attiva sicura che continua a monitorare il pluviometro senza bloccare gli eventi
void safeDelay(uint32_t ms) {
  uint32_t start = millis();
  while ((millis() - start) < ms) {
    pollRainFilter();
    delay(2);
  }
  pollRainFilter();
}

/*==============================================================================
  AUTORIPARAZIONE: REGISTRO INTERVENTI, SERVIZI SOSPENDIBILI E BUDGET DI VEGLIA
==============================================================================*/
// Registra un intervento di autoriparazione: compare nel report (repairnow / lastrepair)
void logRepair(const char* what) {
  Serial.printf("[REPAIR] %s\n", what);
  rtcRepairCount++;

  size_t used = strlen(repairNow);
  if (used + strlen(what) + 2 < sizeof(repairNow)) {
    if (used > 0) strncat(repairNow, ",", sizeof(repairNow) - used - 1);
    strncat(repairNow, what, sizeof(repairNow) - strlen(repairNow) - 1);
  }

  if (isDateTimeValid(now)) {
    snprintf(rtcLastRepair, sizeof(rtcLastRepair), "%02d/%02d %02d:%02d %s",
             now.day(), now.month(), now.hour(), now.minute(), what);
  } else {
    snprintf(rtcLastRepair, sizeof(rtcLastRepair), "%s", what);
  }
}

void setPhase(uint8_t phase) {
  rtcPhase = phase;
}

// Millisecondi rimasti prima che intervenga il supervisore anti-blocco
uint32_t awakeBudgetLeftMs() {
  uint32_t limitMs = (uint32_t)MAX_AWAKE_SECONDS * 1000UL;
  uint32_t elapsed = millis();
  return (elapsed >= limitMs) ? 0 : (limitMs - elapsed);
}

// Una volta per ciclo di lettura completo: consuma un ciclo di pausa per ogni servizio sospeso
void tickServicePauses() {
  for (int i = 0; i < SVC_COUNT; i++) {
    svcPausedNow[i] = (rtcSvcPause[i] > 0);
    if (svcPausedNow[i]) {
      rtcSvcPause[i]--;
      Serial.printf("[REPAIR] %s in pausa (ancora %u cicli)\n", SERVICE_NAMES[i], (unsigned int)rtcSvcPause[i]);
    }
  }
}

// false se il servizio e' sospeso in questo ciclo
bool serviceAllowed(ServiceId svc) {
  return !svcPausedNow[svc];
}

void pauseService(ServiceId svc, uint8_t cycles, const char* why) {
  rtcSvcPause[svc] = cycles;
  rtcSvcFails[svc] = 0;
  char msg[40];
  snprintf(msg, sizeof(msg), "%s sospeso (%s)", SERVICE_NAMES[svc], why);
  logRepair(msg);
}

// Esito di un servizio: dopo troppi fallimenti di fila lo si mette in pausa per risparmiare veglia
void serviceResult(ServiceId svc, bool ok) {
  if (ok) {
    rtcSvcFails[svc] = 0;
    return;
  }
  if (rtcSvcFails[svc] < 255) rtcSvcFails[svc]++;
  if (rtcSvcFails[svc] >= SERVICE_FAILS_BEFORE_PAUSE) {
    pauseService(svc, SERVICE_PAUSE_CYCLES, "errori");
  }
}

// Dopo un riavvio anomalo: individua l'operazione che l'ha causato e la sospende
void handleAbnormalReset(uint8_t hungPhase, bool safetyTimeout) {
  if (rtcAbnormalStreak < 255) rtcAbnormalStreak++;
  Serial.printf("[REPAIR] Riavvio anomalo (%s) durante la fase %u, consecutivi=%u\n",
                safetyTimeout ? "blocco" : "crash", (unsigned int)hungPhase, (unsigned int)rtcAbnormalStreak);

  switch (hungPhase) {
    case PH_BLYNK: pauseService(SVC_BLYNK, SERVICE_HANG_PAUSE_CYCLES, "blocco"); break;
    case PH_NTP:   pauseService(SVC_NTP,   SERVICE_HANG_PAUSE_CYCLES, "blocco"); break;
    case PH_PWS:   pauseService(SVC_PWS,   SERVICE_HANG_PAUSE_CYCLES, "blocco"); break;
    default: break;
  }

  // Riavvii anomali ripetuti in fasi diverse: modalita' provvisoria, restano solo sensori e MQTT
  if (rtcAbnormalStreak >= 3) {
    rtcSvcPause[SVC_BLYNK] = SERVICE_HANG_PAUSE_CYCLES;
    rtcSvcPause[SVC_PWS] = SERVICE_HANG_PAUSE_CYCLES;
    logRepair("Modalita' provvisoria");
  }
}

/*==============================================================================
  GESTIONE SICURA BUS I2C E FILTRAGGIO MEDIANO SENSORI
==============================================================================*/
// Sblocco del bus I2C (NXP UM10204 par. 3.1.16): se un sensore e' rimasto a meta' di un byte
// tiene SDA bassa e blocca tutto il bus. Si generano fino a 9 impulsi di clock finche' rilascia
// SDA, poi una condizione di STOP. Solo pinMode/digitalWrite standard, nessun registro SoC.
// Ritorna true se il bus risulta libero al termine.
bool recoverI2CBus() {
  Wire.end();
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(20);

  bool sclLow = (digitalRead(SCL) == LOW);
  bool sdaLow = (digitalRead(SDA) == LOW);
  bool freed = !sdaLow && !sclLow;

  if (sclLow) {
    // Clock tenuto basso da un dispositivo: non recuperabile via software
    Serial.println("[I2C] Linea SCL bloccata bassa");
  } else if (sdaLow) {
    Serial.println("[I2C] Linea SDA bloccata bassa: invio impulsi di sblocco");
    pinMode(SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(SCL, HIGH);
    for (int i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
      digitalWrite(SCL, LOW);
      delayMicroseconds(10);
      digitalWrite(SCL, HIGH);
      delayMicroseconds(10);
    }
    // Condizione di STOP: SDA da bassa ad alta con SCL alta
    pinMode(SDA, OUTPUT_OPEN_DRAIN);
    digitalWrite(SDA, LOW);
    delayMicroseconds(10);
    digitalWrite(SCL, HIGH);
    delayMicroseconds(10);
    digitalWrite(SDA, HIGH);
    delayMicroseconds(10);
    pinMode(SDA, INPUT_PULLUP);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(20);
    freed = (digitalRead(SDA) == HIGH) && (digitalRead(SCL) == HIGH);
    Serial.println(freed ? "[I2C] Bus sbloccato" : "[I2C] Bus ancora bloccato");
  }

  Wire.begin();
  Wire.setTimeOut(50);
  return freed;
}

// Reset pulito tramite API ufficiale TwoWire, preceduto dallo sblocco del bus se serve
void resetI2CController() {
  Serial.println("[I2C] Reinizializzazione controller hardware I2C...");
  recoverI2CBus();
  safeDelay(20);
}

float computeMedian(float* arr, int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (arr[j] < arr[i]) {
        float tmp = arr[i];
        arr[i] = arr[j];
        arr[j] = tmp;
      }
    }
  }
  if (n % 2 == 1) {
    return arr[n / 2];
  }
  return (arr[(n / 2) - 1] + arr[n / 2]) * 0.5f;
}

// ---- Driver SHT35 interno (datasheet Sensirion SHT3x-DIS) ----
// Rispetto alla libreria usata fino alla v0.5.0 verifica il CRC di ogni lettura (un bit
// corrotto sul cavo produceva valori assurdi accettati come validi) e usa la misura
// single-shot invece della modalita' periodica a 10 Hz, che scaldava il sensore.
static uint8_t sht3xCrc8(const uint8_t* data, int len) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static bool sht3xCommand(uint16_t cmd) {
  Wire.beginTransmission(SHT_I2C_ADDR);
  Wire.write((uint8_t)(cmd >> 8));
  Wire.write((uint8_t)(cmd & 0xFF));
  return Wire.endTransmission() == 0;
}

// Ferma l'eventuale modalita' periodica, esegue il soft reset e spegne il riscaldatore
bool sht3xBegin() {
  sht3xCommand(0x3093);           // Break: esce dalla modalita' periodica (firmware precedenti)
  delay(2);
  bool ok = sht3xCommand(0x30A2); // Soft reset
  delay(3);
  if (ok) {
    sht3xCommand(0x3066);         // Riscaldatore spento (in caso di riavvio durante il ciclo)
    delay(1);
    sht3xCommand(0x3041);         // Azzera il registro di stato
    delay(1);
  }
  return ok;
}

bool sht3xSetHeater(bool on) {
  return sht3xCommand(on ? 0x306D : 0x3066);
}

// Lettura registro di stato (bit 13 = riscaldatore acceso)
bool sht3xReadStatus(uint16_t& status) {
  if (!sht3xCommand(0xF32D)) return false;
  delay(1);
  if (Wire.requestFrom(SHT_I2C_ADDR, (uint8_t)3) != 3) return false;
  uint8_t rx[3];
  for (int i = 0; i < 3; i++) rx[i] = Wire.read();
  if (sht3xCrc8(rx, 2) != rx[2]) return false;
  status = ((uint16_t)rx[0] << 8) | rx[1];
  return true;
}

// Misura single-shot, alta ripetibilita', senza clock stretching. 0 = ok, 1 = nessuna risposta, 2 = CRC errato
static uint8_t sht3xMeasure(float& t, float& h) {
  if (!sht3xCommand(0x2400)) return 1;
  safeDelay(16);                  // Tempo massimo di misura: 15.5 ms
  if (Wire.requestFrom(SHT_I2C_ADDR, (uint8_t)6) != 6) return 1;
  uint8_t rx[6];
  for (int i = 0; i < 6; i++) rx[i] = Wire.read();
  if (sht3xCrc8(rx, 2) != rx[2] || sht3xCrc8(rx + 3, 2) != rx[5]) return 2;

  uint16_t tTicks = ((uint16_t)rx[0] << 8) | rx[1];
  uint16_t hTicks = ((uint16_t)rx[3] << 8) | rx[4];
  t = -45.0f + (175.0f * ((float)tTicks / 65535.0f));
  h = 100.0f * ((float)hTicks / 65535.0f);
  if (h > 100.0f) h = 100.0f;
  if (h < 0.0f) h = 0.0f;
  return 0;
}

// Raccoglie fino a 5 campioni validi; ritorna quanti ne ha ottenuti
static int collectSHT35(float* tempSamples, float* humSamples, int& crcErrors) {
  int validCount = 0;
  for (int attempt = 0; attempt < SENSOR_MEDIAN_SAMPLES + 2 && validCount < SENSOR_MEDIAN_SAMPLES; attempt++) {
    float t = NAN, h = NAN;
    uint8_t res = sht3xMeasure(t, h);
    if (res == 2) crcErrors++;
    if (res == 0) {
      // Accetta 0.0 C reali invernali, scarta solo il frame nullo (0.0 C e 0.0 % simultanei) o fuori scala
      bool uninitializedGlitch = (fabsf(t) < 0.001f && fabsf(h) < 0.001f);
      if (isfinite(t) && isfinite(h) && !uninitializedGlitch &&
          t >= -40.0f && t <= 65.0f &&
          h >= 0.5f && h <= 100.0f) {
        tempSamples[validCount] = t;
        humSamples[validCount] = h;
        validCount++;
      }
    }
    safeDelay(20);
  }
  return validCount;
}

// Lettura SHT35 con scala di autoriparazione:
//   livello 0: lettura normale (servono almeno 3 campioni validi su 5)
//   livello 1: soft reset del sensore e nuova lettura
//   livello 2: sblocco bus I2C + reinizializzazione e nuova lettura
// Poi controlli di plausibilita' (salti impossibili, valori bloccati, condensa).
bool readSHT35Filtered() {
  shtValidSamples = 0;
  float tempSamples[SENSOR_MEDIAN_SAMPLES];
  float humSamples[SENSOR_MEDIAN_SAMPLES];
  int validCount = 0;
  int crcErrors = 0;
  int level = 0;

  for (level = 0; level < 3; level++) {
    if (level == 1) {
      Serial.println("[SHT35] Lettura insufficiente: soft reset del sensore");
      sht3xBegin();
    } else if (level == 2) {
      Serial.println("[SHT35] Ancora nessuna risposta: sblocco bus I2C");
      resetI2CController();
      sht3xBegin();
    } else if (sht_error) {
      sht_error = !sht3xBegin();
      if (sht_error) continue;
    }
    validCount = collectSHT35(tempSamples, humSamples, crcErrors);
    int minNeeded = (level == 0) ? 3 : 1;
    if (validCount >= minNeeded) break;
  }

  if (crcErrors > 0) {
    Serial.printf("[SHT35] %d letture scartate per CRC errato (disturbi sul cavo)\n", crcErrors);
  }

  if (level >= 3) {
    shtValidSamples = validCount;
    sht_error = true;
    return false;
  }
  if (level == 1) logRepair("SHT reset");
  if (level == 2) logRepair("SHT bus I2C");

  shtValidSamples = validCount;
  float t = computeMedian(tempSamples, validCount);
  float h = computeMedian(humSamples, validCount);

  // Salto impossibile rispetto al ciclo precedente (es. +15 C in 10 minuti): verifica con una
  // seconda lettura dopo il reset del sensore e si usa quella
  bool recentLast = isfinite(rtcShtLastT) && (rtcCycleCount - rtcShtLastCycle) <= 2;
  if (recentLast && (fabsf(t - rtcShtLastT) > 10.0f || fabsf(h - rtcShtLastH) > 45.0f)) {
    Serial.printf("[SHT35] Salto anomalo (%.1f C / %.1f %% -> %.1f C / %.1f %%): verifica\n",
                  rtcShtLastT, rtcShtLastH, t, h);
    sht3xBegin();
    int recheck = collectSHT35(tempSamples, humSamples, crcErrors);
    if (recheck >= 3) {
      float t2 = computeMedian(tempSamples, recheck);
      float h2 = computeMedian(humSamples, recheck);
      if (fabsf(t2 - t) > 1.0f || fabsf(h2 - h) > 5.0f) {
        logRepair("SHT valore anomalo");
      }
      t = t2;
      h = h2;
      shtValidSamples = recheck;
    }
  }

  // Valori identici bit per bit per molti cicli: il sensore restituisce sempre lo stesso frame
  if (isfinite(rtcShtLastT) && t == rtcShtLastT && h == rtcShtLastH) {
    if (rtcShtSameCount < 255) rtcShtSameCount++;
  } else {
    rtcShtSameCount = 0;
  }
  if (rtcShtSameCount >= FROZEN_VALUE_CYCLES) {
    rtcShtSameCount = 0;
    sht3xBegin();
    logRepair("SHT valori bloccati");
  }

  // Umidita' satura per ore: possibile condensa sul sensore, a fine ciclo si asciuga col riscaldatore
  if (h >= 99.0f) {
    if (rtcShtSatCount < 255) rtcShtSatCount++;
  } else {
    rtcShtSatCount = 0;
  }
  if (rtcShtSatCount >= SHT_HEATER_AFTER_CYCLES) {
    rtcShtSatCount = 0;
    shtHeaterPending = true;
  }

  temperature = t;
  humidity = h;
  rtcShtLastT = t;
  rtcShtLastH = h;
  rtcShtLastCycle = rtcCycleCount;
  sht_error = false;
  return true;
}

// Riscaldatore anti-condensa: acceso a fine ciclo, cosi' alla lettura successiva il sensore
// e' gia' tornato a temperatura ambiente
void runShtHeaterIfPending() {
  if (!shtHeaterPending || sht_error) return;
  shtHeaterPending = false;
  if (awakeBudgetLeftMs() < (uint32_t)(SHT_HEATER_SECONDS + 15) * 1000UL) {
    Serial.println("[SHT35] Tempo di veglia insufficiente: riscaldatore rimandato");
    rtcShtSatCount = SHT_HEATER_AFTER_CYCLES;
    return;
  }
  setPhase(PH_SENSORS);
  Serial.printf("[SHT35] Umidita' satura da %d cicli: riscaldatore per %d s\n",
                SHT_HEATER_AFTER_CYCLES, SHT_HEATER_SECONDS);
  if (!sht3xSetHeater(true)) return;
  safeDelay((uint32_t)SHT_HEATER_SECONDS * 1000UL);

  // Spegnimento verificato sul registro di stato: il riscaldatore non deve restare acceso in sleep
  bool off = false;
  for (int i = 0; i < 3 && !off; i++) {
    sht3xSetHeater(false);
    safeDelay(2);
    uint16_t st = 0;
    off = sht3xReadStatus(st) && !(st & 0x2000);
  }
  if (!off) sht3xBegin();  // Il soft reset spegne comunque il riscaldatore
  logRepair("SHT anticondensa");
}

// ---- BMP280 ----
// Registro ctrl_meas (0xF4): dopo un calo di tensione il sensore riparte in modalita' sleep e
// continua a restituire l'ultima conversione, quindi una pressione "valida" ma ferma.
static bool bmp280InNormalMode() {
  Wire.beginTransmission(BMP_I2C_ADDR);
  Wire.write((uint8_t)0xF4);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(BMP_I2C_ADDR, (uint8_t)1) != 1) return false;
  return (Wire.read() & 0x03) == 0x03;
}

// Raccoglie fino a 5 campioni; rawSamples riceve la pressione grezza (per il controllo blocchi)
static int collectBMP280(float* pressSamples, float* rawSamples) {
  int validCount = 0;
  for (int attempt = 0; attempt < SENSOR_MEDIAN_SAMPLES + 2 && validCount < SENSOR_MEDIAN_SAMPLES; attempt++) {
    float rawP = bmp.readPressure() / 100.0f;
    float tempForComp = !sht_error ? temperature : bmp.readTemperature();
    if (!isfinite(tempForComp) || tempForComp < -45.0f || tempForComp > 70.0f) {
      tempForComp = 15.0f;
    }

    if (isfinite(rawP) && rawP > 700.0f && rawP < 1100.0f) {
      float denom = tempForComp + 273.15f + (GRAD_TERMICO * (float)ALTITUDINE);
      if (denom > 50.0f) {
        float seaLevelP = rawP * powf(1.0f - ((GRAD_TERMICO * (float)ALTITUDINE) / denom), -5.257f);
        if (isfinite(seaLevelP) && seaLevelP >= 870.0f && seaLevelP <= 1085.0f) {
          rawSamples[validCount] = rawP;
          pressSamples[validCount++] = seaLevelP;
        }
      }
    }
    safeDelay(40);
  }
  return validCount;
}

// Lettura BMP280 con scala di autoriparazione:
//   livello 0: lettura normale (con ripristino della modalita' normale se il sensore e' in sleep)
//   livello 1: soft reset del sensore (registro 0xE0) e reinizializzazione
//   livello 2: sblocco bus I2C + reinizializzazione
bool readBMP280Filtered() {
  bmpValidSamples = 0;
  float pressSamples[SENSOR_MEDIAN_SAMPLES];
  float rawSamples[SENSOR_MEDIAN_SAMPLES];
  int validCount = 0;
  int level = 0;

  for (level = 0; level < 3; level++) {
    if (level == 1) {
      Serial.println("[BMP280] Nessuna lettura valida: soft reset del sensore");
      bmp.reset();
      safeDelay(10);
      bmp_error = !bmp.begin(BMP_I2C_ADDR);
    } else if (level == 2) {
      Serial.println("[BMP280] Ancora nessuna risposta: sblocco bus I2C");
      resetI2CController();
      bmp_error = !bmp.begin(BMP_I2C_ADDR);
    } else if (bmp_error) {
      bmp_error = !bmp.begin(BMP_I2C_ADDR);
    } else if (!bmp280InNormalMode()) {
      Serial.println("[BMP280] Sensore uscito dalla modalita' normale: reinizializzazione");
      bmp_error = !bmp.begin(BMP_I2C_ADDR);
      if (!bmp_error) logRepair("BMP modalita'");
    }
    if (bmp_error) continue;
    safeDelay(40);  // Prima conversione completa dopo begin()
    validCount = collectBMP280(pressSamples, rawSamples);
    if (validCount > 0) break;
  }

  if (level >= 3 || validCount == 0) {
    bmp_error = true;
    return false;
  }
  if (level == 1) logRepair("BMP reset");
  if (level == 2) logRepair("BMP bus I2C");

  bmpValidSamples = validCount;
  float rawMedian = computeMedian(rawSamples, validCount);
  pressure = computeMedian(pressSamples, validCount);

  // Pressione grezza identica bit per bit per molti cicli: conversioni ferme
  if (isfinite(rtcBmpLastRaw) && rawMedian == rtcBmpLastRaw) {
    if (rtcBmpSameCount < 255) rtcBmpSameCount++;
  } else {
    rtcBmpSameCount = 0;
  }
  rtcBmpLastRaw = rawMedian;
  if (rtcBmpSameCount >= FROZEN_VALUE_CYCLES) {
    rtcBmpSameCount = 0;
    bmp.reset();
    safeDelay(10);
    bmp_error = !bmp.begin(BMP_I2C_ADDR);
    logRepair("BMP valori bloccati");
  }

  bmp_error = false;
  return true;
}

/*==============================================================================
  GESTIONE EVENTI DI RETE E CONNESSIONE DUALE (ETHERNET / WIFI)
==============================================================================*/
void onEvent(arduino_event_id_t event) {
  switch (event) {
    case ARDUINO_EVENT_ETH_START:
      Serial.println("[ETH] Inizializzazione interfaccia");
      ETH.setHostname("esp32-ethernet");
      break;
    case ARDUINO_EVENT_ETH_CONNECTED:
      Serial.println("[ETH] Collegamento fisico attivo");
      break;
    case ARDUINO_EVENT_ETH_GOT_IP:
      Serial.println("[ETH] Indirizzo IP assegnato");
      Serial.println(ETH.fullDuplex() ? "Full Duplex" : "Half Duplex");
      Serial.print("Speed: ");
      Serial.println(ETH.linkSpeed());
      eth_connected = true;
      break;
    case ARDUINO_EVENT_ETH_DISCONNECTED:
      Serial.println("[ETH] Collegamento fisico perso");
      eth_connected = false;
      break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      wifi_connected = true;
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      wifi_connected = false;
      break;
    default:
      break;
  }
}

void connectToInternet() {
  // 1) Tentativo Ethernet (singola chiamata a ETH.begin per completare auto-negoziazione e DHCP)
  ETH.begin();
  unsigned long startTime = millis();
  while (!eth_connected && (millis() - startTime < 6000UL)) {
    // Se dopo 3 secondi non c'e' portante fisica sul cavo LAN, passa al WiFi
    if ((millis() - startTime > 3000UL) && !ETH.linkUp()) {
      break;
    }
    safeDelay(50);
  }

  // 2) Fallback automatico a WiFi se Ethernet non disponibile
  if (!eth_connected && isNonEmptyStr(WIFI_SSID)) {
    wifiAttempted = true;
    WiFi.persistent(false);  // Nessuna scrittura in flash a ogni connessione

    // Spesso il primo tentativo dopo il deep sleep fallisce (handshake scaduto, AP occupato):
    // un secondo tentativo pulito risolve la maggior parte dei casi
    for (int attempt = 1; attempt <= 2 && !wifi_connected; attempt++) {
      Serial.printf("[NET] Fallback a WiFi (tentativo %d/2)", attempt);
      WiFi.mode(WIFI_STA);
      if (rtcLowPowerMode) {
        // Dopo un brownout si limita il picco di corrente in trasmissione
        WiFi.setTxPower(WIFI_POWER_8_5dBm);
      }
      WiFi.begin(WIFI_SSID, WIFI_PASS);

      startTime = millis();
      uint32_t timeoutMs = (attempt == 1) ? 10000UL : 8000UL;
      while (!wifi_connected && (millis() - startTime < timeoutMs)) {
        safeDelay(250);
        Serial.print(".");
      }
      if (!wifi_connected) {
        Serial.println("\n[WiFi] Connessione fallita");
        WiFi.disconnect(true);
        safeDelay(500);
      } else if (attempt == 2) {
        logRepair("WiFi 2o tentativo");
      }
    }
    if (wifi_connected) {
      Serial.println("\n[WiFi] Connesso");
      Serial.print("[WiFi] IP assegnato: ");
      Serial.println(WiFi.localIP());
    }
  }
}

/*==============================================================================
  SINCRONIZZAZIONE ORARIO E FUSO ORARIO ITALIANO (CET / CEST)
==============================================================================*/
int lastSundayOfMonth(int year, int month) {
  int daysInMonth = 31;
  if (month == 4 || month == 6 || month == 9 || month == 11) {
    daysInMonth = 30;
  } else if (month == 2) {
    daysInMonth = (((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0)) ? 29 : 28;
  }

  // Calcolo calendario perpetuo (Sakamoto) immune a variabili TZ locali
  int y = year;
  int m = month;
  int d = daysInMonth;
  static const int t[] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
  if (m < 3) y -= 1;
  int dow = (y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7;  // 0 = Domenica
  return daysInMonth - dow;
}

bool isItalianDST(int year, int month, int day, int utcHour) {
  if (month < 3 || month > 10) return false;
  if (month > 3 && month < 10) return true;

  int lastSun = lastSundayOfMonth(year, month);
  if (month == 3) {
    return (day > lastSun) || (day == lastSun && utcHour >= 1);
  }
  return (day < lastSun) || (day == lastSun && utcHour < 1);
}

DateTime utcEpochToItalianDateTime(time_t utcEpoch) {
  struct tm utcTm;
  gmtime_r(&utcEpoch, &utcTm);

  int year = utcTm.tm_year + 1900;
  int month = utcTm.tm_mon + 1;
  int day = utcTm.tm_mday;
  bool dst = isItalianDST(year, month, day, utcTm.tm_hour);

  time_t localEpoch = utcEpoch + (dst ? 7200 : 3600);
  struct tm localTm;
  gmtime_r(&localEpoch, &localTm);

  return DateTime(localTm.tm_year + 1900,
                  localTm.tm_mon + 1,
                  localTm.tm_mday,
                  localTm.tm_hour,
                  localTm.tm_min,
                  localTm.tm_sec);
}

time_t italianDateTimeToUtcEpoch(const DateTime& localDt) {
  time_t approxUtc = (time_t)localDt.unixtime() - 3600;
  struct tm utcTm;
  gmtime_r(&approxUtc, &utcTm);
  bool dst = isItalianDST(utcTm.tm_year + 1900, utcTm.tm_mon + 1, utcTm.tm_mday, utcTm.tm_hour);
  return (time_t)localDt.unixtime() - (dst ? 7200 : 3600);
}

// Server NTP: se il primo non risponde (DNS, blocco UDP del provider) si provano gli altri
static const char* const NTP_SERVERS[] = { "pool.ntp.org", "time.google.com", "time.cloudflare.com", "ntp1.inrim.it" };
static constexpr int NTP_SERVER_COUNT = sizeof(NTP_SERVERS) / sizeof(NTP_SERVERS[0]);

bool updateRTC() {
  if (!(eth_connected || wifi_connected)) return false;

  time_t utcEpoch = 0;
  int usedServer = -1;
  for (int i = 0; i < NTP_SERVER_COUNT && usedServer < 0; i++) {
    timeClient.setPoolServerName(NTP_SERVERS[i]);
    if (timeClient.forceUpdate()) {
      utcEpoch = (time_t)timeClient.getEpochTime();
      if (utcEpoch >= 1735689600L) {  // Controllo validita' (>= 2025-01-01 UTC)
        usedServer = i;
      } else {
        Serial.printf("[NTP] Epoch non valido da %s\n", NTP_SERVERS[i]);
      }
    } else {
      Serial.printf("[NTP] Nessuna risposta da %s\n", NTP_SERVERS[i]);
    }
    pollRainFilter();
  }
  timeClient.setPoolServerName(NTP_SERVERS[0]);

  if (usedServer < 0) {
    Serial.println("[NTP] Aggiornamento orario fallito");
    return false;
  }
  if (usedServer > 0) {
    logRepair("NTP server di riserva");
  }

  DateTime localDt = utcEpochToItalianDateTime(utcEpoch);
  if (rtc_connected) {
    DateTime before = rtc.now();
    if (isDateTimeValid(before)) {
      long driftSec = (long)before.unixtime() - (long)localDt.unixtime();
      if (labs(driftSec) >= 60) {
        Serial.printf("[RTC] Orario corretto di %ld s\n", driftSec);
        logRepair("RTC corretto");
      }
    }
  }
  Serial.printf("[NTP] Sincronizzato (ora locale): %04d-%02d-%02d %02d:%02d:%02d\n",
                localDt.year(), localDt.month(), localDt.day(),
                localDt.hour(), localDt.minute(), localDt.second());

  if (rtc_connected) {
    rtc.adjust(localDt);
    LastNtpSyncDayKey = getDayKey(localDt);
  }
  now = localDt;
  return true;
}

void updateLocalTime() {
  if (rtc_connected) {
    DateTime rtcDt = rtc.now();
    if (isDateTimeValid(rtcDt)) {
      now = rtcDt;
      return;
    }
    Serial.println("[RTC] Lettura orario RTC fuori range!");
  }

  if (eth_connected || wifi_connected) {
    if (timeClient.update()) {
      time_t utcEpoch = (time_t)timeClient.getEpochTime();
      if (utcEpoch >= 1735689600L) {
        now = utcEpochToItalianDateTime(utcEpoch);
        if (rtc_connected) {
          rtc.adjust(now);
          LastNtpSyncDayKey = getDayKey(now);
        }
        return;
      }
    }
    Serial.println("[NTP] Fallback orario NTP non riuscito");
  }
}

/*==============================================================================
  CALCOLI METEO, OTA BLYNK E INVIO DATI ESTERNI
==============================================================================*/
float getDewPointC(float tempC, float hum) {
  float clampedHum = (hum < 1.0f) ? 1.0f : ((hum > 100.0f) ? 100.0f : hum);
  const float a = 17.62f;
  const float b = 243.12f;
  float alpha = ((a * tempC) / (b + tempC)) + logf(clampedHum / 100.0f);
  return (b * alpha) / (a - alpha);
}

float getDewPointF(float tempC, float hum) {
  return (getDewPointC(tempC, hum) * 9.0f / 5.0f) + 32.0f;
}

void checkForOTA() {
  if (!(eth_connected || wifi_connected) || !isNonEmptyStr(BLYNK_AUTH_TOKEN)) {
    blynk_error = true;
    Serial.println("[OTA] Connessione o token Blynk assenti, skip OTA");
    return;
  }

  if (!serviceAllowed(SVC_BLYNK)) {
    blynk_error = true;
    return;
  }

  Serial.println("[OTA] Controllo aggiornamenti firmware...");
  setPhase(PH_BLYNK);
  Blynk.config(BLYNK_AUTH_TOKEN);
  blynk_error = !Blynk.connect(3000);
  serviceResult(SVC_BLYNK, !blynk_error);
  if (blynk_error) {
    Serial.println("[OTA] Impossibile connettersi a Blynk per OTA");
    return;
  }

  // Finestra di 5 secondi per consentire a Blynk.Air di notificare InternalPinOTA
  unsigned long start = millis();
  while (millis() - start < 5000UL) {
    Blynk.run();
    pollRainFilter();
    delay(10);
  }
  Serial.println("[OTA] Check OTA completato");
}

// Oltre al codice HTTP conta il campo "success" della risposta JSON di PWSWeather
bool pwsResponseRejected(String body) {
  body.replace(" ", "");
  body.toLowerCase();
  return body.indexOf("\"success\":false") >= 0;
}

// Estrae il messaggio da {"error":{"code":"...","message":"..."},"success":false}; altrimenti il testo intero
String pwsErrorMessage(const String& body) {
  static const char KEY[] = "\"message\":\"";
  int start = body.indexOf(KEY);
  if (start < 0) return body;
  start += sizeof(KEY) - 1;
  int end = body.indexOf('"', start);
  return (end < 0) ? body.substring(start) : body.substring(start, end);
}

void sendDataViaHTTP(float sessionRainMm, float dailyRainMm) {
  if (!(eth_connected || wifi_connected)) {
    Serial.println("[HTTP] Nessuna connessione disponibile");
    return;
  }
  if (!isNonEmptyStr(serverUrl)) {
    return;
  }
  if (!serviceAllowed(SVC_PWS)) {
    return;
  }
  setPhase(PH_PWS);
  pwsAttempted = true;
  pwsOk = false;

  // Se l'orario non e' affidabile si lascia che sia il server ad applicare il proprio timestamp
  char dateBuf[40];
  if (isDateTimeValid(now)) {
    DateTime utcNow((uint32_t)italianDateTimeToUtcEpoch(now));
    snprintf(dateBuf, sizeof(dateBuf), "&dateutc=%04d-%02d-%02d+%02d:%02d:%02d",
             utcNow.year(), utcNow.month(), utcNow.day(),
             utcNow.hour(), utcNow.minute(), utcNow.second());
  } else {
    snprintf(dateBuf, sizeof(dateBuf), "&dateutc=now");
  }

  String url = String(serverUrl) + String(dateBuf);
  if (!sht_error) url += "&tempf=" + String(temperature * 9.0f / 5.0f + 32.0f, 1);
  url += "&rainin=" + String(sessionRainMm / 25.4f, 3);
  url += "&dailyrainin=" + String(dailyRainMm / 25.4f, 3);
  if (!bmp_error) url += "&baromin=" + String(pressure * 0.02952998f, 4);
  if (!sht_error) url += "&dewptf=" + String(getDewPointF(temperature, humidity), 1);
  if (!sht_error) url += "&humidity=" + String(humidity, 1);
  url += "&softwaretype=WStation&action=updateraw";

  HTTPClient http;
  http.setConnectTimeout(4000);
  http.setTimeout(4000);

  for (int retry = 0; retry < 3; retry++) {
    if (http.begin(url)) {
      int httpCode = http.GET();
      String body = (httpCode > 0) ? http.getString() : String();
      http.end();
      body.trim();
      pwsLastHttpCode = httpCode;

      if (httpCode == HTTP_CODE_OK && !pwsResponseRejected(body)) {
        pwsError[0] = '\0';
        pwsOk = true;
        serviceResult(SVC_PWS, true);
        Serial.println("[HTTP] Dati inviati correttamente");
        return;
      }
      // errorToString() descrive solo i codici negativi: per gli altri vale la risposta del server
      String reason = (httpCode > 0) ? pwsErrorMessage(body) : http.errorToString(httpCode);
      snprintf(pwsError, sizeof(pwsError), "%s", reason.c_str());
      Serial.printf("[HTTP] Tentativo %d/3 fallito, codice %d: %.200s\n",
                    retry + 1, httpCode, reason.c_str());
      // Rifiuto del server (ID, token o parametri): ripetere la stessa richiesta non serve
      if (httpCode == HTTP_CODE_OK || (httpCode >= 400 && httpCode < 500)) break;
    } else {
      Serial.printf("[HTTP] Tentativo %d/3: URL non valido o client non inizializzato\n", retry + 1);
      pwsLastHttpCode = 0;
      snprintf(pwsError, sizeof(pwsError), "URL non valido");
    }
    if (awakeBudgetLeftMs() < 30000UL) break;  // Lascia tempo a MQTT, che porta il report
    safeDelay(800);
  }
  serviceResult(SVC_PWS, false);
}

bool connectToMQTT() {
  if (!(eth_connected || wifi_connected) || !isNonEmptyStr(mqtt_server)) {
    return false;
  }

  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setBufferSize(MQTT_BUFFER_SIZE);
  mqttClient.setSocketTimeout(5);

  if (mqttClient.connected()) return true;

  String clientId = "ESP32-WStation-" + String((uint32_t)(ESP.getEfuseMac() & 0xFFFFFFULL), HEX);
  setPhase(PH_MQTT);

  // Fino a 3 tentativi con attese crescenti (broker in riavvio, DHCP appena assegnato, ARP)
  for (int attempt = 1; attempt <= 3; attempt++) {
    Serial.printf("[MQTT] Connessione al broker (tentativo %d/3)...", attempt);
    bool connected = false;
    if (isNonEmptyStr(mqtt_username)) {
      connected = mqttClient.connect(clientId.c_str(), mqtt_username, mqtt_password);
    } else {
      connected = mqttClient.connect(clientId.c_str());
    }

    if (connected) {
      Serial.println(" Connesso!");
      if (attempt > 1) logRepair("MQTT riconnesso");
      return true;
    }
    Serial.printf(" Fallita, rc=%d\n", mqttClient.state());
    if (attempt < 3) {
      if (awakeBudgetLeftMs() < 15000UL) break;
      safeDelay(1000UL * attempt);
    }
  }
  return false;
}

const char* resetReasonToStr(uint8_t reason) {
  switch (reason) {
    case ESP_RST_POWERON:   return "Accensione";
    case ESP_RST_EXT:       return "Esterno";
    case ESP_RST_SW:        return "Software";
    case ESP_RST_PANIC:     return "Crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:       return "Watchdog";
    case ESP_RST_DEEPSLEEP: return "DeepSleep";
    case ESP_RST_BROWNOUT:  return "Brownout";
    case ESP_RST_SDIO:      return "SDIO";
    case RESET_REASON_SAFETY_TIMEOUT: return "Timeout";
    default:                return "Sconosciuto";
  }
}

const char* wakeCauseToStr(esp_sleep_wakeup_cause_t c) {
  switch (c) {
    case ESP_SLEEP_WAKEUP_TIMER: return "Timer";
    case ESP_SLEEP_WAKEUP_EXT0:  return "Pioggia";
    default:                     return "Avvio";
  }
}

void formatDayKey(int dayKey, char* out, size_t len) {
  if (dayKey < 20000101 || dayKey > 20991231) {
    snprintf(out, len, "%s", ST_NA);
    return;
  }
  snprintf(out, len, "%04d-%02d-%02d", dayKey / 10000, (dayKey / 100) % 100, dayKey % 100);
}

// Aggiunge il nome di un modulo all'elenco errori/avvisi in base al suo stato
static void classifyModule(const char* name, const char* status,
                           char* errList, size_t errLen, int& errCount,
                           char* warnList, size_t warnLen, int& warnCount) {
  char* list = nullptr;
  size_t len = 0;
  if (status == ST_ERROR) {
    list = errList; len = errLen; errCount++;
  } else if (status == ST_WARNING) {
    list = warnList; len = warnLen; warnCount++;
  } else {
    return;
  }
  size_t used = strlen(list);
  if (used + strlen(name) + 2 >= len) return;
  if (used > 0) strncat(list, ",", len - used - 1);
  strncat(list, name, len - strlen(list) - 1);
}

// Report diagnostico completo di tutti i sottosistemi della stazione (topic mqtt_topic_error)
bool publishStatusReport() {
  if (!isNonEmptyStr(mqtt_topic_error)) return true;

  // ---- Determinazione stato di ogni sottosistema ----
  // Un sensore che non risponde e' "Avviso" finche' la stazione sta ancora provando a ripararlo,
  // "Errore" solo se il guasto persiste per SENSOR_ERROR_AFTER_CYCLES cicli consecutivi
  const char* shtSt = !sht_error ? ST_OK : (rtcShtFailCycles >= SENSOR_ERROR_AFTER_CYCLES ? ST_ERROR : ST_WARNING);
  const char* bmpSt = !bmp_error ? ST_OK : (rtcBmpFailCycles >= SENSOR_ERROR_AFTER_CYCLES ? ST_ERROR : ST_WARNING);

  bool rtcTimeOk = false;
  float rtcTempC = NAN;
  if (rtc_connected) {
    rtcTimeOk = isDateTimeValid(rtc.now());
    rtcTempC = rtc.getTemperature();
  }
  const char* rtcSt = (rtc_connected && rtcTimeOk) ? ST_OK : ST_ERROR;
  // Stato batteria tampone non rilevato (lettura del flag lostPower() rimossa volutamente)
  const char* rtcBattSt = ST_NA;

  // Ethernet e' il collegamento primario: se si e' in fallback WiFi e' un avviso, non un guasto
  const char* ethSt = eth_connected ? ST_OK : (wifi_connected ? ST_WARNING : ST_ERROR);
  const char* wifiSt = wifi_connected            ? ST_OK
                       : !isNonEmptyStr(WIFI_SSID) ? ST_OFF
                       : wifiAttempted             ? ST_ERROR
                                                   : ST_STANDBY;

  int todayKey = isDateTimeValid(now) ? getDayKey(now) : 0;
  const char* ntpSt = ST_OK;
  if (ntpResult == NTP_NOT_ATTEMPTED && svcPausedNow[SVC_NTP]) {
    ntpSt = ST_WARNING;
  } else if (ntpResult == NTP_SYNC_FAILED) {
    // Un NTP irraggiungibile e' grave solo se manca anche un orario RTC affidabile
    ntpSt = (rtc_connected && rtcTimeOk) ? ST_WARNING : ST_ERROR;
  } else if (ntpResult == NTP_NOT_ATTEMPTED && todayKey != 0 && LastNtpSyncDayKey != todayKey) {
    ntpSt = ST_WARNING;
  }

  // Un servizio sospeso dall'autoriparazione e' un avviso: la stazione lo riprovera' da sola
  const char* blynkSt = !isNonEmptyStr(BLYNK_AUTH_TOKEN) ? ST_OFF
                        : svcPausedNow[SVC_BLYNK]        ? ST_WARNING
                        : (blynk_error ? ST_ERROR : ST_OK);
  const char* pwsSt = !isNonEmptyStr(serverUrl) ? ST_OFF
                      : svcPausedNow[SVC_PWS]   ? ST_WARNING
                      : !pwsAttempted           ? ST_STANDBY
                      : (pwsOk ? ST_OK : ST_ERROR);

  bool reedStuck = (rtcArmedExt0Level == 0);
  const char* rainSt = (getValidEquivalentH() <= 0.0f) ? ST_ERROR : (reedStuck ? ST_WARNING : ST_OK);
  const char* reportSt = (rtcMissedReports > 0) ? ST_WARNING : ST_OK;

  // ---- Stato complessivo ----
  char errList[80] = "";
  char warnList[80] = "";
  int errCount = 0;
  int warnCount = 0;
  classifyModule("SHT",    shtSt,     errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  classifyModule("BMP",    bmpSt,     errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  classifyModule("RTC",    rtcSt,     errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  classifyModule("BATT",   rtcBattSt, errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  classifyModule("ETH",    ethSt,     errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  classifyModule("WIFI",   wifiSt,    errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  classifyModule("NTP",    ntpSt,     errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  classifyModule("BLYNK",  blynkSt,   errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  classifyModule("PWS",    pwsSt,     errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  classifyModule("RAIN",   rainSt,    errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  classifyModule("REPORT", reportSt,  errList, sizeof(errList), errCount, warnList, sizeof(warnList), warnCount);
  const char* overallSt = (errCount > 0) ? ST_ERROR : ((warnCount > 0) ? ST_WARNING : ST_OK);

  // ---- Informazioni di contesto ----
  char ipBuf[16] = "";
  const char* netIf = "Nessuna";
  if (eth_connected) {
    netIf = "ETH";
    snprintf(ipBuf, sizeof(ipBuf), "%s", ETH.localIP().toString().c_str());
  } else if (wifi_connected) {
    netIf = "WiFi";
    snprintf(ipBuf, sizeof(ipBuf), "%s", WiFi.localIP().toString().c_str());
  }

  char timeBuf[20] = "";
  bool timeValid = isDateTimeValid(now);
  if (timeValid) {
    snprintf(timeBuf, sizeof(timeBuf), "%04d-%02d-%02d %02d:%02d:%02d",
             now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second());
  }
  char ntpDayBuf[12];
  formatDayKey(LastNtpSyncDayKey, ntpDayBuf, sizeof(ntpDayBuf));

  const char* resetStr = resetReasonToStr(rtcLastResetReason);

  // ---- Costruzione JSON (chiavi piatte per template Home Assistant semplici) ----
  // Documento allocato nello heap (anche con ArduinoJson v6) per non gravare sullo stack del loop
#if ARDUINOJSON_VERSION_MAJOR >= 7
  JsonDocument doc;
#else
  DynamicJsonDocument doc(2048);
#endif
  doc["status"] = overallSt;
  doc["errors"] = errCount;
  doc["warnings"] = warnCount;
  doc["errorlist"] = errList;
  doc["warninglist"] = warnList;

  // Chiavi storiche (compatibilita' v0.4.x)
  doc["shtstatus"] = shtSt;
  doc["bmpstatus"] = bmpSt;
  doc["rtcstatus"] = rtcSt;
  doc["ethstatus"] = ethSt;
  doc["wifistatus"] = wifiSt;
  doc["blynkstatus"] = blynkSt;

  // Nuovi sottosistemi
  doc["rtcbattery"] = rtcBattSt;
  doc["ntpstatus"] = ntpSt;
  doc["pwsstatus"] = pwsSt;
  doc["rainstatus"] = rainSt;
  doc["reportstatus"] = reportSt;

  // Dettagli sensori
  doc["shtsamples"] = shtValidSamples;
  doc["bmpsamples"] = bmpValidSamples;
  if (!isnan(rtcTempC) && rtcTempC > -40.0f && rtcTempC < 85.0f) {
    doc["rtctemp"] = roundf(rtcTempC * 10.0f) / 10.0f;
  }
  doc["rainspikes"] = rtcRejectedSpikes;

  // Dettagli rete e servizi
  doc["netif"] = netIf;
  doc["ip"] = ipBuf;
  if (eth_connected) doc["ethspeed"] = ETH.linkSpeed();
  if (wifi_connected) doc["wifirssi"] = WiFi.RSSI();
  doc["ntpsync"] = ntpDayBuf;
  doc["pwscode"] = pwsLastHttpCode;
  doc["pwserror"] = pwsError;
  doc["missedreports"] = rtcMissedReports;

  // Dettagli sistema
  doc["fw"] = BLYNK_FIRMWARE_VERSION;
  doc["resetreason"] = resetStr;
  doc["wakecause"] = wakeCauseToStr(cause);
  doc["safetyresets"] = rtcSafetyResets;
  doc["cycles"] = rtcCycleCount;
  doc["awakems"] = (uint32_t)millis();
  doc["freeheap"] = (uint32_t)ESP.getFreeHeap();
  doc["interval"] = getSafeDeltaMinutes();

  // Autoriparazione
  char pausedList[24] = "";
  for (int i = 0; i < SVC_COUNT; i++) {
    if (rtcSvcPause[i] == 0 && !svcPausedNow[i]) continue;
    if (pausedList[0] != '\0') strncat(pausedList, ",", sizeof(pausedList) - strlen(pausedList) - 1);
    strncat(pausedList, SERVICE_NAMES[i], sizeof(pausedList) - strlen(pausedList) - 1);
  }
  doc["repairs"] = rtcRepairCount;
  doc["repairnow"] = repairNow;
  doc["lastrepair"] = rtcLastRepair;
  doc["paused"] = pausedList;
  doc["shtfails"] = rtcShtFailCycles;
  doc["bmpfails"] = rtcBmpFailCycles;
  doc["lowpower"] = rtcLowPowerMode;
  if (timeValid) {
    doc["time"] = timeBuf;
    doc["ts"] = (uint32_t)italianDateTimeToUtcEpoch(now);
  }

  static char payload[STATUS_PAYLOAD_SIZE];
  size_t len = serializeJson(doc, payload, sizeof(payload));
  bool sizeOk = (len > 0 && len < sizeof(payload) - 1);
  if (sizeOk && mqttClient.publish(mqtt_topic_error, payload, true)) {
    Serial.printf("[MQTT] Report stato pubblicato (%u bytes): %s (errori=%d, avvisi=%d)\n",
                  (unsigned int)len, overallSt, errCount, warnCount);
    return true;
  }

  // Fallback: report compatto (formato storico + causa del fallimento) per non restare senza diagnostica
  int mqttState = mqttClient.state();
  Serial.printf("[MQTT] Report esteso non pubblicato (%u bytes, overflow=%d, mqtt rc=%d): invio report compatto\n",
                (unsigned int)len, sizeOk ? 0 : 1, mqttState);
  if (!mqttClient.connected()) {
    connectToMQTT();
  }
  char compact[384];
  snprintf(compact, sizeof(compact),
           "{\"status\":\"%s\",\"errors\":%d,\"warnings\":%d,\"errorlist\":\"%s\",\"warninglist\":\"%s\","
           "\"shtstatus\":\"%s\",\"bmpstatus\":\"%s\",\"rtcstatus\":\"%s\",\"ethstatus\":\"%s\","
           "\"wifistatus\":\"%s\",\"blynkstatus\":\"%s\",\"fw\":\"%s\",\"reportfail\":\"len=%u rc=%d\"}",
           overallSt, errCount, warnCount, errList, warnList,
           shtSt, bmpSt, rtcSt, ethSt, wifiSt, blynkSt, BLYNK_FIRMWARE_VERSION,
           (unsigned int)len, mqttState);
  if (mqttClient.publish(mqtt_topic_error, compact, true)) {
    Serial.println("[MQTT] Report compatto pubblicato");
    return true;
  }
  Serial.println("[MQTT] Errore pubblicazione report stato");
  return false;
}

bool publishAllViaMQTT(float sessionRainMm, float dailyRainMm) {
  if (!connectToMQTT()) return false;

  // 1) Pubblicazione dati meteo JSON (chiavi identiche per Home Assistant)
  if (isNonEmptyStr(mqtt_topic_data)) {
#if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument dataDoc;
#else
    StaticJsonDocument<256> dataDoc;
#endif
    if (!sht_error) {
      dataDoc["temperature"] = roundf(temperature * 10.0f) / 10.0f;
      dataDoc["humidity"] = roundf(humidity * 10.0f) / 10.0f;
      dataDoc["dewpoint"] = roundf(getDewPointC(temperature, humidity) * 10.0f) / 10.0f;
    }
    if (!bmp_error) {
      dataDoc["pressure"] = roundf(pressure * 10.0f) / 10.0f;
    }
    dataDoc["watermm"] = roundf(sessionRainMm * 1000.0f) / 1000.0f;
    dataDoc["watermmdaily"] = roundf(dailyRainMm * 1000.0f) / 1000.0f;

    char dataPayload[256];
    size_t dataLen = serializeJson(dataDoc, dataPayload, sizeof(dataPayload));
    mqttDataOk = (dataLen > 0) && mqttClient.publish(mqtt_topic_data, dataPayload, true);
    if (!mqttDataOk && dataLen > 0) {
      // Connessione caduta tra connect e publish: una riconnessione e un secondo invio
      Serial.println("[MQTT] Pubblicazione dati fallita: riconnessione");
      mqttClient.disconnect();
      if (connectToMQTT()) {
        mqttDataOk = mqttClient.publish(mqtt_topic_data, dataPayload, true);
        if (mqttDataOk) logRepair("MQTT dati reinviati");
      }
    }
    if (mqttDataOk) {
      Serial.printf("[MQTT] Dati pubblicati (%u bytes)\n", (unsigned int)dataLen);
    } else {
      Serial.println("[MQTT] Errore pubblicazione dati");
    }
  }

  // 2) Report diagnostico esteso (aggiornato dopo l'effettiva lettura sensori e gli invii HTTP)
  bool statusOk = publishStatusReport();

  // Flush controllato dei pacchetti TCP prima del deep sleep
  for (int i = 0; i < 5; i++) {
    mqttClient.loop();
    safeDelay(20);
  }
  mqttClient.disconnect();
  safeDelay(30);
  return statusOk;
}

/*==============================================================================
  GESTIONE RISPARMIO ENERGETICO (DEEP SLEEP SICURO)
==============================================================================*/
void enterDeepSleep(bool justCompletedFullRead, int quickRetrySeconds) {
  // Completa eventuale validazione di un impulso attivo in corso
  if (isrPulseCandidate) {
    safeDelay(12);
  }
  pollRainFilter();
  updateLocalTime();

  int deltaMin = getSafeDeltaMinutes();
  int maxPeriodSec = deltaMin * 60;
  int secondsToNextRead = maxPeriodSec;
  uint64_t nowMonoMs = getRtcMonotonicMs();

  if (isDateTimeValid(now)) {
    secondsToNextRead = (deltaMin - (now.minute() % deltaMin)) * 60 - now.second();
    // Evita doppie letture ravvicinate (es. 03:00:00 + 03:00:06) se l'oscillatore anticipa
    if (secondsToNextRead <= 0 || (justCompletedFullRead && secondsToNextRead < 30)) {
      secondsToNextRead += maxPeriodSec;
    }
    // Margine di +2s per compensare l'anticipo dell'oscillatore RC interno in deep sleep
    secondsToNextRead += 2;
  } else if (!justCompletedFullRead &&
             nextScheduledReadMs > nowMonoMs &&
             (nextScheduledReadMs - nowMonoMs) <= ((uint64_t)(maxPeriodSec + 60) * 1000ULL)) {
    secondsToNextRead = (int)((nextScheduledReadMs - nowMonoMs) / 1000ULL);
    if (secondsToNextRead < 5) secondsToNextRead = 5;
  }

  // Tentativo rapido: un guasto appena comparso viene riverificato dopo 2 minuti invece di 10
  if (quickRetrySeconds > 0 && (quickRetrySeconds + 60) < secondsToNextRead) {
    secondsToNextRead = quickRetrySeconds;
    rtcQuickRetryDueMs = nowMonoMs + ((uint64_t)quickRetrySeconds * 1000ULL);
    rtcLastWasQuickRetry = true;
    logRepair("Riprova rapida");
  } else if (justCompletedFullRead) {
    rtcQuickRetryDueMs = 0;
    rtcLastWasQuickRetry = false;
  } else if (rtcQuickRetryDueMs > nowMonoMs) {
    // Risveglio da pioggia prima del tentativo rapido: lo si mantiene
    int retryLeft = (int)((rtcQuickRetryDueMs - nowMonoMs) / 1000ULL);
    if (retryLeft < 5) retryLeft = 5;
    if (retryLeft < secondsToNextRead) secondsToNextRead = retryLeft;
  }

  nextScheduledReadMs = getRtcMonotonicMs() + ((uint64_t)secondsToNextRead * 1000ULL);

  // Riferimento per il controllo dei salti d'orario del DS3231 al prossimo risveglio
  if (rtc_connected && isDateTimeValid(now)) {
    rtcPrevUtcEpoch = (uint32_t)italianDateTimeToUtcEpoch(now);
    rtcPrevMonoMs = getRtcMonotonicMs();
  }
  if (justCompletedFullRead) {
    rtcAbnormalStreak = 0;  // Ciclo completato regolarmente
  }

  // Attende che il contatto reed torni stabilmente LOW per almeno 30 ms prima di armare EXT0
  detachInterrupt(digitalPinToInterrupt(RAINGAUGE_PIN));
  unsigned long waitStart = millis();
  unsigned long lowSince = 0;
  bool pinIsLow = false;

  while ((millis() - waitStart) < 1500UL) {
    if (digitalRead(RAINGAUGE_PIN) == LOW) {
      if (lowSince == 0) lowSince = millis();
      if ((millis() - lowSince) >= 30UL) {
        pinIsLow = true;
        break;
      }
    } else {
      lowSince = 0;
    }
    delay(2);
  }

  int hours = secondsToNextRead / 3600;
  int minutes = (secondsToNextRead % 3600) / 60;
  int seconds = secondsToNextRead % 60;

  Serial.print("\n[Sleep] Deep sleep per ");
  if (hours > 0) Serial.printf("%dh ", hours);
  if (minutes > 0) Serial.printf("%dm ", minutes);
  Serial.printf("%ds\n", seconds);
  Serial.flush();

  // Configurazione standard ESP-IDF del pull-down RTC sul pin pluviometro
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
  rtc_gpio_init((gpio_num_t)RAINGAUGE_PIN);
  rtc_gpio_set_direction((gpio_num_t)RAINGAUGE_PIN, RTC_GPIO_MODE_INPUT_ONLY);
  rtc_gpio_pullup_dis((gpio_num_t)RAINGAUGE_PIN);
  rtc_gpio_pulldown_en((gpio_num_t)RAINGAUGE_PIN);

  if (pinIsLow) {
    rtcArmedExt0Level = 1;
    esp_sleep_enable_ext0_wakeup((gpio_num_t)RAINGAUGE_PIN, 1);
  } else {
    // Contatto reed fermo su HIGH: arma sul fronte di rilascio (LOW) evitando loop di wakeup
    rtcArmedExt0Level = 0;
    esp_sleep_enable_ext0_wakeup((gpio_num_t)RAINGAUGE_PIN, 0);
  }

  esp_sleep_enable_timer_wakeup((uint64_t)secondsToNextRead * US_TO_S_FACTOR);

  // Disarma il watchdog attivo subito prima di entrare in deep sleep
  setPhase(PH_SLEEP);
  safetyWatchdog.detach();
  esp_deep_sleep_start();
}

void timeStamp() {
  updateLocalTime();
  Serial.printf("[RTC] %04d-%02d-%02d %02d:%02d:%02d\n",
                now.year(), now.month(), now.day(),
                now.hour(), now.minute(), now.second());
}

void reboot() {
  Serial.println("\n[System] Salvataggio stato e riavvio...");
  safetyWatchdog.detach();
  saveRainStateToNVS(true);
  Serial.flush();
  delay(100);
  ESP.restart();
}

/*==============================================================================
  SETUP INIZIALE
==============================================================================*/
void setup() {
  cause = esp_sleep_get_wakeup_cause();

  // 1) Riconfigura immediatamente GPIO 4 con pull-down e campiona con API standard Arduino
  rtc_gpio_deinit((gpio_num_t)RAINGAUGE_PIN);
  pinMode(RAINGAUGE_PIN, INPUT_PULLDOWN);

  uint8_t wakeHighSamples = 0;
  if (cause == ESP_SLEEP_WAKEUP_EXT0 && rtcArmedExt0Level == 1) {
    for (int i = 0; i < RAIN_WAKE_TOTAL_SAMPLES; i++) {
      if (digitalRead(RAINGAUGE_PIN) == HIGH) {
        wakeHighSamples++;
      }
      if (i + 1 < RAIN_WAKE_TOTAL_SAMPLES) {
        delayMicroseconds(RAIN_WAKE_SAMPLE_INTERVAL_US);
      }
    }
    // Pre-imposta il lockout per ignorare eventuali rimbalzi meccanici durante il boot
    lastActiveTipUs = micros();
  }

  attachInterrupt(digitalPinToInterrupt(RAINGAUGE_PIN), onRainGaugeISR, RISING);

  // 2) Arma subito il supervisore anti-blocco (90 secondi massimi di veglia)
  safetyWatchdog.once(MAX_AWAKE_SECONDS, onSafetyTimeout);

  Serial.begin(115200);

  // 3) Ripristina stato pioggia da NVS dopo power-on, brownout, watchdog o OTA
  bool coldStart = (cause == ESP_SLEEP_WAKEUP_UNDEFINED || rtcMagic != RTC_STATE_MAGIC);
  if (coldStart) {
    bool rtcRamValid = (rtcMagic == RTC_STATE_MAGIC);
    uint8_t hungPhase = rtcPhase;
    bool safetyTimeout = rtcSafetyResetPending;
    if (!rtcRamValid) {
      // RAM RTC non inizializzata (distacco alimentazione): azzera i contatori diagnostici
      rtcCycleCount = 0;
      rtcMissedReports = 0;
      rtcSafetyResets = 0;
      rtcSafetyResetPending = false;
      safetyTimeout = false;
      rtcAbnormalStreak = 0;
      rtcLowPowerMode = false;
      for (int i = 0; i < SVC_COUNT; i++) { rtcSvcFails[i] = 0; rtcSvcPause[i] = 0; }
      rtcShtFailCycles = 0;
      rtcBmpFailCycles = 0;
      rtcShtLastT = NAN;
      rtcShtLastH = NAN;
      rtcShtLastCycle = 0;
      rtcShtSameCount = 0;
      rtcShtSatCount = 0;
      rtcBmpLastRaw = NAN;
      rtcBmpSameCount = 0;
      rtcLastWasQuickRetry = false;
      rtcQuickRetryDueMs = 0;
      rtcRepairCount = 0;
      rtcLastRepair[0] = '\0';
    }
    rtcMagic = RTC_STATE_MAGIC;
    rtcArmedExt0Level = 1;
    rtcRejectedSpikes = 0;
    rtcPrevUtcEpoch = 0;  // Dopo un reset il timer interno non e' un riferimento affidabile
    // Un riavvio forzato dal supervisore anti-blocco appare come reset software: lo si distingue
    uint8_t reason = (uint8_t)esp_reset_reason();
    rtcLastResetReason = safetyTimeout ? RESET_REASON_SAFETY_TIMEOUT : reason;
    rtcSafetyResetPending = false;
    loadRainStateFromNVS();

    // Autoriparazione dopo un riavvio anomalo: si sospende l'operazione che ha bloccato la stazione
    bool crashed = (reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT ||
                    reason == ESP_RST_TASK_WDT || reason == ESP_RST_WDT);
    if (rtcRamValid && (safetyTimeout || crashed)) {
      handleAbnormalReset(hungPhase, safetyTimeout);
    } else {
      rtcAbnormalStreak = 0;
    }
    // Brownout: alimentazione PoE al limite, si riducono i picchi di corrente del WiFi
    if (reason == ESP_RST_BROWNOUT && !rtcLowPowerMode) {
      rtcLowPowerMode = true;
      logRepair("WiFi potenza ridotta");
    }
  }
  setPhase(PH_BOOT);

  // Bus I2C: se una linea e' bloccata bassa (sensore rimasto a meta' trasmissione) la si sblocca
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(20);
  if (digitalRead(SDA) == LOW || digitalRead(SCL) == LOW) {
    if (recoverI2CBus()) logRepair("I2C sbloccato");
  } else {
    Wire.begin();
    Wire.setTimeOut(50);
  }

  rtc_connected = rtc.begin();
  if (!rtc_connected) {
    resetI2CController();
    rtc_connected = rtc.begin();
    if (rtc_connected) logRepair("RTC bus I2C");
  }
  if (rtc_connected) {
    DateTime dt = rtc.now();
    if (isDateTimeValid(dt)) {
      now = dt;
    }
  }

  // Salto d'orario del DS3231 (glitch I2C, oscillatore fermo): confronto con il timer interno
  // dell'ESP32, che continua a contare durante il deep sleep (tolleranza ampia: oscillatore RC)
  if (cause != ESP_SLEEP_WAKEUP_UNDEFINED && rtc_connected && isDateTimeValid(now) && rtcPrevUtcEpoch > 0) {
    uint64_t monoMs = getRtcMonotonicMs();
    if (monoMs > rtcPrevMonoMs) {
      long dRtc = (long)italianDateTimeToUtcEpoch(now) - (long)rtcPrevUtcEpoch;
      long dMono = (long)((monoMs - rtcPrevMonoMs) / 1000ULL);
      long tolerance = 120L + (dMono / 10L);
      if (labs(dRtc - dMono) > tolerance) {
        Serial.printf("[RTC] Salto d'orario sospetto: RTC %+ld s, timer interno %+ld s\n", dRtc, dMono);
        forceNtpSync = true;
      }
    }
  }

  // ---- GESTIONE RAPIDA WAKEUP DA PLUVIOMETRO (EXT0) ----
  if (cause == ESP_SLEEP_WAKEUP_EXT0) {
    Serial.println("\n[WAKE] Risveglio da GPIO pluviometro (EXT0)");

    if (rtcArmedExt0Level == 0) {
      Serial.println("[RAIN] Contatto reed rilasciato (ritornato LOW), ripristino funzionamento normale");
      rtcArmedExt0Level = 1;
    } else {
      bool pulseValid = (wakeHighSamples >= RAIN_MIN_WAKE_SAMPLES);
      uint64_t nowMs = getRtcMonotonicMs();
      bool debounceOk = (nowMs < lastTipRtcMs) || ((nowMs - lastTipRtcMs) >= RAIN_DEBOUNCE_MS);

      if (pulseValid && debounceOk) {
        recordValidRainTip();
      } else {
        rtcRejectedSpikes++;
        Serial.printf("[RAIN] Impulso spurio/rimbalzo scartato (campioni HIGH=%u/%d, debounceOk=%d, totScartati=%lu)\n",
                      (unsigned int)wakeHighSamples,
                      (int)RAIN_WAKE_TOTAL_SAMPLES,
                      debounceOk ? 1 : 0,
                      (unsigned long)rtcRejectedSpikes);
      }
    }

    int deltaMin = getSafeDeltaMinutes();
    bool slotDue = false;
    if (rtc_connected && isDateTimeValid(now)) {
      slotDue = ((now.minute() % deltaMin) == 0) && (RdLastMinutes != now.minute());
    } else if (nextScheduledReadMs > 0 && getRtcMonotonicMs() >= nextScheduledReadMs) {
      slotDue = true;
    }

    if (!slotDue) {
      enterDeepSleep(false);
      return;
    }
    needFullRead = true;
  } else {
    needFullRead = true;
  }

  // ---- INIZIALIZZAZIONE COMPLETA PER LETTURA E TRASMISSIONE ----
  Serial.println("\n==== INIZIALIZZAZIONE LETTURA COMPLETA ====");

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  Network.onEvent(onEvent);
#else
  WiFi.onEvent(onEvent);
#endif

  tickServicePauses();

  if (!OFFLINE_MOD) {
    setPhase(PH_NET);
    connectToInternet();
    checkForOTA();
  } else {
    Serial.println("[NET] Modalita' OFFLINE attiva");
  }

  timeClient.begin();

  // Sincronizzazione orario NTP -> RTC (al primo avvio, batteria scarica o 1 volta al giorno)
  if (!OFFLINE_MOD && (eth_connected || wifi_connected)) {
    bool timeCritical = !rtc_connected || rtc.lostPower() || !isDateTimeValid(now) || forceNtpSync;
    bool needNtpSync = timeCritical || (getDayKey(now) != LastNtpSyncDayKey);
    // La sincronizzazione giornaliera puo' essere sospesa, quella necessaria per un orario valido no
    if (needNtpSync && (timeCritical || serviceAllowed(SVC_NTP))) {
      setPhase(PH_NTP);
      ntpResult = updateRTC() ? NTP_SYNC_OK : NTP_SYNC_FAILED;
      if (forceNtpSync && ntpResult == NTP_SYNC_OK) logRepair("RTC risincronizzato");
    }
  } else if (!rtc_connected && !OFFLINE_MOD) {
    Serial.println("[RTC] Assente e nessuna rete disponibile: riprovo al prossimo ciclo");
  }

  setPhase(PH_SENSORS);
  sht_error = !sht3xBegin();
  if (sht_error) {
    Serial.println("[SHT35] Sensore non rilevato!");
  } else {
    Serial.println("[SHT35] Sensore configurato");
  }

  bmp_error = !bmp.begin(BMP_I2C_ADDR);
  if (bmp_error) {
    Serial.println("[BMP280] Sensore non rilevato!");
  } else {
    Serial.println("[BMP280] Sensore configurato");
  }

  Serial.println("==== SISTEMA PRONTO ====");
}

/*==============================================================================
  LOOP PRINCIPALE
==============================================================================*/
void loop() {
  int quickRetrySeconds = 0;
  pollRainFilter();
  updateLocalTime();

  if (cause == ESP_SLEEP_WAKEUP_TIMER) {
    Serial.println("[WAKE] Timer periodico scaduto");
  } else if (cause != ESP_SLEEP_WAKEUP_EXT0) {
    Serial.println("[WAKE] Avvio o reset sistema");
  }

  if (needFullRead) {
    Serial.println("\n==== NUOVA LETTURA SENSORI ====");
    rtcCycleCount++;
    timeStamp();
    Serial.println("Firmware: " + String(BLYNK_FIRMWARE_VERSION));

    checkAndApplyDayRollover(now);
    setPhase(PH_SENSORS);

    if (readSHT35Filtered()) {
      Serial.printf("Temperatura: %.1f C\n", temperature);
      Serial.printf("Umidita': %.1f %%\n", humidity);
    } else {
      Serial.println("[SHT35] Errore lettura sensore (dato scartato)");
    }

    if (readBMP280Filtered()) {
      Serial.printf("Pressione QNH: %.1f hPa\n", pressure);
    } else {
      Serial.println("[BMP280] Errore lettura pressione (dato scartato)");
    }

    // Conteggio cicli consecutivi in errore (decide tra "Avviso" ed "Errore" nel report)
    if (sht_error) {
      if (rtcShtFailCycles < 65535) rtcShtFailCycles++;
    } else {
      if (rtcShtFailCycles > 0) logRepair("SHT di nuovo attivo");
      rtcShtFailCycles = 0;
    }
    if (bmp_error) {
      if (rtcBmpFailCycles < 65535) rtcBmpFailCycles++;
    } else {
      if (rtcBmpFailCycles > 0) logRepair("BMP di nuovo attivo");
      rtcBmpFailCycles = 0;
    }

    pollRainFilter();
    float sessionRainMm = WaterMm;
    float dailyRainMm = WaterMmDaily;
    WaterMm = 0.0f;
    saveRainStateToNVS();

    Serial.printf("Pioggia sessione: %.3f mm\n", sessionRainMm);
    Serial.printf("Pioggia giornaliera: %.3f mm\n", dailyRainMm);
    if (rtcRejectedSpikes > 0) {
      Serial.printf("Impulsi spuri/rimbalzi filtrati: %lu\n", (unsigned long)rtcRejectedSpikes);
    }
    Serial.println("-------------------------------");

    if ((eth_connected || wifi_connected) && !OFFLINE_MOD) {
      if (!blynk_error && Blynk.connected()) {
        setPhase(PH_BLYNK);
        if (!sht_error) {
          Blynk.virtualWrite(V0, temperature);
          Blynk.virtualWrite(V1, humidity);
        }
        if (!bmp_error) {
          Blynk.virtualWrite(V2, pressure);
        }
        for (int i = 0; i < 5; i++) {
          Blynk.run();
          pollRainFilter();
          delay(10);
        }
      }
      sendDataViaHTTP(sessionRainMm, dailyRainMm);
      if (publishAllViaMQTT(sessionRainMm, dailyRainMm)) {
        // Report consegnato: azzera i contatori "una tantum" gia' comunicati
        rtcMissedReports = 0;
      } else {
        rtcMissedReports++;
      }
    } else if (OFFLINE_MOD) {
      Serial.println("[NET] Modalita' offline attiva, skip invio");
    } else {
      Serial.println("[NET] Nessuna connessione attiva per invio");
      rtcMissedReports++;
    }

    // Pioggia di sessione non consegnata: la si rimette nel contatore per il prossimo invio
    if (!mqttDataOk && !OFFLINE_MOD && sessionRainMm > 0.0f && isNonEmptyStr(mqtt_topic_data)) {
      WaterMm += sessionRainMm;
      saveRainStateToNVS();
      logRepair("Pioggia conservata");
    }

    if (isDateTimeValid(now)) {
      RdLastMinutes = now.minute();
    }

    // Guasto appena comparso (non persistente): nuovo tentativo anticipato, al massimo uno di fila
    bool newFault = (sht_error && rtcShtFailCycles == 1) ||
                    (bmp_error && rtcBmpFailCycles == 1) ||
                    (!OFFLINE_MOD && rtcMissedReports == 1);
    if (newFault && !rtcLastWasQuickRetry && !OFFLINE_MOD) {
      quickRetrySeconds = QUICK_RETRY_SECONDS;
    }

    if (quickRetrySeconds == 0) {
      runShtHeaterIfPending();
    } else if (shtHeaterPending) {
      rtcShtSatCount = SHT_HEATER_AFTER_CYCLES;  // Rimandato al ciclo successivo
    }
    Serial.println("===============================");
  }

  enterDeepSleep(true, quickRetrySeconds);
}

/*==============================================================================
  GESTIONE SICURA OTA BLYNK.AIR
==============================================================================*/
BLYNK_WRITE(InternalPinOTA) {
  Serial.println("\n[OTA] Avvio aggiornamento firmware...");

  // Estende il timeout di sicurezza per consentire download lenti e salva i contatori
  safetyWatchdog.detach();
  safetyWatchdog.once(MAX_OTA_SECONDS, onSafetyTimeout);
  saveRainStateToNVS(true);

  // Disattiva interrupt esterno durante la scrittura della SPI Flash
  detachInterrupt(digitalPinToInterrupt(RAINGAUGE_PIN));

  String url = param.asString();
  HTTPClient http;
  http.setConnectTimeout(10000);
  http.setTimeout(20000);

  if (http.begin(url)) {
    int httpCode = http.GET();
    if (httpCode == HTTP_CODE_OK) {
      int len = http.getSize();
      if (len > 0 && Update.begin((size_t)len)) {
        Client& client = http.getStream();
        size_t written = Update.writeStream(client);
        if (written == (size_t)len && Update.end(true) && !Update.hasError()) {
          http.end();
          Serial.println("[OTA] Aggiornamento completato e verificato!");
          reboot();
        } else {
          Update.abort();
        }
      }
    }
    http.end();
  }

  // Ripristina protezioni e funzionamento normale se il download OTA non va a buon fine
  attachInterrupt(digitalPinToInterrupt(RAINGAUGE_PIN), onRainGaugeISR, RISING);
  safetyWatchdog.detach();
  safetyWatchdog.once(MAX_AWAKE_SECONDS, onSafetyTimeout);
  Serial.println("[OTA] Aggiornamento fallito: mantenuto firmware corrente");
}
