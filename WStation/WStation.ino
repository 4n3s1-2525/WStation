/*
  Stazione Meteo ESP32 con Ethernet/WiFi (Olimex ESP32-PoE-ISO)
  Autore originale: Anesi Christian
  Versione 0.4.1 (Safe Edition) - Stabilita' garantita, zero codice custom boot/IRAM,
                                  persistenza NVS anti-usura e filtro pluviometro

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
#define BLYNK_FIRMWARE_VERSION "0.4.1"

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

// Librerie standard ufficiali
#include <BlynkSimpleEsp32.h>
#include <Arduino.h>
#include <Wire.h>
#include <ArtronShop_SHT3x.h>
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

// Stati globali periferiche e rete
static volatile bool eth_connected = false;
static volatile bool wifi_connected = false;
static bool rtc_connected = false;
static bool sht_error = false;
static bool bmp_error = false;
static bool blynk_error = true;

// Oggetti hardware e servizi
ArtronShop_SHT3x sht3x(0x44, &Wire);  // Sensore SHT35 (indirizzo I2C 0x44)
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
void updateRTC();
void updateLocalTime();
float getDewPointC(float tempC, float hum);
float getDewPointF(float tempC, float hum);
void checkForOTA();
void sendDataViaHTTP(float sessionRainMm, float dailyRainMm);
bool connectToMQTT();
void publishAllViaMQTT(float sessionRainMm, float dailyRainMm);
void enterDeepSleep(bool justCompletedFullRead);
void timeStamp();
void reboot();

/*==============================================================================
  SUPERVISIONE ANTI-BLOCCO (FAIL-SAFE WATCHDOG)
==============================================================================*/
// Eseguito dal task esp_timer se qualunque operazione blocca il sistema oltre il limite
void onSafetyTimeout() {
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
  GESTIONE SICURA BUS I2C E FILTRAGGIO MEDIANO SENSORI
==============================================================================*/
// Reset pulito tramite API ufficiale TwoWire (nessun bit-banging manuale sui pin)
void resetI2CController() {
  Serial.println("[I2C] Reinizializzazione controller hardware I2C...");
  Wire.end();
  safeDelay(20);
  Wire.begin();
  Wire.setTimeOut(50);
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

bool readSHT35Filtered() {
  if (sht_error) {
    sht_error = !sht3x.begin();
    if (sht_error) return false;
  }

  float tempSamples[SENSOR_MEDIAN_SAMPLES];
  float humSamples[SENSOR_MEDIAN_SAMPLES];
  int validCount = 0;

  for (int attempt = 0; attempt < SENSOR_MEDIAN_SAMPLES + 2 && validCount < SENSOR_MEDIAN_SAMPLES; attempt++) {
    if (sht3x.measure()) {
      float t = sht3x.temperature();
      float h = sht3x.humidity();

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
    safeDelay(35);
  }

  if (validCount < 3) {
    resetI2CController();
    if (sht3x.begin() && sht3x.measure()) {
      float t = sht3x.temperature();
      float h = sht3x.humidity();
      bool uninitializedGlitch = (fabsf(t) < 0.001f && fabsf(h) < 0.001f);
      if (isfinite(t) && isfinite(h) && !uninitializedGlitch &&
          t >= -40.0f && t <= 65.0f && h >= 0.5f && h <= 100.0f) {
        temperature = t;
        humidity = h;
        sht_error = false;
        return true;
      }
    }
    sht_error = true;
    return false;
  }

  temperature = computeMedian(tempSamples, validCount);
  humidity = computeMedian(humSamples, validCount);
  sht_error = false;
  return true;
}

bool readBMP280Filtered() {
  if (bmp_error) {
    bmp_error = !bmp.begin(0x76);
    if (bmp_error) return false;
  }

  float pressSamples[SENSOR_MEDIAN_SAMPLES];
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
          pressSamples[validCount++] = seaLevelP;
        }
      }
    }
    safeDelay(40);
  }

  if (validCount == 0) {
    // Riprova senza causare reboot del sistema
    resetI2CController();
    if (bmp.begin(0x76)) {
      safeDelay(40);
      float rawP = bmp.readPressure() / 100.0f;
      float tempForComp = !sht_error ? temperature : bmp.readTemperature();
      if (!isfinite(tempForComp) || tempForComp < -45.0f || tempForComp > 70.0f) tempForComp = 15.0f;
      float denom = tempForComp + 273.15f + (GRAD_TERMICO * (float)ALTITUDINE);
      if (isfinite(rawP) && rawP > 700.0f && denom > 50.0f) {
        float seaLevelP = rawP * powf(1.0f - ((GRAD_TERMICO * (float)ALTITUDINE) / denom), -5.257f);
        if (isfinite(seaLevelP) && seaLevelP >= 870.0f && seaLevelP <= 1085.0f) {
          pressure = seaLevelP;
          bmp_error = false;
          return true;
        }
      }
    }
    bmp_error = true;
    return false;
  }

  pressure = computeMedian(pressSamples, validCount);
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
    Serial.print("[NET] Fallback a WiFi");
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);

    startTime = millis();
    while (!wifi_connected && (millis() - startTime < 12000UL)) {
      safeDelay(250);
      Serial.print(".");
    }
    if (wifi_connected) {
      Serial.println("\n[WiFi] Connesso");
      Serial.print("[WiFi] IP assegnato: ");
      Serial.println(WiFi.localIP());
    } else {
      Serial.println("\n[WiFi] Connessione fallita");
      WiFi.disconnect(true);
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

void updateRTC() {
  if (!(eth_connected || wifi_connected)) return;

  if (!timeClient.forceUpdate()) {
    Serial.println("[NTP] Aggiornamento orario fallito");
    return;
  }

  time_t utcEpoch = (time_t)timeClient.getEpochTime();
  if (utcEpoch < 1735689600L) {  // Controllo validita' (>= 2025-01-01 UTC)
    Serial.println("[NTP] Epoch ricevuto non valido");
    return;
  }

  DateTime localDt = utcEpochToItalianDateTime(utcEpoch);
  Serial.printf("[NTP] Sincronizzato (ora locale): %04d-%02d-%02d %02d:%02d:%02d\n",
                localDt.year(), localDt.month(), localDt.day(),
                localDt.hour(), localDt.minute(), localDt.second());

  if (rtc_connected) {
    rtc.adjust(localDt);
    LastNtpSyncDayKey = getDayKey(localDt);
  }
  now = localDt;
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

  Serial.println("[OTA] Controllo aggiornamenti firmware...");
  Blynk.config(BLYNK_AUTH_TOKEN);
  blynk_error = !Blynk.connect(3000);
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

void sendDataViaHTTP(float sessionRainMm, float dailyRainMm) {
  if (!(eth_connected || wifi_connected)) {
    Serial.println("[HTTP] Nessuna connessione disponibile");
    return;
  }
  if (!isNonEmptyStr(serverUrl)) {
    return;
  }

  DateTime utcNow = isDateTimeValid(now) ? DateTime((uint32_t)italianDateTimeToUtcEpoch(now)) : now;
  char dateBuf[40];
  snprintf(dateBuf, sizeof(dateBuf), "&dateutc=%04d-%02d-%02d+%02d:%02d:%02d",
           utcNow.year(), utcNow.month(), utcNow.day(),
           utcNow.hour(), utcNow.minute(), utcNow.second());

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
      http.end();

      if (httpCode == HTTP_CODE_OK) {
        Serial.println("[HTTP] Dati inviati correttamente");
        return;
      }
      Serial.printf("[HTTP] Tentativo %d/3 fallito: %s\n",
                    retry + 1, http.errorToString(httpCode).c_str());
    }
    safeDelay(800);
  }
}

bool connectToMQTT() {
  if (!(eth_connected || wifi_connected) || !isNonEmptyStr(mqtt_server)) {
    return false;
  }

  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setBufferSize(384);
  mqttClient.setSocketTimeout(5);

  if (mqttClient.connected()) return true;

  String clientId = "ESP32-WStation-" + String((uint32_t)(ESP.getEfuseMac() & 0xFFFFFFULL), HEX);
  Serial.print("[MQTT] Connessione al broker...");

  bool connected = false;
  if (isNonEmptyStr(mqtt_username)) {
    connected = mqttClient.connect(clientId.c_str(), mqtt_username, mqtt_password);
  } else {
    connected = mqttClient.connect(clientId.c_str());
  }

  if (connected) {
    Serial.println(" Connesso!");
    return true;
  }

  Serial.printf(" Fallita, rc=%d\n", mqttClient.state());
  return false;
}

void publishAllViaMQTT(float sessionRainMm, float dailyRainMm) {
  if (!connectToMQTT()) return;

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
    if (dataLen > 0 && mqttClient.publish(mqtt_topic_data, dataPayload, true)) {
      Serial.printf("[MQTT] Dati pubblicati (%u bytes)\n", (unsigned int)dataLen);
    } else {
      Serial.println("[MQTT] Errore pubblicazione dati");
    }
  }

  // 2) Pubblicazione diagnostica stati (aggiornata dopo l'effettiva lettura sensori)
  if (isNonEmptyStr(mqtt_topic_error)) {
#if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument errDoc;
#else
    StaticJsonDocument<256> errDoc;
#endif
    errDoc["shtstatus"] = sht_error ? "Errore" : "Ok";
    errDoc["bmpstatus"] = bmp_error ? "Errore" : "Ok";
    errDoc["rtcstatus"] = rtc_connected ? "Ok" : "Errore";
    errDoc["ethstatus"] = eth_connected ? "Ok" : "Errore";
    errDoc["wifistatus"] = wifi_connected ? "Ok" : "Errore";
    errDoc["blynkstatus"] = blynk_error ? "Errore" : "Ok";

    char errPayload[256];
    size_t errLen = serializeJson(errDoc, errPayload, sizeof(errPayload));
    if (errLen > 0 && mqttClient.publish(mqtt_topic_error, errPayload, true)) {
      Serial.println("[MQTT] Status pubblicati correttamente");
    } else {
      Serial.println("[MQTT] Errore pubblicazione status");
    }
  }

  // Flush controllato dei pacchetti TCP prima del deep sleep
  for (int i = 0; i < 5; i++) {
    mqttClient.loop();
    safeDelay(20);
  }
  mqttClient.disconnect();
  safeDelay(30);
}

/*==============================================================================
  GESTIONE RISPARMIO ENERGETICO (DEEP SLEEP SICURO)
==============================================================================*/
void enterDeepSleep(bool justCompletedFullRead) {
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

  nextScheduledReadMs = getRtcMonotonicMs() + ((uint64_t)secondsToNextRead * 1000ULL);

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
  if (cause == ESP_SLEEP_WAKEUP_UNDEFINED || rtcMagic != RTC_STATE_MAGIC) {
    rtcMagic = RTC_STATE_MAGIC;
    rtcArmedExt0Level = 1;
    rtcRejectedSpikes = 0;
    loadRainStateFromNVS();
  }

  Wire.begin();
  Wire.setTimeOut(50);

  rtc_connected = rtc.begin();
  if (!rtc_connected) {
    resetI2CController();
    rtc_connected = rtc.begin();
  }
  if (rtc_connected) {
    DateTime dt = rtc.now();
    if (isDateTimeValid(dt)) {
      now = dt;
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

  if (!OFFLINE_MOD) {
    connectToInternet();
    checkForOTA();
  } else {
    Serial.println("[NET] Modalita' OFFLINE attiva");
  }

  timeClient.begin();

  // Sincronizzazione orario NTP -> RTC (al primo avvio, batteria scarica o 1 volta al giorno)
  if (!OFFLINE_MOD && (eth_connected || wifi_connected)) {
    bool needNtpSync = !rtc_connected ||
                       rtc.lostPower() ||
                       !isDateTimeValid(now) ||
                       (getDayKey(now) != LastNtpSyncDayKey);
    if (needNtpSync) {
      updateRTC();
    }
  } else if (!rtc_connected && !OFFLINE_MOD) {
    Serial.println("[RTC] Assente e nessuna rete disponibile: riprovo al prossimo ciclo");
  }

  sht_error = !sht3x.begin();
  if (sht_error) {
    Serial.println("[SHT35] Sensore non rilevato!");
  } else {
    Serial.println("[SHT35] Sensore configurato");
  }

  bmp_error = !bmp.begin(0x76);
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
  pollRainFilter();
  updateLocalTime();

  if (cause == ESP_SLEEP_WAKEUP_TIMER) {
    Serial.println("[WAKE] Timer periodico scaduto");
  } else if (cause != ESP_SLEEP_WAKEUP_EXT0) {
    Serial.println("[WAKE] Avvio o reset sistema");
  }

  if (needFullRead) {
    Serial.println("\n==== NUOVA LETTURA SENSORI ====");
    timeStamp();
    Serial.println("Firmware: " + String(BLYNK_FIRMWARE_VERSION));

    checkAndApplyDayRollover(now);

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
      publishAllViaMQTT(sessionRainMm, dailyRainMm);
    } else if (OFFLINE_MOD) {
      Serial.println("[NET] Modalita' offline attiva, skip invio");
    } else {
      Serial.println("[NET] Nessuna connessione attiva per invio");
    }

    if (isDateTimeValid(now)) {
      RdLastMinutes = now.minute();
    }
    Serial.println("===============================");
  }

  enterDeepSleep(true);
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
