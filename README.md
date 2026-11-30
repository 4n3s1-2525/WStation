# Weather Station ESP32 OLIMEX POE ISO IND 🌦️

[![Firmware](https://img.shields.io/badge/Firmware-v0.4.1%20Safe%20Edition-blue.svg)](https://github.com/4n3s1-2525/WStation/releases)
[![Hardware](https://img.shields.io/badge/Board-OLIMEX%20ESP32--PoE--ISO-green.svg)](https://www.olimex.com/Products/IoT/ESP32/ESP32-POE-ISO/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

Stazione meteorologica IoT professionale basata su **OLIMEX ESP32-POE-ISO** progettata per installazioni esterne/su tetto con:
- 🌡️ Lettura filtrata di **temperatura**, **umidità relativa**, **punto di rugiada**, **pressione atmosferica (QNH)** e **precipitazioni** (sessione + cumulato giornaliero)
- ⚡ Alimentazione **Power over Ethernet (PoE)** isolata galvanicamente e connettività di rete ridondata
- 🛡️ Architettura firmware **Safe Edition (v0.4.1)** con filtraggio multi-stadio anti-disturbo sul pluviometro, persistenza NVS e watchdog indipendente anti-blocco

---

## ✨ Caratteristiche Principali

- 🌐 **Connessione Duale Ethernet / Wi-Fi:** priorità alla rete cablata LAN8720 con fallback automatico su Wi-Fi in caso di assenza di link fisico.
- 🌧️ **Filtro Pluviometro Multi-Livello (`GPIO 4`):**
  - Pull-down RTC interno attivo anche durante il Deep Sleep contro disturbi elettromagnetici (EMI) e cavi lunghi sul tetto.
  - Campionamento multiplo immediato al risveglio (`5` letture in `2 ms`) per scartare spike elettrici brevi.
  - Dead-time anti-rimbalzo meccanico (`600 ms`) persistente tra i cicli di sleep.
  - Protezione anti-loop in caso di contatto reed bloccato chiuso (ghiaccio/detriti) con auto-ripristino.
  - Acquisizione interrupt continua anche durante le fasi di lettura sensori e invio dati di rete.
- 💾 **Persistenza Non Volatile (NVS) e Reset Mezzanotte Affidabile:** salvataggio selettivo su Flash (`Preferences`) del cumulato giornaliero per evitare azzeramenti in caso di riavvio o calo di alimentazione, con azzeramento automatico al cambio data effettivo (`YYYYMMDD`).
- 📊 **Qualità Dato Sensori:** filtro mediano a `5` campioni su **SHT35** e **BMP280**, scarto delle letture nulle/fuori range e reinizializzazione automatica del controller I2C.
- 🕰️ **Gestione Orario CET/CEST:** sincronizzazione giornaliera NTP → RTC **DS3231** con calcolo automatico dell'ora legale italiana ed esportazione UTC per PWSWeather.
- 📡 **Integrazione Multi-Piattaforma:** invio simultaneo a **Blynk** (con aggiornamenti **OTA via Blynk.Air**), **MQTT (JSON)** per Home Assistant e **PWSWeather**.
- 🔋 **Risparmio Energetico & Fail-Safe:** gestione intelligente del **Deep Sleep** con risveglio su timer periodico o impulso pluviometro (`EXT0`), protetta da supervisore watchdog indipendente (`90 s`).

---

## 🛠️ Hardware Necessario

| Componente | Quantità | Note / Specifiche |
| :--- | :---: | :--- |
| **OLIMEX ESP32-POE-ISO** | 1 | [Scheda tecnica ufficiale](https://www.olimex.com/Products/IoT/ESP32/ESP32-POE-ISO/) (LAN8720 + PoE isolato) |
| **Sensore SHT35** | 1 | Temperatura & Umidità I2C (`0x44`), range `-40°C ~ +125°C` |
| **Sensore BMP280** | 1 | Pressione barometrica I2C (`0x76`), range `300 ~ 1100 hPa` |
| **Modulo RTC DS3231** | 1 | Orologio real-time I2C (`0x68`) con batteria tampone, precisione `±2 ppm` |
| **Pluviometro a bascula** | 1 | Contatto reed magnetico normalmente aperto (chiude verso `3.3V`) |

---

## 🔌 Collegamenti Hardware (Pinout)

```plaintext
OLIMEX ESP32-POE-ISO         Periferiche / Sensori
-----------------------------------------------------------------
GPIO 13 (SDA)       <------> SDA (SHT35, BMP280, DS3231)
GPIO 16 (SCL)       -------> SCL (SHT35, BMP280, DS3231)
GPIO 4  (EXT0)      <------- Segnale Pluviometro (chiude su 3.3V)
3.3V                -------> VCC Sensori + Comune Reed Pluviometro
GND                 -------> GND Sensori
```

> **Nota sul pluviometro:** il pin `GPIO 4` utilizza il resistore di **pull-down interno** dell'ESP32 sia in fase attiva sia durante il Deep Sleep (`rtc_gpio_pulldown_en`). Il contatto reed deve quindi chiudere il circuito tra `3.3V` e `GPIO 4`.

---

## 💻 Installazione e Librerie

1. **Configurazione Board in Arduino IDE:**
   - Aggiungi l'URL del core ESP32 in *File → Preferenze → URL aggiuntive per il Gestore schede*:
     ```text
     https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
     ```
   - Installa il pacchetto **esp32** (by Espressif Systems) da *Strumenti → Scheda → Gestore schede*.
   - Seleziona la scheda **`OLIMEX ESP32-POE-ISO`** e uno schema partizioni con supporto OTA (es. *Default 4MB with spiffs* o *Minimal SPIFFS*).

2. **Librerie Richieste (Gestore Librerie Arduino):**
   - `Blynk` (by Volodymyr Shymanskyy)
   - `ArtronShop_SHT3x`
   - `Adafruit BMP280 Library` & `Adafruit Unified Sensor`
   - `RTClib` (by Adafruit)
   - `NTPClient` (by Fabrice Weinberg)
   - `PubSubClient` (by Nick O'Leary)
   - `ArduinoJson` (v6 o v7)

---

## ⚙️ Configurazione (`config.h`)

Apri il file `config.h` (o rinomina `config_template.h` in `config.h`) e compila i tuoi parametri personali:

- **Blynk & OTA:** `BLYNK_TEMPLATE_ID`, `BLYNK_TEMPLATE_NAME`, `BLYNK_AUTH_TOKEN`
- **Rete Wi-Fi (Fallback):** `WIFI_SSID`, `WIFI_PASS`
- **Broker MQTT:** `mqtt_server`, `mqtt_port`, `mqtt_username`, `mqtt_password`, `mqtt_topic_data`, `mqtt_topic_error`
- **PWSWeather:** `serverUrl` (es. `https://pwsupdate.pwsweather.com/api/v1/submitwx?ID=XXX&PASSWORD=YYY`)
- **Parametri Stazione & Pluviometro:**
  - `ALTITUDINE`: quota in metri s.l.m. per il calcolo della pressione ridotta al livello del mare (QNH)
  - `DATA_READ_DELTA_MINUTES`: intervallo tra le letture complete (es. `10` minuti)
  - `mlXReversal` e `rainGaugeArea`: volume per basculata (ml) e area di raccolta ($\text{dm}^2$) per il calcolo automatico di `equivalentH` (mm/scatto)
- **Taratura Filtro Pluviometro (opzionale):** `RAIN_DEBOUNCE_MS`, `RAIN_MIN_WAKE_SAMPLES`, `RAIN_MIN_ACTIVE_PULSE_US`, `MAX_AWAKE_SECONDS`

---

## 📡 Struttura Dati MQTT e Blynk

### Topic Dati (`mqtt_topic_data`)
Pubblicato in formato JSON ad ogni ciclo di lettura:
```json
{
  "temperature": 18.4,
  "humidity": 64.2,
  "dewpoint": 11.5,
  "pressure": 1015.8,
  "watermm": 0.183,
  "watermmdaily": 4.219
}
```

### Topic Diagnostica (`mqtt_topic_error`)
Pubblicato in formato JSON per il monitoraggio dello stato hardware e di rete:
```json
{
  "shtstatus": "Ok",
  "bmpstatus": "Ok",
  "rtcstatus": "Ok",
  "ethstatus": "Ok",
  "wifistatus": "Errore",
  "blynkstatus": "Ok"
}
```

### Virtual Pin Blynk
- **`V0`**: Temperatura esterna (°C)
- **`V1`**: Umidità relativa (%)
- **`V2`**: Pressione atmosferica QNH (hPa)

---

## 🖥️ Utilizzo e Diagnostica

1. **Alimentazione:** collega il cavo Ethernet PoE (o la porta USB per programmazione/debug) e verifica l'accensione del LED rosso di alimentazione sulla scheda Olimex.
2. **Monitor Seriale (`115200 baud`):** mostra la causa del risveglio (`EXT0` pluviometro o `TIMER`), gli scatti validati o filtrati, i valori mediani dei sensori e l'esito degli invii HTTP/MQTT.
3. **Aggiornamenti OTA:** carica il binario `.bin` esportato su **Blynk.Air** incrementando `BLYNK_FIRMWARE_VERSION`; la stazione scaricherà e verificherà il firmware al successivo risveglio programmato preservando il cumulato pioggia in NVS.
