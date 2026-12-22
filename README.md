# Weather Station ESP32 OLIMEX POE ISO IND 🌦️

[![Firmware](https://img.shields.io/badge/Firmware-v0.6.2%20Safe%20Edition-blue.svg)](https://github.com/4n3s1-2525/WStation/releases)
[![Hardware](https://img.shields.io/badge/Board-OLIMEX%20ESP32--PoE--ISO-green.svg)](https://www.olimex.com/Products/IoT/ESP32/ESP32-POE-ISO/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

Stazione meteorologica IoT professionale basata su **OLIMEX ESP32-POE-ISO** progettata per installazioni esterne/su tetto con:
- 🌡️ Lettura filtrata di **temperatura**, **umidità relativa**, **punto di rugiada**, **pressione atmosferica (QNH)** e **precipitazioni** (sessione + cumulato giornaliero)
- ⚡ Alimentazione **Power over Ethernet (PoE)** isolata galvanicamente e connettività di rete ridondata
- 🛡️ Architettura firmware **Safe Edition (v0.6.0)** con filtraggio multi-stadio anti-disturbo sul pluviometro, persistenza NVS e watchdog indipendente anti-blocco
- 🩺 **Autoriparazione (v0.6.0):** prima di segnalare un errore la stazione prova da sola a risolvere i guasti di sensori, bus I2C, orologio, rete e servizi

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
- 📊 **Qualità Dato Sensori:** filtro mediano a `5` campioni su **SHT35** e **BMP280**, verifica CRC di ogni lettura SHT35, scarto delle letture nulle/fuori range e reinizializzazione automatica del controller I2C.
- 🕰️ **Gestione Orario CET/CEST:** sincronizzazione giornaliera NTP → RTC **DS3231** con calcolo automatico dell'ora legale italiana ed esportazione UTC per PWSWeather.
- 📡 **Integrazione Multi-Piattaforma:** invio simultaneo a **Blynk** (con aggiornamenti **OTA via Blynk.Air**), **MQTT (JSON)** per Home Assistant e **PWSWeather**.
- 🔋 **Risparmio Energetico & Fail-Safe:** gestione intelligente del **Deep Sleep** con risveglio su timer periodico o impulso pluviometro (`EXT0`), protetta da supervisore watchdog indipendente (`90 s`).

---

## 🩺 Autoriparazione (v0.6.0)

Quando qualcosa non va la stazione prova interventi via via più incisivi e solo se il problema resta lo segnala come errore. Ogni intervento compare nel report diagnostico (`repairnow`, `lastrepair`, `repairs`).

| Problema | Cosa fa la stazione da sola |
| :--- | :--- |
| **SHT35 non risponde** o letture insufficienti | soft reset del sensore → sblocco del bus I2C e reinizializzazione → nuovo tentativo dopo 2 minuti. È `Avviso` al primo ciclo e `Errore` solo se il guasto persiste (`SENSOR_ERROR_AFTER_CYCLES`) |
| **Lettura SHT35 corrotta** (disturbi sul cavo) | ogni lettura è verificata con il CRC del sensore e scartata se errata (la libreria precedente non lo controllava) |
| **Salto impossibile** (es. +15 °C in 10 minuti) | reset del sensore e seconda lettura di conferma |
| **Valori bloccati** (stesso identico valore per 6 cicli) | reset del sensore (SHT35) o soft reset e reinizializzazione (BMP280) |
| **Condensa sull'SHT35** (UR ≥ 99% per 6 cicli) | riscaldatore interno per 10 s a fine ciclo, spegnimento verificato prima dello sleep |
| **BMP280 non risponde** o è tornato in modalità sleep dopo un calo di tensione | ripristino modalità normale → soft reset → sblocco bus I2C |
| **Bus I2C bloccato** (un sensore tiene SDA bassa) | 9 impulsi di clock + condizione di STOP (procedura NXP UM10204), solo con `pinMode`/`digitalWrite` standard |
| **Orario del DS3231 che salta** | confronto con il timer interno dell'ESP32 e risincronizzazione NTP immediata; correzioni ≥ 60 s registrate |
| **Server NTP irraggiungibile** | server di riserva: `time.google.com`, `time.cloudflare.com`, `ntp1.inrim.it` |
| **WiFi che non si collega** | secondo tentativo pulito (frequente dopo il deep sleep) |
| **Broker MQTT** non raggiungibile o connessione caduta | 3 tentativi con attese crescenti e reinvio dei dati |
| **Rete o broker assenti** | la pioggia di sessione non consegnata viene conservata e reinviata al ciclo successivo |
| **Blynk o PWSWeather** che falliscono 3 volte di fila | servizio sospeso per 3 cicli (`Avviso`), poi ritentato |
| **Blocco o crash** durante Blynk, NTP o PWSWeather | il servizio colpevole viene sospeso per 6 cicli; dopo 3 riavvii anomali di fila modalità provvisoria (solo sensori e MQTT) |
| **Brownout** (PoE al limite) | potenza di trasmissione WiFi ridotta fino al successivo distacco dell'alimentazione |

Un guasto che compare per la prima volta provoca un nuovo ciclo completo dopo `QUICK_RETRY_SECONDS` (2 minuti) invece di attendere la lettura successiva; al massimo uno di fila, così un guasto permanente non consuma energia. Tutti i parametri sono in `config.h`.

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
Dalla **v0.5.0** la stazione pubblica (retained) un report completo di tutti i sottosistemi a bordo; la **v0.6.0** aggiunge i campi dell'autoriparazione.
Le sei chiavi storiche (`shtstatus`, `bmpstatus`, `rtcstatus`, `ethstatus`, `wifistatus`, `blynkstatus`) sono mantenute per compatibilità.

```json
{
  "status": "Avviso",
  "errors": 0,
  "warnings": 1,
  "errorlist": "",
  "warninglist": "PWS",
  "shtstatus": "Ok",
  "bmpstatus": "Ok",
  "rtcstatus": "Ok",
  "ethstatus": "Ok",
  "wifistatus": "Standby",
  "blynkstatus": "Ok",
  "rtcbattery": "Ok",
  "ntpstatus": "Ok",
  "pwsstatus": "Errore",
  "rainstatus": "Ok",
  "reportstatus": "Ok",
  "shtsamples": 5,
  "bmpsamples": 5,
  "rtctemp": 21.5,
  "rainspikes": 0,
  "netif": "ETH",
  "ip": "192.168.1.50",
  "ethspeed": 100,
  "ntpsync": "2026-12-08",
  "pwscode": 401,
  "pwserror": "invalid station ID or password",
  "missedreports": 0,
  "fw": "0.6.2",
  "resetreason": "Accensione",
  "wakecause": "Timer",
  "safetyresets": 0,
  "cycles": 1234,
  "awakems": 8421,
  "freeheap": 215000,
  "interval": 10,
  "repairs": 3,
  "repairnow": "SHT reset",
  "lastrepair": "08/12 15:10 SHT reset",
  "paused": "",
  "shtfails": 0,
  "bmpfails": 0,
  "lowpower": false,
  "time": "2026-12-08 15:10:00",
  "ts": 1796742600
}
```

**Valori di stato:** `Ok`, `Avviso`, `Errore`, `Standby` (risorsa di riserva non necessaria), `Off` (funzione non configurata), `N/D` (non determinabile).
`status` è `Errore` se almeno un modulo è in errore, `Avviso` se almeno uno è in avviso, altrimenti `Ok`.

| Chiave | Significato |
| :--- | :--- |
| `shtstatus` / `bmpstatus` | Sensori SHT35 e BMP280 (`Avviso` = non risponde ma la stazione sta ancora provando a ripararlo); `shtsamples` / `bmpsamples` = campioni validi usati per la mediana (max 5) |
| `rtcstatus` | DS3231 presente e con orario valido |
| `rtcbattery` | `Avviso` se il DS3231 ha perso l'orario durante l'ultima mancanza di alimentazione (batteria tampone da sostituire) |
| `rtctemp` | Temperatura interna del DS3231 (temperatura scheda/contenitore, °C) |
| `ethstatus` | `Ok` se la LAN è attiva, `Avviso` se la stazione sta usando il fallback WiFi, `Errore` se nessuna rete |
| `wifistatus` | `Ok` attivo, `Standby` non necessario (ETH ok), `Errore` fallback fallito, `Off` SSID non configurato |
| `netif`, `ip`, `ethspeed`, `wifirssi` | Interfaccia attiva, indirizzo IP, velocità link Ethernet (Mbps), segnale WiFi (dBm) |
| `ntpstatus`, `ntpsync` | Esito sincronizzazione NTP→RTC e data dell'ultima sincronizzazione riuscita |
| `blynkstatus` | Connessione Blynk (necessaria anche per OTA Blynk.Air); `Avviso` se sospeso dall'autoriparazione |
| `pwsstatus`, `pwscode` | Invio a PWSWeather e ultimo codice HTTP (negativo = errore di connessione); `Avviso` se sospeso dall'autoriparazione (dalla v0.6.2 il codice resta quello dell'ultimo tentativo) |
| `pwserror` | Dalla v0.6.1: motivo dell'ultimo invio a PWSWeather fallito, come risposto dal server (vuoto se riuscito) |
| `rainstatus`, `rainspikes` | `Avviso` se il contatto reed risulta bloccato chiuso; impulsi spuri filtrati dall'avvio |
| `reportstatus`, `missedreports` | Cicli consecutivi precedenti in cui il report non è stato consegnato (rete/broker assenti) |
| `resetreason` | Causa dell'ultimo riavvio: `Accensione`, `Software` (es. OTA), `Timeout` (supervisore anti-blocco), `Watchdog`, `Crash`, `Brownout`, ... |
| `wakecause`, `cycles`, `safetyresets` | Causa del risveglio (`Timer`/`Pioggia`/`Avvio`), cicli di lettura e riavvii anti-blocco dall'accensione |
| `awakems`, `freeheap`, `interval` | Durata della veglia (ms), heap libero (byte), intervallo di lettura (min) |
| `repairs`, `repairnow`, `lastrepair` | Interventi di autoriparazione dall'accensione, interventi di questo ciclo, ultimo intervento con data e ora |
| `paused` | Servizi sospesi dall'autoriparazione (`BLYNK`, `NTP`, `PWS`) |
| `shtfails`, `bmpfails` | Cicli consecutivi con il sensore in errore (`Avviso` al primo, `Errore` da `SENSOR_ERROR_AFTER_CYCLES`) |
| `lowpower` | `true` dopo un brownout: potenza WiFi ridotta |
| `time`, `ts` | Ora locale del report e timestamp UNIX UTC (assenti se l'orario non è affidabile) |

### Home Assistant
La configurazione MQTT completa (sensori, sensori binari di problema e raggruppamento in un unico dispositivo) è in
[`homeassistant/wstation_status.yaml`](homeassistant/wstation_status.yaml).

### Virtual Pin Blynk
- **`V0`**: Temperatura esterna (°C)
- **`V1`**: Umidità relativa (%)
- **`V2`**: Pressione atmosferica QNH (hPa)

---

## 🖥️ Utilizzo e Diagnostica

1. **Alimentazione:** collega il cavo Ethernet PoE (o la porta USB per programmazione/debug) e verifica l'accensione del LED rosso di alimentazione sulla scheda Olimex.
2. **Monitor Seriale (`115200 baud`):** mostra la causa del risveglio (`EXT0` pluviometro o `TIMER`), gli scatti validati o filtrati, i valori mediani dei sensori e l'esito degli invii HTTP/MQTT.
3. **Aggiornamenti OTA:** carica il binario `.bin` esportato su **Blynk.Air** incrementando `BLYNK_FIRMWARE_VERSION`; la stazione scaricherà e verificherà il firmware al successivo risveglio programmato preservando il cumulato pioggia in NVS.
