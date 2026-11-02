/*********
  @author Evan Alif Widhyatma
  @version 4.0 Stable
*********/

//================ INCLUDE ================

#include "esp_sleep.h"
#include <esp_task_wdt.h>
#include <esp_idf_version.h>
#include <SPI.h>
#include <Wire.h>
#include <LoRa.h>
#include <WiFi.h>
#include <ArduinoOTA.h>

#ifndef ENABLE_LORA_OTA_TRIGGER
#define ENABLE_LORA_OTA_TRIGGER 0
#endif

//================ WATCHDOG & TIMEOUT CONFIG ================
#define WDT_TIMEOUT_SECONDS 15

//================ DEBUG LOGGING SYSTEM ================
// Aktifkan melalui build_flags di platformio.ini: -D ENABLE_DEBUG
#if defined(ENABLE_DEBUG) || defined(DEBUG_MODE) || defined(METEO_DEBUG)
  #define DEBUG_ENABLED 1
#else
  #define DEBUG_ENABLED 0
#endif

#if DEBUG_ENABLED
  #define DEBUG_INIT(baud)   do { Serial.begin(baud); delay(100); } while(0)
  #define DEBUG_PRINT(...)   Serial.print(__VA_ARGS__)
  #define DEBUG_PRINTLN(...) Serial.println(__VA_ARGS__)
  #define DEBUG_PRINTF(...)  Serial.printf(__VA_ARGS__)
  #define DEBUG_FLUSH()      Serial.flush()
#else
  #define DEBUG_INIT(baud)   ((void)0)
  #define DEBUG_PRINT(...)   ((void)0)
  #define DEBUG_PRINTLN(...) ((void)0)
  #define DEBUG_PRINTF(...)  ((void)0)
  #define DEBUG_FLUSH()      ((void)0)
#endif

//================ WIFI CONFIG ================
const char* WIFI_SSID = "JERUKAGUNG SEISMOLOGI"; // Ganti dengan SSID Anda
const char* WIFI_PASS = "JERIS6467";             // Ganti dengan Password WiFi

// Jeda mendengarkan sinyal OTA dari Gateway (dipersingkat dari 3000ms menjadi 800ms)
const unsigned long OTA_LISTEN_WINDOW_MS = 800;

#if ENABLE_LORA_OTA_TRIGGER
void startOTAMode();
#endif

#ifdef USE_SHT40
#include <Adafruit_SHT4x.h>
#endif

#ifdef USE_SHT31
#include "Adafruit_SHT31.h"
#endif

#ifdef USE_BMP280
#include <Adafruit_BMP280.h>
#endif

#ifdef USE_MS5611
#include "MS5611.h"
#endif

#ifdef USE_BH1750
#include <BH1750.h>
#endif

#ifdef USE_DS18B20
#include <OneWire.h>
#include <DallasTemperature.h>
#endif

#include "Adafruit_MAX1704X.h"

//================ DEVICE CONFIG ================

uint64_t uS_TO_S_FACTOR = 1000000;
uint64_t TIME_TO_SLEEP = 60;

//================ LORA PIN ================

#define ss 5
#define rst 16
#define dio0 4

//================ GPIO ================

const int ledPin = 2;

#ifdef USE_DS18B20
const uint8_t DS18_PIN = 25;
#endif

//================ SENSOR OBJECT ================

#ifdef USE_SHT31
Adafruit_SHT31 sht31 = Adafruit_SHT31();
#endif

#ifdef USE_SHT40
Adafruit_SHT4x sht4;
#endif

#ifdef USE_BMP280
Adafruit_BMP280 bmp;
#endif

#ifdef USE_MS5611
MS5611 ms5611(0x77);
#endif

#ifdef USE_BH1750
BH1750 lightMeter;
#endif

#ifdef USE_DS18B20
OneWire oneWire(DS18_PIN);
DallasTemperature dsSensors(&oneWire);
#endif

Adafruit_MAX17048 maxlipo;

//================ PAYLOAD STRUCT ================

#if defined(NODE_AGRO)

struct __attribute__((packed)) NodeAgro {
  uint8_t id;
  int16_t temp;
  uint16_t hum;
  uint32_t press;
  uint16_t volt;
  uint32_t lux;
  int16_t temp_ds;
};

NodeAgro paketAgro;

#elif defined(NODE_METEO)

struct __attribute__((packed)) NodeMeteo {
  uint8_t id;
  int16_t temp;
  uint16_t hum;
  uint32_t press;
  uint16_t volt;
};

NodeMeteo paketMeteo;

#endif

//================ HELPER: BULLETPROOF DEEP SLEEP ================
void goToDeepSleep(uint64_t sleepSeconds = TIME_TO_SLEEP) {
  DEBUG_PRINTF("[Power] Entering deep sleep for %llu s...\n", sleepSeconds);
  DEBUG_FLUSH();

  esp_task_wdt_reset();
  digitalWrite(ledPin, LOW);
  LoRa.sleep();
  Wire.end();

  esp_sleep_enable_timer_wakeup(sleepSeconds * uS_TO_S_FACTOR);
  esp_sleep_pd_config(ESP_PD_DOMAIN_XTAL, ESP_PD_OPTION_OFF);
#if !CONFIG_IDF_TARGET_ESP32C3
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_OFF);
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_SLOW_MEM, ESP_PD_OPTION_AUTO);
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_FAST_MEM, ESP_PD_OPTION_AUTO);
#endif

  esp_deep_sleep_start();
}

//================ SETUP ================
void setup() {
  DEBUG_INIT(115200);
  DEBUG_PRINTLN();
  DEBUG_PRINTLN(F("========================================"));
  DEBUG_PRINTLN(F("   MeteoSense Sender Node Starting"));
#if defined(NODE_AGRO)
  DEBUG_PRINTF("   Type: AGROMETEOROLOGI | ID: %d\n", ID);
#elif defined(NODE_METEO)
  DEBUG_PRINTF("   Type: METEOROLOGI     | ID: %d\n", ID);
#endif
  DEBUG_PRINTLN(F("========================================"));

  delay(500);
  setCpuFrequencyMhz(80);
  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, HIGH);

  // Initialize Hardware Task Watchdog (TWDT)
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  esp_task_wdt_config_t wdt_config = {
    .timeout_ms = WDT_TIMEOUT_SECONDS * 1000,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  esp_task_wdt_init(&wdt_config);
#else
  esp_task_wdt_init(WDT_TIMEOUT_SECONDS, true);
#endif
  esp_task_wdt_add(NULL);

  // Initialize I2C with Timeout Guard
  Wire.begin();
  Wire.setTimeOut(100); // 100ms timeout prevents hanging if SDA/SCL lines get stuck
  Wire.setClock(100000);

//================ SHT31 ================
#ifdef USE_SHT31
  bool sht31_ok = sht31.begin(0x45);
  if (sht31_ok) {
    sht31.reset();
    DEBUG_PRINTLN(F("[Sensor] SHT31 initialized OK"));
  } else {
    DEBUG_PRINTLN(F("[Sensor] SHT31 initialization FAILED"));
  }
#endif

//================ SHT40 ================
#ifdef USE_SHT40
  bool sht40_ok = sht4.begin();
  if (sht40_ok) {
    sht4.setPrecision(SHT4X_HIGH_PRECISION);
    sht4.setHeater(SHT4X_NO_HEATER);
    DEBUG_PRINTLN(F("[Sensor] SHT40 initialized OK"));
  } else {
    DEBUG_PRINTLN(F("[Sensor] SHT40 initialization FAILED"));
  }
#endif

//================ BMP280 ================
#ifdef USE_BMP280
  bool bmp_ok = bmp.begin(0x76);
  if (bmp_ok) {
    bmp.setSampling(
      Adafruit_BMP280::MODE_FORCED,     /* Operating Mode. */
      Adafruit_BMP280::SAMPLING_X2,     /* Temp. oversampling */
      Adafruit_BMP280::SAMPLING_X4,    /* Pressure oversampling */
      Adafruit_BMP280::FILTER_OFF,      /* Filtering. */
      Adafruit_BMP280::STANDBY_MS_4000   /* Standby time. */
    );
    DEBUG_PRINTLN(F("[Sensor] BMP280 initialized OK"));
  } else {
    DEBUG_PRINTLN(F("[Sensor] BMP280 initialization FAILED"));
  }
#endif

//================ MS5611 ================
#ifdef USE_MS5611
  bool ms5611_ok = ms5611.begin();
  if (ms5611_ok) {
    ms5611.setOversampling(OSR_ULTRA_HIGH);
    DEBUG_PRINTLN(F("[Sensor] MS5611 initialized OK"));
  } else {
    DEBUG_PRINTLN(F("[Sensor] MS5611 initialization FAILED"));
  }
#endif

//================ BH1750 ================
#ifdef USE_BH1750
  bool bh_ok = lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, 0x23);
  delay(200);
  if (bh_ok) {
    DEBUG_PRINTLN(F("[Sensor] BH1750 initialized OK"));
  } else {
    DEBUG_PRINTLN(F("[Sensor] BH1750 initialization FAILED"));
  }
#endif

//================ DS18B20 ================
#ifdef USE_DS18B20
  dsSensors.begin();
  DEBUG_PRINTLN(F("[Sensor] DS18B20 initialized OK"));
#endif

//================ MAX17048 ================
  bool max_ok = maxlipo.begin();
  if (max_ok) {
    maxlipo.setAlertVoltages(2.0, 4.2);
    DEBUG_PRINTLN(F("[Sensor] MAX17048 initialized OK"));
  } else {
    DEBUG_PRINTLN(F("[Sensor] MAX17048 initialization FAILED"));
  }

  esp_task_wdt_reset();

//================ READ SENSOR ================
  float tempi = NAN;
  float humi = NAN;
  float press = NAN;
  float volt = NAN;
#ifdef USE_BH1750
  float light = 0;
#endif
#ifdef USE_DS18B20
  float soilTemp = NAN;
#endif

//================ SHT31 READ ================
#ifdef USE_SHT31
  if (sht31_ok) {
    sht31.readBoth(&tempi, &humi);
    sht31.heater(false);
  }
#endif

//================ SHT40 READ ================
#ifdef USE_SHT40
  if (sht40_ok) {
    sensors_event_t humidityEvent, tempEvent;
    if (sht4.getEvent(&humidityEvent, &tempEvent)) {
      tempi = tempEvent.temperature;
      humi = humidityEvent.relative_humidity;
    }
  }
#endif

//================ BMP280 READ ================
#ifdef USE_BMP280
  if (bmp_ok) {
    bmp.takeForcedMeasurement();
    press = bmp.readPressure() / 100.0F;
  }
#endif

//================ MS5611 READ ================
#ifdef USE_MS5611
  if (ms5611_ok) {
    int res = ms5611.read();
    if (res == 0) {
      // Hanya membaca tekanan udara (hPa / mBar), suhu murni diukur oleh sensor SHT
      press = ms5611.getPressure();
    }
  }
#endif

//================ BH1750 READ ================
#ifdef USE_BH1750
  if (lightMeter.measurementReady()) {
    light = lightMeter.readLightLevel();
    if (light < 0 || isnan(light)) {
      light = 0;
    }
  }
#endif

//================ DS18B20 READ ================
#ifdef USE_DS18B20
  dsSensors.requestTemperatures();
  float t = dsSensors.getTempCByIndex(0);
  if (t != DEVICE_DISCONNECTED_C) {
    soilTemp = t;
  }
#endif

//================ BATTERY READ ================
  if (max_ok) {
    volt = maxlipo.cellVoltage();
  }

  DEBUG_PRINTLN(F("--- Sensor Measurements ---"));
  DEBUG_PRINT(F("  Temperature : "));
  if (isnan(tempi)) DEBUG_PRINTLN(F("NAN")); else { DEBUG_PRINT(tempi, 2); DEBUG_PRINTLN(F(" C")); }
  DEBUG_PRINT(F("  Humidity    : "));
  if (isnan(humi)) DEBUG_PRINTLN(F("NAN")); else { DEBUG_PRINT(humi, 2); DEBUG_PRINTLN(F(" %")); }
  DEBUG_PRINT(F("  Pressure    : "));
  if (isnan(press)) DEBUG_PRINTLN(F("NAN")); else { DEBUG_PRINT(press, 2); DEBUG_PRINTLN(F(" hPa")); }
  DEBUG_PRINT(F("  Battery     : "));
  if (isnan(volt)) DEBUG_PRINTLN(F("NAN")); else { DEBUG_PRINT(volt, 2); DEBUG_PRINTLN(F(" V")); }
#ifdef USE_BH1750
  DEBUG_PRINT(F("  Light (Lux) : ")); DEBUG_PRINTLN(light, 1);
#endif
#ifdef USE_DS18B20
  DEBUG_PRINT(F("  Soil Temp   : "));
  if (isnan(soilTemp)) DEBUG_PRINTLN(F("NAN")); else { DEBUG_PRINT(soilTemp, 2); DEBUG_PRINTLN(F(" C")); }
#endif

//================ LOW BATTERY MODE ================
  if (!isnan(volt) && volt > 2.0f && (volt * 100) <= 320) {
    DEBUG_PRINTLN(F("[Battery] WARNING: Voltage <= 3.2V! Long sleep 600s..."));
    uint64_t TIME_TO_SLEEP_LOW_BAT = 600;
    goToDeepSleep(TIME_TO_SLEEP_LOW_BAT);
  }

  esp_task_wdt_reset();

  //================ LORA INIT (Bounded Retry) ================
  LoRa.setPins(ss, rst, dio0);
  bool lora_ok = false;
  for (int attempt = 0; attempt < 3; attempt++) {
    pinMode(rst, OUTPUT);
    digitalWrite(rst, LOW);
    delay(10);
    digitalWrite(rst, HIGH);
    delay(10);

    if (LoRa.begin(922E6)) {
      lora_ok = true;
      break;
    }
    delay(200);
    esp_task_wdt_reset();
  }

  if (!lora_ok) {
    DEBUG_PRINTLN(F("[LoRa] FAILED to initialize radio! Entering deep sleep..."));
    goToDeepSleep(TIME_TO_SLEEP);
  } else {
    DEBUG_PRINTLN(F("[LoRa] Radio initialized OK @ 922 MHz"));
  }

  //================ LORA CONFIG ================
  LoRa.setGain(0);
  LoRa.setTxPower(14);
  LoRa.setSpreadingFactor(8);
  LoRa.setSignalBandwidth(250E3);
  LoRa.setCodingRate4(8);
  LoRa.enableCrc();
  LoRa.setSyncWord(0xE3);
  LoRa.setPreambleLength(8);

  //================ BUILD PAYLOAD ================

#if defined(NODE_AGRO)

  paketAgro.id = ID;
  paketAgro.temp = isnan(tempi) ? 0 : (int16_t)(tempi * 100);
  paketAgro.hum = isnan(humi) ? 0 : (uint16_t)(humi * 100);
  paketAgro.press = isnan(press) ? 0 : (uint32_t)(press * 100);
  paketAgro.volt = isnan(volt) ? 0 : (uint16_t)(volt * 100);
  paketAgro.lux = isnan(light) ? 0 : (uint32_t)(light * 100);
  paketAgro.temp_ds = isnan(soilTemp) ? 0 : (int16_t)(soilTemp * 100);

#elif defined(NODE_METEO)

  paketMeteo.id = ID;
  paketMeteo.temp = isnan(tempi) ? 0 : (int16_t)(tempi * 100);
  paketMeteo.hum = isnan(humi) ? 0 : (uint16_t)(humi * 100);
  paketMeteo.press = isnan(press) ? 0 : (uint32_t)(press * 100);
  paketMeteo.volt = isnan(volt) ? 0 : (uint16_t)(volt * 100);

#endif

  //================ SEND LORA ================

  DEBUG_PRINT(F("[LoRa] Sending packet... "));
  LoRa.beginPacket();

#if defined(NODE_AGRO)
  LoRa.write((uint8_t *)&paketAgro, sizeof(paketAgro));
#elif defined(NODE_METEO)
  LoRa.write((uint8_t *)&paketMeteo, sizeof(paketMeteo));
#endif
  LoRa.endPacket();
  DEBUG_PRINTLN(F("SENT!"));

#ifdef USE_BMP280
  if (bmp_ok) {
    bmp.setSampling(Adafruit_BMP280::MODE_SLEEP);
  }
#endif

  //================ TUNGGU PERINTAH OTA DARI GATEWAY (FAST WINDOW) ================
#if ENABLE_LORA_OTA_TRIGGER
  DEBUG_PRINTLN(F("[OTA] Listening for CMD:OTA window (800ms)..."));
  LoRa.receive();
  unsigned long startListen = millis();
  bool otaRequested = false;

  while (millis() - startListen < OTA_LISTEN_WINDOW_MS) {
    esp_task_wdt_reset();
    int packetSize = LoRa.parsePacket();
    if (packetSize) {
      String incoming = "";
      while (LoRa.available()) {
        incoming += (char)LoRa.read();
      }
      if (incoming == "CMD:OTA") {
        otaRequested = true;
        break;
      }
    }
  }

  if (otaRequested) {
    DEBUG_PRINTLN(F("[OTA] Trigger CMD:OTA received! Starting OTA mode..."));
    startOTAMode(); // Masuk ke mode OTA jika diminta gateway
  }
#endif

  // Normal sleep transition
  goToDeepSleep(TIME_TO_SLEEP);
}

#if ENABLE_LORA_OTA_TRIGGER
void startOTAMode() {
  DEBUG_PRINTLN(F("[OTA] Connecting to WiFi..."));
  digitalWrite(ledPin, HIGH);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  // Koneksi WiFi dengan timeout 15 detik agar baterai tidak terkuras jika WiFi offline
  unsigned long startWifi = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startWifi < 15000) {
    esp_task_wdt_reset();
    delay(200);
  }

  // Jika WiFi gagal terhubung, batalkan OTA dan kembali tidur
  if (WiFi.status() != WL_CONNECTED) {
    DEBUG_PRINTLN(F("[OTA] WiFi connection failed, returning to sleep"));
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    goToDeepSleep(TIME_TO_SLEEP);
    return;
  }

  // Kirim feedback balasan IP ke Gateway via LoRa
  String ipStr = WiFi.localIP().toString();
  DEBUG_PRINTF("[OTA] Connected! Local IP: %s\n", ipStr.c_str());
  String ackStr = "OTA_READY_IP:" + ipStr;
  LoRa.beginPacket();
  LoRa.print(ackStr);
  LoRa.endPacket();

  // Konfigurasi ArduinoOTA
  String hostname = "MeteoSense-Node" + String(ID);
  ArduinoOTA.setHostname(hostname.c_str());

  ArduinoOTA.begin();
  DEBUG_PRINTLN(F("[OTA] ArduinoOTA active. Waiting for upload..."));

  // Loop penanganan OTA dengan Safety Timeout (maks 3 menit)
  // Jika tidak ada proses upload baru dalam 3 menit, node otomatis kembali deep sleep
  unsigned long otaTimeout = millis() + 180000UL;
  while (millis() < otaTimeout) {
    esp_task_wdt_reset();
    ArduinoOTA.handle();
    delay(10);
  }

  // Timeout selesai tanpa upload, bersihkan dan masuk sleep
  DEBUG_PRINTLN(F("[OTA] Timeout reached. Returning to sleep."));
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  goToDeepSleep(TIME_TO_SLEEP);
}
#endif

void loop() {}
