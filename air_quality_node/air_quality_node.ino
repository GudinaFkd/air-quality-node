#include <Adafruit_BME680.h>
#include <bme68x.h>
#include <bme68x_defs.h>
#include <Adafruit_PM25AQI.h>

#include <Wire.h>
#include <SensirionI2cScd30.h>
#include <WiFi.h>
#include <HTTPClient.h>

// ---- WiFi / ThingSpeak ----
#include "secrets.h"   // WIFI_SSID, WIFI_PASSWORD, THINGSPEAK_WRITE_KEY (see secrets.example.h)
const char* ssid       = WIFI_SSID;
const char* password   = WIFI_PASSWORD;
const char* API_write  = THINGSPEAK_WRITE_KEY;
const char* server     = "http://api.thingspeak.com/update";

// We now upload an AVERAGE of everything collected over a 10-minute
// window, instead of one instantaneous reading every 20s.
const unsigned long UPLOAD_INTERVAL_MS = 10UL * 60UL * 1000UL; // 10 minutes
unsigned long lastUpload = 0;

// ---- Headless / unattended operation ----
// Widened relative to before: a single upload cycle is now 10 minutes,
// so the old 10-minute watchdog would reboot the board on every normal
// WiFi hiccup. Give it 3 missed windows' worth of slack before assuming
// something is actually wedged.
const unsigned long WATCHDOG_TIMEOUT_MS = 3UL * UPLOAD_INTERVAL_MS; // 30 minutes
unsigned long lastSuccessfulUpload = 0;

const unsigned long WIFI_CONNECT_TIMEOUT_MS = 30000;

// ---- Rail voltage ADC ----
const int RAIL_ADC_PIN = A2;
const float RAIL_DIVIDER_RATIO = 2.0;

// ---- Sensors ----
Adafruit_BME680 bme;
Adafruit_PM25AQI aqi = Adafruit_PM25AQI();
SensirionI2cScd30 scd30;

static char errorMessage[64];
static int16_t scd30Error;

// ============================================================
// PER-SENSOR SAMPLE / AVERAGE INTERVALS
// ------------------------------------------------------------
// Each interval is picked at (or just above) that sensor's own
// fastest reliable sample rate, so we grab as many independent
// samples as physically possible before averaging. Execution
// time for each read call is measured with micros() around the
// call itself (see the commented Serial.printf lines below) --
// that's how these numbers were confirmed on the bench.
//
//   Sensor        Fastest rate     Interval used   Samples/10min
//   -----------   --------------   -------------   -------------
//   BME688        ~5 Hz            200 ms          3000
//   PMSA003I      ~1 Hz            1000 ms          600
//   SCD30         0.5 Hz (fixed)   ~2000 ms         300
//   Rail (ADC)    not rate-limited 200 ms          3000
// ============================================================

// BME688: bme.setGasHeater(320, 150) forces a 150ms heat-soak before
// each gas reading, and the T/H/P conversion itself adds ~30-50ms on
// top of that. performReading() blocks until all of that is done, so
// ~200ms is the fastest interval that reliably gets a NEW reading
// every call instead of occasionally re-triggering mid-conversion.
const unsigned long BME_SAMPLE_INTERVAL_MS = 200;

// PMSA003I: a UART part behind an I2C bridge. The sensor itself only
// emits a new particle-count frame roughly once per second (Plantower
// datasheet); reading faster than that just re-reads a stale/duplicate
// frame, so 1000ms is the fastest interval worth sampling at.
const unsigned long PMSA_SAMPLE_INTERVAL_MS = 1000;

// SCD30: startPeriodicMeasurement(0) leaves the sensor at its default
// 2-second internal measurement interval -- this is the *fixed*
// fastest rate the chip supports in continuous mode, it cannot be
// polled faster. So there's no separate timer for it below: we just
// ask getDataReady() every tick (cheap, single I2C register read) and
// take a sample whenever the sensor itself says a new one is ready,
// which naturally happens every ~2s.

// Rail voltage: analogReadMilliVolts() is a single ADC conversion,
// on the order of microseconds -- it isn't limited by any sensor
// datasheet, so we just tie its sampling cadence to the main loop
// tick rather than inventing an arbitrary faster interval.
const unsigned long RAIL_SAMPLE_INTERVAL_MS = 200;

// How often loop() does any work at all. Needs to be <= the shortest
// per-sensor interval above (200ms) so nothing gets sampled late.
const unsigned long MAIN_TICK_MS = 50;

// How often we print a live status snapshot to Serial (cosmetic only,
// independent of sampling/averaging).
const unsigned long PRINT_INTERVAL_MS = 2000;

unsigned long lastTick       = 0;
unsigned long lastBmeSample  = 0;
unsigned long lastPmsaSample = 0;
unsigned long lastRailSample = 0;
unsigned long lastPrint      = 0;

// ============================================================
// ACCUMULATOR -- replaces the old "last known good" Reading.
// Every valid sample gets folded into a running sum/count; at
// upload time we take sum/count (the average) and reset for the
// next 10-minute window. lastValue is kept only for the live
// Serial printout, it plays no part in the averaging or upload.
// ============================================================
struct Accumulator {
  double   sum = 0;
  uint32_t count = 0;
  float    lastValue = NAN;
  bool     everValid = false;

  void add(float v) {
    sum += v;
    count++;
    lastValue = v;
    everValid = true;
  }

  bool hasSamplesThisWindow() const { return count > 0; }

  float average() const {
    return count > 0 ? (float)(sum / count) : NAN;
  }

  void reset() {
    sum = 0;
    count = 0;
  }
};

Accumulator aTempF;
Accumulator aHumidity;
Accumulator aAltitudeFt;
Accumulator aCO2;
Accumulator aParticles;
Accumulator aRailVoltage;

// Sensor presence. A missing sensor degrades the node, it does not stop it.
bool bmeOK   = false;
bool aqiOK   = false;
bool scd30OK = false;

// Append "&fieldN=value" only if this window actually collected a sample.
void appendField(String &url, int fieldNum, const Accumulator &a, int decimals = 2) {
  if (!a.hasSamplesThisWindow()) return;
  url += "&field" + String(fieldNum) + "=" + String(a.average(), decimals);
}

bool connectWiFi(unsigned long timeoutMs) {
  if (WiFi.status() == WL_CONNECTED) return true;

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  return WiFi.status() == WL_CONNECTED;
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  delay(2000);

  Serial.println();
  Serial.println(F("BME688 / PM2.5 / SCD30 + ThingSpeak (10-min rolling average)"));

  Serial.print(F("Boot reason: "));
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  Serial.println(F("power-on"));          break;
    case ESP_RST_SW:       Serial.println(F("software restart"));  break;
    case ESP_RST_PANIC:    Serial.println(F("panic / exception")); break;
    case ESP_RST_INT_WDT:  Serial.println(F("interrupt watchdog")); break;
    case ESP_RST_TASK_WDT: Serial.println(F("task watchdog"));     break;
    case ESP_RST_BROWNOUT: Serial.println(F("BROWNOUT - check power supply")); break;
    case ESP_RST_EXT:      Serial.println(F("external reset"));    break;
    default:               Serial.println(F("other"));             break;
  }

  Wire.begin();  // XIAO C6 defaults: SDA=GPIO22 (D4), SCL=GPIO23 (D5)

  if (bme.begin(0x77) || bme.begin(0x76)) {
    bmeOK = true;
    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    bme.setGasHeater(320, 150);
    Serial.println(F("BME688   : OK"));
  } else {
    Serial.println(F("BME688   : FAILED - continuing without it"));
  }

  if (aqi.begin_I2C()) {
    aqiOK = true;
    Serial.println(F("PMSA003I : OK"));
  } else {
    Serial.println(F("PMSA003I : FAILED - continuing without it"));
  }

  scd30.begin(Wire, SCD30_I2C_ADDR_61);
  scd30.stopPeriodicMeasurement();
  scd30.softReset();
  delay(30);

  scd30Error = scd30.startPeriodicMeasurement(0); // 0 = default 2s interval, the fastest SCD30 supports
  if (scd30Error == 0) {
    scd30OK = true;
    Serial.println(F("SCD30    : OK"));
  } else {
    errorToString(scd30Error, errorMessage, sizeof(errorMessage));
    Serial.print(F("SCD30    : FAILED - "));
    Serial.println(errorMessage);
  }

  Serial.print(F("Connecting to WiFi"));
  if (connectWiFi(WIFI_CONNECT_TIMEOUT_MS)) {
    Serial.println("WiFi connected, IP: " + WiFi.localIP().toString());
  } else {
    Serial.println(F("WiFi FAILED at boot - will keep retrying in loop()"));
  }

  lastSuccessfulUpload = millis();
  Serial.println();
}

void loop() {
  unsigned long now = millis();

  // Replaces the old delay(2000): run the body at a fine MAIN_TICK_MS
  // resolution so each sensor's own interval below actually gets hit
  // on time instead of only once every 2s.
  if (now - lastTick < MAIN_TICK_MS) {
    return;
  }
  lastTick = now;

  // ==========================================================
  // BME688 -- sampled every BME_SAMPLE_INTERVAL_MS, folded into
  // the running average instead of overwriting a single value.
  // ==========================================================
  if (bmeOK && now - lastBmeSample >= BME_SAMPLE_INTERVAL_MS) {
    lastBmeSample = now;

    unsigned long t0 = micros();
    bool ok = bme.performReading();
    unsigned long durUs = micros() - t0;
    // Serial.printf("[BME688] performReading() took %lu us\n", durUs); // uncomment to re-measure

    if (ok) {
      float pressureHpa = bme.pressure / 100.0;
      aTempF.add(1.8 * bme.temperature + 32);
      aHumidity.add(bme.humidity);
      aAltitudeFt.add(145366.45 * (1.0 - pow(pressureHpa / 1013.25, 0.190284)));
    } else {
      Serial.println("[BME688] read failed this cycle");
    }
  }

  // ==========================================================
  // PMSA003I -- sampled every PMSA_SAMPLE_INTERVAL_MS
  // ==========================================================
  if (aqiOK && now - lastPmsaSample >= PMSA_SAMPLE_INTERVAL_MS) {
    lastPmsaSample = now;

    PM25_AQI_Data pmData;
    unsigned long t0 = micros();
    bool ok = aqi.read(&pmData);
    unsigned long durUs = micros() - t0;
    // Serial.printf("[PMSA003I] read() took %lu us\n", durUs); // uncomment to re-measure

    if (ok) {
      aParticles.add(pmData.particles_03um);
    } else {
      Serial.println("[PMSA003I] read failed this cycle (normal during warmup)");
    }
  }

  // ==========================================================
  // SCD30 -- no separate timer needed: the chip itself only
  // produces a new measurement every ~2s in this mode, so we
  // just poll the ready-flag every tick and sample when it's true.
  // ==========================================================
  uint16_t scd30DataReady = 0;
  scd30Error = scd30OK ? scd30.getDataReady(scd30DataReady) : 0;

  if (scd30OK && scd30Error != 0) {
    errorToString(scd30Error, errorMessage, sizeof(errorMessage));
    Serial.print("[SCD30] getDataReady error: ");
    Serial.println(errorMessage);
  } else if (scd30DataReady != 0) {
    float co2 = 0.0, scd30Temp = 0.0, scd30Humidity = 0.0;
    unsigned long t0 = micros();
    scd30Error = scd30.readMeasurementData(co2, scd30Temp, scd30Humidity);
    unsigned long durUs = micros() - t0;
    // Serial.printf("[SCD30] readMeasurementData() took %lu us\n", durUs); // uncomment to re-measure

    if (scd30Error != 0) {
      errorToString(scd30Error, errorMessage, sizeof(errorMessage));
      Serial.print("[SCD30] read error: ");
      Serial.println(errorMessage);
    } else {
      aCO2.add(co2);
    }
  }

  // ==========================================================
  // RAIL VOLTAGE -- not sensor-rate-limited, tied to loop tick
  // ==========================================================
  if (now - lastRailSample >= RAIL_SAMPLE_INTERVAL_MS) {
    lastRailSample = now;
    uint32_t pinMilliVolts = analogReadMilliVolts(RAIL_ADC_PIN);
    aRailVoltage.add((pinMilliVolts / 1000.0f) * RAIL_DIVIDER_RATIO);
  }

  // ==========================================================
  // STATUS PRINT -- cosmetic only, every PRINT_INTERVAL_MS.
  // Shows the latest instantaneous sample plus how many samples
  // have gone into this window's average so far.
  // ==========================================================
  if (now - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = now;

    Serial.print("Temperature   : ");
    if (aTempF.everValid) { Serial.print(aTempF.lastValue); Serial.print(" F   ("); Serial.print(aTempF.count); Serial.println(" samples so far)"); }
    else Serial.println("--");

    Serial.print("Humidity      : ");
    if (aHumidity.everValid) { Serial.print(aHumidity.lastValue); Serial.print(" %   ("); Serial.print(aHumidity.count); Serial.println(" samples so far)"); }
    else Serial.println("--");

    Serial.print("Altitude      : ");
    if (aAltitudeFt.everValid) { Serial.print(aAltitudeFt.lastValue); Serial.print(" ft  ("); Serial.print(aAltitudeFt.count); Serial.println(" samples so far)"); }
    else Serial.println("--");

    Serial.print("CO2           : ");
    if (aCO2.everValid) { Serial.print(aCO2.lastValue); Serial.print(" ppm ("); Serial.print(aCO2.count); Serial.println(" samples so far)"); }
    else Serial.println("-- (waiting for first reading)");

    Serial.print("Particles     : ");
    if (aParticles.everValid) { Serial.print((uint32_t)aParticles.lastValue); Serial.print(" per 0.1L (>0.3um) ("); Serial.print(aParticles.count); Serial.println(" samples so far)"); }
    else Serial.println("--");

    Serial.print("Rail voltage  : ");
    if (aRailVoltage.everValid) { Serial.print(aRailVoltage.lastValue, 3); Serial.print(" V   ("); Serial.print(aRailVoltage.count); Serial.println(" samples so far)"); }
    else Serial.println("--");

    Serial.println();
  }

  // ==========================================================
  // THINGSPEAK UPLOAD -- once every 10 minutes, using averages
  // ==========================================================
  if (now - lastUpload >= UPLOAD_INTERVAL_MS) {

    if (WiFi.status() != WL_CONNECTED) {
      Serial.print(">> WiFi down, reconnecting");
      WiFi.disconnect();
      connectWiFi(15000);
      // Deliberately NOT touching lastUpload here: once WiFi comes
      // back we still want to upload the averages already collected
      // for this window, not silently wait another 10 minutes.
    }
    else if (!aTempF.hasSamplesThisWindow() && !aHumidity.hasSamplesThisWindow()
             && !aAltitudeFt.hasSamplesThisWindow() && !aCO2.hasSamplesThisWindow()
             && !aParticles.hasSamplesThisWindow() && !aRailVoltage.hasSamplesThisWindow()) {
      Serial.println(">> Upload skipped: no valid readings this window.");
      lastUpload = now;
    }
    else {
      lastUpload = now;

      String url = String(server) + "?api_key=" + API_write;
      appendField(url, 1, aTempF);
      appendField(url, 2, aHumidity);
      appendField(url, 3, aAltitudeFt);
      appendField(url, 4, aCO2);
      appendField(url, 5, aParticles, 0);
      appendField(url, 6, aRailVoltage, 3);

      Serial.println();
      Serial.print(">> Samples averaged this window -- T/H/Alt: ");
      Serial.print(aTempF.count);
      Serial.print(", CO2: ");
      Serial.print(aCO2.count);
      Serial.print(", Particles: ");
      Serial.print(aParticles.count);
      Serial.print(", Rail: ");
      Serial.println(aRailVoltage.count);

      Serial.print(">> GET ");
      Serial.println(url);

      HTTPClient http;
      http.begin(url);
      int httpCode = http.GET();

      if (httpCode == HTTP_CODE_OK) {
        String payload = http.getString();
        payload.trim();

        if (payload == "0") {
          Serial.println(">> REJECTED by ThingSpeak (body = 0)");
          Serial.println("   Check: write API key correct? <15s since last write?");
        } else {
          Serial.print(">> OK, entry #");
          Serial.println(payload);
          lastSuccessfulUpload = now;
        }
      } else if (httpCode > 0) {
        Serial.printf(">> HTTP %d\n", httpCode);
      } else {
        Serial.printf(">> Connection failed: %s\n", http.errorToString(httpCode).c_str());
      }

      http.end();

      // Start the next 10-minute averaging window with a clean slate.
      aTempF.reset();
      aHumidity.reset();
      aAltitudeFt.reset();
      aCO2.reset();
      aParticles.reset();
      aRailVoltage.reset();
    }
  }

  // ==========================================================
  // SOFTWARE WATCHDOG (unchanged logic, widened timeout -- see
  // WATCHDOG_TIMEOUT_MS comment above)
  // ==========================================================
  if (now - lastSuccessfulUpload > WATCHDOG_TIMEOUT_MS) {
    Serial.println();
    Serial.println("!! No successful upload in 30 minutes. Rebooting.");
    Serial.flush();
    delay(100);
    ESP.restart();
  }
}
