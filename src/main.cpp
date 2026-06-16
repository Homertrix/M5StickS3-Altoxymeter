#include <Arduino.h>
#include <LittleFS.h>
#include <M5Unified.h>
#include <M5UnitUnified.h>
#include <M5UnitUnifiedENV.h>
#include <M5HAL.hpp>
#include <Wire.h>

#include "MAX30105.h"
#include "heartRate.h"
#include "spo2_algorithm.h"

namespace {

constexpr uint8_t ENVPRO_I2C_ADDR = 0x77;
constexpr uint8_t MAX30102_I2C_ADDR = 0x57;

constexpr int PORT_A_SDA_PIN = 9;
constexpr int PORT_A_SCL_PIN = 10;
constexpr int HAT_SDA_PIN = 8;
constexpr int HAT_SCL_PIN = 0;

constexpr uint32_t ENV_I2C_HZ = 400000;
constexpr uint32_t HEART_I2C_HZ = 400000;
constexpr uint16_t I2C_TIMEOUT_MS = 50;
constexpr uint32_t SAMPLE_INTERVAL_MS = 1000;
constexpr uint32_t PAUSE_DEBOUNCE_MS = 250;
constexpr size_t HEART_BUFFER_LEN = 100;
constexpr uint8_t HEART_RATE_AVG_LEN = 5;
constexpr uint8_t MIN_BEAT_AVG_COUNT = 3;
constexpr uint8_t FALLBACK_HR_AVG_LEN = 3;
constexpr uint8_t MAX_FIFO_SAMPLES_PER_LOOP = 32;
constexpr uint32_t FINGER_PRESENT_IR = 50000;
constexpr int32_t MIN_VALID_BPM = 30;
constexpr int32_t MAX_VALID_BPM = 180;
constexpr float SEA_LEVEL_HPA = 1013.25f;
constexpr float METERS_TO_FEET = 3.28084f;

constexpr const char* CSV_PATH = "/env_heart_log.csv";

MAX30105 heartSensor;
int heartSdaPin = -1;
int heartSclPin = -1;

m5::unit::UnitUnified units;
m5::unit::UnitENVPro envPro;

uint32_t irBuffer[HEART_BUFFER_LEN];
uint32_t redBuffer[HEART_BUFFER_LEN];
size_t heartSampleCount = 0;
size_t heartSampleIndex = 0;
uint8_t beatRates[HEART_RATE_AVG_LEN] = {};
uint8_t beatRateSpot = 0;
uint8_t beatRateCount = 0;
uint32_t lastBeatMs = 0;
int32_t fallbackHeartRates[FALLBACK_HR_AVG_LEN] = {};
uint8_t fallbackHeartRateSpot = 0;
uint8_t fallbackHeartRateCount = 0;

int32_t latestHeartRate = -1;
int32_t latestSpO2 = -1;
int8_t latestHeartRateValid = 0;
int8_t latestSpO2Valid = 0;

float latestAltitudeFt = NAN;
float latestPressureHpa = NAN;
float latestTemperatureC = NAN;
float latestHumidityPct = NAN;
float latestGasOhms = NAN;

uint32_t lastLogMs = 0;
uint32_t lastDisplayMs = 0;
bool csvReady = false;
bool loggingPaused = true;
bool btnAWasDown = false;
uint32_t lastPauseToggleMs = 0;

void showStatus(const char* line1, const char* line2 = nullptr, uint16_t color = TFT_WHITE) {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextColor(color, TFT_BLACK);
  M5.Display.setCursor(4, 8);
  M5.Display.setTextSize(1);
  M5.Display.println(line1);
  if (line2 != nullptr) {
    M5.Display.println(line2);
  }
}

bool i2cAddressResponds(TwoWire& bus, uint8_t address) {
  bus.beginTransmission(address);
  return bus.endTransmission() == 0;
}

[[noreturn]] void haltWithError(const char* message) {
  Serial.println(message);
  showStatus("Init failed", message, TFT_RED);
  while (true) {
    M5.update();
    delay(1000);
  }
}

float normalizePressureHpa(float pressure) {
  if (!isfinite(pressure) || pressure <= 0.0f) {
    return NAN;
  }
  return pressure > 2000.0f ? pressure / 100.0f : pressure;
}

float pressureToAltitudeMeters(float pressureHpa) {
  if (!isfinite(pressureHpa) || pressureHpa <= 0.0f) {
    return NAN;
  }
  return 44330.0f * (1.0f - powf(pressureHpa / SEA_LEVEL_HPA, 0.1903f));
}

bool isPlausibleHeartRate(int32_t bpm) {
  return bpm >= MIN_VALID_BPM && bpm <= MAX_VALID_BPM;
}

void resetFallbackHeartRate() {
  memset(fallbackHeartRates, 0, sizeof(fallbackHeartRates));
  fallbackHeartRateSpot = 0;
  fallbackHeartRateCount = 0;
}

void resetBeatAverage() {
  memset(beatRates, 0, sizeof(beatRates));
  beatRateSpot = 0;
  beatRateCount = 0;
  lastBeatMs = 0;
  latestHeartRate = -1;
  latestHeartRateValid = 0;
  resetFallbackHeartRate();
}

bool acceptFallbackHeartRate(int32_t heartRate) {
  if (!isPlausibleHeartRate(heartRate)) {
    return false;
  }

  fallbackHeartRates[fallbackHeartRateSpot++] = heartRate;
  fallbackHeartRateSpot %= FALLBACK_HR_AVG_LEN;
  if (fallbackHeartRateCount < FALLBACK_HR_AVG_LEN) {
    ++fallbackHeartRateCount;
  }

  if (fallbackHeartRateCount < 2) {
    return false;
  }

  int32_t minRate = fallbackHeartRates[0];
  int32_t maxRate = fallbackHeartRates[0];
  int32_t sum = 0;
  for (uint8_t i = 0; i < fallbackHeartRateCount; ++i) {
    minRate = min(minRate, fallbackHeartRates[i]);
    maxRate = max(maxRate, fallbackHeartRates[i]);
    sum += fallbackHeartRates[i];
  }

  if (maxRate - minRate > 18) {
    return false;
  }

  latestHeartRate = sum / fallbackHeartRateCount;
  latestHeartRateValid = 1;
  return true;
}

bool initStorage() {
  if (LittleFS.begin(false)) {
    return true;
  }

  Serial.println("LittleFS mount failed; formatting LittleFS partition.");
  LittleFS.end();
  if (!LittleFS.format()) {
    Serial.println("LittleFS format failed.");
    return false;
  }
  LittleFS.end();

  if (!LittleFS.begin(false)) {
    Serial.println("LittleFS mount failed after format.");
    return false;
  }
  return true;
}

bool ensureCsvFile() {
  File file = LittleFS.open(CSV_PATH, FILE_APPEND, true);
  if (!file) {
    Serial.println("CSV open/create failed.");
    return false;
  }

  if (file.size() == 0) {
    file.println("millis,heart_rate_bpm,heart_rate_valid,spo2_percent,spo2_valid,altitude_ft,pressure_hpa,temperature_c,humidity_percent,gas_ohms,ir,red");
  }
  file.close();
  return true;
}

void appendCsvRow(uint32_t ir, uint32_t red) {
  if (!csvReady) {
    return;
  }

  File file = LittleFS.open(CSV_PATH, FILE_APPEND, true);
  if (!file) {
    Serial.println("CSV append failed");
    csvReady = false;
    return;
  }

  file.printf("%lu,%ld,%d,%ld,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%lu,%lu\n",
              millis(),
              static_cast<long>(latestHeartRate),
              latestHeartRateValid,
              static_cast<long>(latestSpO2),
              latestSpO2Valid,
              latestAltitudeFt,
              latestPressureHpa,
              latestTemperatureC,
              latestHumidityPct,
              latestGasOhms,
              static_cast<unsigned long>(ir),
              static_cast<unsigned long>(red));
  file.close();
}

void dumpCsvToSerial() {
  File file = LittleFS.open(CSV_PATH, FILE_READ);
  if (!file) {
    Serial.println("No CSV file found.");
    return;
  }

  Serial.println();
  Serial.println("--- BEGIN CSV ---");
  while (file.available()) {
    Serial.write(file.read());
  }
  Serial.println("--- END CSV ---");
  file.close();
}

void eraseCsv() {
  LittleFS.remove(CSV_PATH);
  csvReady = ensureCsvFile();
  Serial.println(csvReady ? "CSV erased and header recreated." : "CSV erase succeeded, but header recreation failed.");
}

void drawHeartIcon(int16_t x, int16_t y, uint16_t color) {
  M5.Display.fillCircle(x + 7, y + 7, 7, color);
  M5.Display.fillCircle(x + 19, y + 7, 7, color);
  M5.Display.fillTriangle(x, y + 10, x + 26, y + 10, x + 13, y + 27, color);
}

void drawDropIcon(int16_t x, int16_t y, uint16_t color) {
  M5.Display.fillCircle(x + 13, y + 15, 10, color);
  M5.Display.fillTriangle(x + 13, y, x + 3, y + 15, x + 23, y + 15, color);
}

void drawMountainIcon(int16_t x, int16_t y, uint16_t color) {
  M5.Display.fillTriangle(x, y + 26, x + 11, y + 8, x + 23, y + 26, color);
  M5.Display.fillTriangle(x + 12, y + 26, x + 24, y + 2, x + 36, y + 26, color);
  M5.Display.drawLine(x + 20, y + 10, x + 24, y + 15, TFT_WHITE);
  M5.Display.drawLine(x + 24, y + 15, x + 28, y + 10, TFT_WHITE);
}

void drawPauseIcon(int16_t x, int16_t y, uint16_t color) {
  M5.Display.fillRoundRect(x, y, 8, 24, 2, color);
  M5.Display.fillRoundRect(x + 14, y, 8, 24, 2, color);
}

void drawLogIcon(int16_t x, int16_t y, uint16_t color) {
  M5.Display.fillCircle(x + 12, y + 12, 12, color);
  M5.Display.fillTriangle(x + 9, y + 6, x + 9, y + 18, x + 18, y + 12, TFT_BLACK);
}

void drawMetricRow(int16_t y, const char* label, const char* value, uint16_t color, void (*drawIcon)(int16_t, int16_t, uint16_t), uint8_t valueSize) {
  drawIcon(6, y + 4, color);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(48, y + 1);
  M5.Display.print(label);
  M5.Display.setTextColor(color, TFT_BLACK);
  M5.Display.setTextSize(valueSize);
  M5.Display.setCursor(48, y + 13);
  M5.Display.print(value);
}

bool initEnvPro() {
  const int sda = PORT_A_SDA_PIN;
  const int scl = PORT_A_SCL_PIN;

  if (sda < 0 || scl < 0) {
    Serial.println("Port A pins not available for this board.");
    return false;
  }

  m5::hal::bus::I2CBusConfig i2cConfig;
  i2cConfig.pin_sda = m5::hal::gpio::getPin(sda);
  i2cConfig.pin_scl = m5::hal::gpio::getPin(scl);
  auto envBus = m5::hal::bus::i2c::getBus(i2cConfig);

  if (!envBus.has_value()) {
    Serial.printf("Could not create ENV Pro I2C bus on Port A SDA=%d SCL=%d.\n", sda, scl);
    return false;
  }

  if (!(units.add(envPro, envBus.value()) && units.begin())) {
    Serial.println("M5UnitUnified failed to initialize ENV Pro.");
    return false;
  }

  Serial.printf("ENV Pro initialized on Port A SDA=%d SCL=%d.\n", sda, scl);
  return true;
}

bool initHeartHat() {
  Wire.end();
  if (!Wire.begin(HAT_SDA_PIN, HAT_SCL_PIN, HEART_I2C_HZ)) {
    Serial.printf("Arduino Wire failed to begin Top HAT I2C SDA=%d SCL=%d.\n", HAT_SDA_PIN, HAT_SCL_PIN);
    return false;
  }
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  delay(100);

  Serial.printf("Checking Top HAT MAX30102 at 0x%02X SDA=%d SCL=%d... ",
                MAX30102_I2C_ADDR,
                HAT_SDA_PIN,
                HAT_SCL_PIN);

  if (!i2cAddressResponds(Wire, MAX30102_I2C_ADDR)) {
    Serial.println("not found");
    return false;
  }

  Serial.println("found");

  if (!heartSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 responded on Top HAT, but SparkFun MAX3010x initialization failed.");
    return false;
  }
  heartSdaPin = HAT_SDA_PIN;
  heartSclPin = HAT_SCL_PIN;

  heartSensor.setup(0x1F, 4, 2, 100, 411, 4096);
  heartSensor.setPulseAmplitudeRed(0x1F);
  heartSensor.setPulseAmplitudeIR(0x1F);
  heartSensor.clearFIFO();

  Serial.printf("Heart Rate HAT initialized on SDA=%d SCL=%d.\n", heartSdaPin, heartSclPin);
  return true;
}

void updateEnvReading() {
  units.update();
  if (!envPro.updated()) {
    return;
  }

  latestPressureHpa = normalizePressureHpa(envPro.pressure());
  latestTemperatureC = envPro.temperature();
  latestHumidityPct = envPro.humidity();
  latestGasOhms = envPro.gas();
  latestAltitudeFt = pressureToAltitudeMeters(latestPressureHpa) * METERS_TO_FEET;
}

void processHeartSample(uint32_t ir, uint32_t red) {
  redBuffer[heartSampleIndex] = red;
  irBuffer[heartSampleIndex] = ir;
  heartSampleIndex = (heartSampleIndex + 1) % HEART_BUFFER_LEN;
  if (heartSampleCount < HEART_BUFFER_LEN) {
    ++heartSampleCount;
  }

  if (ir < FINGER_PRESENT_IR) {
    latestSpO2 = -1;
    latestSpO2Valid = 0;
    resetBeatAverage();
    return;
  }

  if (checkForBeat(ir)) {
    const uint32_t now = millis();
    if (lastBeatMs != 0) {
      const uint32_t deltaMs = now - lastBeatMs;
      const float bpm = 60.0f / (static_cast<float>(deltaMs) / 1000.0f);

      if (isPlausibleHeartRate(static_cast<int32_t>(bpm + 0.5f))) {
        beatRates[beatRateSpot++] = static_cast<uint8_t>(bpm + 0.5f);
        beatRateSpot %= HEART_RATE_AVG_LEN;
        if (beatRateCount < HEART_RATE_AVG_LEN) {
          ++beatRateCount;
        }

        uint16_t sum = 0;
        for (uint8_t i = 0; i < beatRateCount; ++i) {
          sum += beatRates[i];
        }
        latestHeartRate = sum / beatRateCount;
        latestHeartRateValid = beatRateCount >= MIN_BEAT_AVG_COUNT ? 1 : 0;
      }
    }
    lastBeatMs = now;
  }

  if (heartSampleCount == HEART_BUFFER_LEN && heartSampleIndex == 0) {
    int32_t spo2 = 0;
    int8_t spo2Valid = 0;
    int32_t heartRate = 0;
    int8_t heartRateValid = 0;

    maxim_heart_rate_and_oxygen_saturation(irBuffer,
                                           HEART_BUFFER_LEN,
                                           redBuffer,
                                           &spo2,
                                           &spo2Valid,
                                           &heartRate,
                                           &heartRateValid);

    latestSpO2 = spo2Valid ? spo2 : -1;
    latestSpO2Valid = spo2Valid;

    if (!latestHeartRateValid && heartRateValid && spo2Valid) {
      acceptFallbackHeartRate(heartRate);
    }
  }
}

bool updateHeartReading(uint32_t& irOut, uint32_t& redOut) {
  heartSensor.check();
  if (!heartSensor.available()) {
    return false;
  }

  uint8_t processed = 0;
  while (heartSensor.available() && processed < MAX_FIFO_SAMPLES_PER_LOOP) {
    redOut = heartSensor.getRed();
    irOut = heartSensor.getIR();
    heartSensor.nextSample();
    processHeartSample(irOut, redOut);
    ++processed;
  }

  return true;
}

void handleSerialCommands() {
  while (Serial.available()) {
    const char command = static_cast<char>(Serial.read());
    if (command == 'd' || command == 'D') {
      dumpCsvToSerial();
    } else if (command == 'e' || command == 'E') {
      eraseCsv();
    }
  }
}

void updateDisplay(uint32_t ir) {
  char bpmText[12];
  char spo2Text[12];
  char altitudeText[16];
  char irText[32];

  if (latestHeartRateValid) {
    snprintf(bpmText, sizeof(bpmText), "%ld", static_cast<long>(latestHeartRate));
  } else {
    snprintf(bpmText, sizeof(bpmText), "--");
  }

  if (latestSpO2Valid) {
    snprintf(spo2Text, sizeof(spo2Text), "%ld%%", static_cast<long>(latestSpO2));
  } else {
    snprintf(spo2Text, sizeof(spo2Text), "--");
  }

  if (isfinite(latestAltitudeFt)) {
    snprintf(altitudeText, sizeof(altitudeText), "%.0f ft", latestAltitudeFt);
  } else {
    snprintf(altitudeText, sizeof(altitudeText), "-- ft");
  }

  snprintf(irText,
           sizeof(irText),
           "IR %lu%s",
           static_cast<unsigned long>(ir),
           ir >= FINGER_PRESENT_IR ? "" : " no finger");

  M5.Display.fillScreen(TFT_BLACK);

  const uint16_t statusColor = loggingPaused ? TFT_YELLOW : (csvReady ? TFT_GREEN : TFT_RED);
  if (loggingPaused) {
    drawPauseIcon(6, 4, statusColor);
  } else {
    drawLogIcon(6, 4, statusColor);
  }
  M5.Display.setTextSize(2);
  M5.Display.setTextColor(statusColor, TFT_BLACK);
  M5.Display.setCursor(38, 8);
  M5.Display.print(loggingPaused ? "PAUSED" : (csvReady ? "LOG" : "ERR"));

  drawMetricRow(32, "BPM", bpmText, TFT_RED, drawHeartIcon, 2);
  drawMetricRow(67, "SpO2", spo2Text, TFT_CYAN, drawDropIcon, 2);
  drawMetricRow(101, "ALT", altitudeText, TFT_ORANGE, drawMountainIcon, 2);

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.setCursor(142, 8);
  M5.Display.print(irText);
}

void handlePauseButton() {
  const bool btnADown = M5.BtnA.isPressed();
  const uint32_t now = millis();

  if (btnADown && !btnAWasDown && now - lastPauseToggleMs >= PAUSE_DEBOUNCE_MS) {
    loggingPaused = !loggingPaused;
    lastPauseToggleMs = now;
    Serial.println(loggingPaused ? "CSV logging paused." : "CSV logging resumed.");
    showStatus(loggingPaused ? "Logging paused" : "Logging resumed",
               loggingPaused ? "Press BtnA to resume" : "Press BtnA to pause",
               loggingPaused ? TFT_YELLOW : TFT_GREEN);
  }
  btnAWasDown = btnADown;
}

}  // namespace

void setup() {
  auto cfg = M5.config();
  cfg.serial_baudrate = 115200;
  cfg.fallback_board = m5::board_t::board_M5StickS3;
  cfg.external_display_value = 0;
  M5.begin(cfg);
  M5.Power.setExtOutput(true);
  delay(1000);

  M5.Display.setRotation(1);
  M5.Display.setBrightness(160);
  M5.Display.setTextSize(1);
  showStatus("Booting...", "Display initialized", TFT_CYAN);
  delay(250);
  showStatus("Starting sensors...");

  Serial.println();
  Serial.println("M5StickS3 ENV Pro + Heart HAT CSV logger");
  Serial.printf("Detected board id: %d\n", static_cast<int>(M5.getBoard()));
  Serial.printf("Display board id: %d, size: %dx%d\n",
                static_cast<int>(M5.Display.getBoard()),
                M5.Display.width(),
                M5.Display.height());
  Serial.println("Button A pauses/resumes CSV logging.");
  Serial.println("Serial commands: d = dump CSV, e = erase CSV");

  if (!initEnvPro()) {
    haltWithError("ENV Pro missing or init failed.");
  }

  if (!initHeartHat()) {
    haltWithError("Heart HAT missing or init failed.");
  }

  if (!initStorage()) {
    haltWithError("LittleFS mount failed.");
  }

  csvReady = ensureCsvFile();
  if (!csvReady) {
    haltWithError("CSV file creation failed.");
  }

  showStatus("Sensors ready", "Paused - press BtnA", TFT_YELLOW);
  lastDisplayMs = millis();
}

void loop() {
  M5.update();
  handlePauseButton();
  handleSerialCommands();
  updateEnvReading();

  uint32_t ir = 0;
  uint32_t red = 0;
  const bool gotHeartSample = updateHeartReading(ir, red);
  const uint32_t now = millis();

  if (gotHeartSample && now - lastLogMs >= SAMPLE_INTERVAL_MS) {
    if (!loggingPaused) {
      appendCsvRow(ir, red);
    }
    updateDisplay(ir);
    lastDisplayMs = now;
    lastLogMs = now;

    Serial.printf("%s %lu: BPM=%ld SpO2=%ld Alt=%.2f ft IR=%lu\n",
                  loggingPaused ? "PAUSED" : "CSV",
                  static_cast<unsigned long>(lastLogMs),
                  static_cast<long>(latestHeartRate),
                  static_cast<long>(latestSpO2),
                  latestAltitudeFt,
                  static_cast<unsigned long>(ir));
  } else if (now - lastDisplayMs >= SAMPLE_INTERVAL_MS) {
    updateDisplay(ir);
    lastDisplayMs = now;
  }
}
