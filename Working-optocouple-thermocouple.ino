/*
  ============================================================
  UW BAJA DUAL RPM LOGGER + MAX6675 THERMOCOUPLE
  ============================================================

  RPM Sensor A:
    Signal wire  -> GPIO 27
    VCC / Power  -> Sensor supply voltage
    GND          -> ESP32 GND

  RPM Sensor B:
    Signal wire  -> GPIO 32
    VCC / Power  -> Sensor supply voltage
    GND          -> ESP32 GND

  MAX6675K Thermocouple Module:
    VCC  -> ESP32 3V3
    GND  -> ESP32 GND
    SCK  -> ESP32 GPIO 14
    CS   -> ESP32 GPIO 33
    SO   -> ESP32 GPIO 35

  K-Type Thermocouple:
    Probe + -> T+
    Probe - -> T-

  Important:
    - ESP32 GPIO pins are NOT 5V tolerant.
    - Use 3V3 for MAX6675 VCC.
    - All sensors and ESP32 must share common GND.
    - RPM code counts FALLING edges only.
    - pulsesPerRev = 2.0 means 2 counted falling edges = 1 revolution.
    - GPIO 35 is input-only, which is fine for MAX6675 SO.
    - CSV is saved to SD card.
    - A new CSV file is created every boot/reset.

  CSV columns:
    Time_ms, Sample, Window_ms,
    SensorA_Count, SensorA_RPM,
    SensorB_Count, SensorB_RPM,
    A_div_B_Ratio,
    Thermocouple_Temp_C
  ============================================================
*/

#include "driver/pcnt.h"
#include <FS.h>
#include <SD_MMC.h>
#include "max6675.h"

// ============================================================
// RPM SENSOR CONFIG
// ============================================================

const int SENSOR_A_PIN = 27;
const int SENSOR_B_PIN = 32;

// If each sensor gives 2 counted falling edges per 1 revolution, use 2.0.
// If it gives 1 counted falling edge per 1 revolution, use 1.0.
// If it gives 10 falling edges per 1 revolution, use 10.0.
const float SENSOR_A_PULSES_PER_REV = 2.0;
const float SENSOR_B_PULSES_PER_REV = 2.0;

// One sample per second
const unsigned long SAMPLE_INTERVAL_MS = 1000;

// ============================================================
// MAX6675 THERMOCOUPLE CONFIG
// ============================================================

const int MAX6675_SCK_PIN = 14;
const int MAX6675_CS_PIN  = 33;
const int MAX6675_SO_PIN  = 35;

MAX6675 thermocouple(
  MAX6675_SCK_PIN,
  MAX6675_CS_PIN,
  MAX6675_SO_PIN
);

// Optional calibration offset.
// Example: if it reads 2.0 C too high, set this to -2.0.
// Keep at 0.0 until you compare against a trusted thermometer.
const double THERMOCOUPLE_OFFSET_C = 0.0;

// ============================================================
// PCNT SETTINGS
// ============================================================

#define SENSOR_A_PCNT_UNIT       PCNT_UNIT_0
#define SENSOR_A_PCNT_CHANNEL    PCNT_CHANNEL_0

#define SENSOR_B_PCNT_UNIT       PCNT_UNIT_1
#define SENSOR_B_PCNT_CHANNEL    PCNT_CHANNEL_0

// 100 APB cycles is about 1.25 us on ESP32.
const uint16_t PCNT_FILTER_VALUE = 100;

// ============================================================
// SD CARD SETTINGS
// ============================================================

const bool SD_MMC_1_BIT_MODE = true;

// New file every boot.
// Example: /rpm_A3F91C2B.csv
String csvFilename = "";

const char* CSV_HEADER =
  "Time_ms,Sample,Window_ms,"
  "SensorA_Count,SensorA_RPM,"
  "SensorB_Count,SensorB_RPM,"
  "A_div_B_Ratio,"
  "Thermocouple_Temp_C";

unsigned long lastSampleMs = 0;
unsigned long sampleNumber = 0;
bool sdReady = false;

// ============================================================
// BOOT FILE NAME
// ============================================================

void generateNewCsvFilename() {
  uint32_t bootId = esp_random();

  char filenameBuffer[32];
  snprintf(filenameBuffer, sizeof(filenameBuffer), "/rpm_%08lX.csv", (unsigned long)bootId);

  csvFilename = String(filenameBuffer);

  Serial.print("New boot CSV file: ");
  Serial.println(csvFilename);
}

// ============================================================
// SD CARD
// ============================================================

bool setupSdCard() {
  Serial.println("Mounting SD card with SD_MMC...");

  if (!SD_MMC.begin("/sdcard", SD_MMC_1_BIT_MODE)) {
    Serial.println("SD_MMC mount failed.");
    Serial.println("If this happens, your board may need SPI SD instead of SD_MMC.");
    return false;
  }

  uint8_t cardType = SD_MMC.cardType();

  if (cardType == CARD_NONE) {
    Serial.println("No SD card detected.");
    return false;
  }

  Serial.print("SD card type: ");

  if (cardType == CARD_MMC) {
    Serial.println("MMC");
  } else if (cardType == CARD_SD) {
    Serial.println("SDSC");
  } else if (cardType == CARD_SDHC) {
    Serial.println("SDHC");
  } else {
    Serial.println("UNKNOWN");
  }

  uint64_t cardSizeMB = SD_MMC.cardSize() / (1024ULL * 1024ULL);

  Serial.print("SD card size: ");
  Serial.print(cardSizeMB);
  Serial.println(" MB");

  return true;
}

void createNewCsvFile() {
  if (!sdReady) {
    return;
  }

  File file = SD_MMC.open(csvFilename.c_str(), FILE_WRITE);

  if (!file) {
    Serial.println("Failed to create new CSV file.");
    return;
  }

  file.println(CSV_HEADER);
  file.close();

  Serial.print("CSV file created: ");
  Serial.println(csvFilename);
}

void appendCsvRow(
  unsigned long timeMs,
  unsigned long sampleNum,
  unsigned long windowMs,
  int16_t countA,
  float rpmA,
  int16_t countB,
  float rpmB,
  float ratio,
  double thermocoupleTempC
) {
  if (!sdReady) {
    Serial.println("SD not ready. Skipping CSV write.");
    return;
  }

  File file = SD_MMC.open(csvFilename.c_str(), FILE_APPEND);

  if (!file) {
    Serial.println("Failed to open CSV for append.");
    return;
  }

  file.print(timeMs);
  file.print(",");

  file.print(sampleNum);
  file.print(",");

  file.print(windowMs);
  file.print(",");

  file.print(countA);
  file.print(",");

  file.print(rpmA, 4);
  file.print(",");

  file.print(countB);
  file.print(",");

  file.print(rpmB, 4);
  file.print(",");

  if (rpmB > 0.01f) {
    file.print(ratio, 6);
  } else {
    file.print("N/A");
  }

  file.print(",");

  if (isnan(thermocoupleTempC)) {
    file.println("N/A");
  } else {
    file.println(thermocoupleTempC, 4);
  }

  file.close();
}

// ============================================================
// PCNT SETUP
// ============================================================

bool setupSinglePcnt(
  int sensorPin,
  pcnt_unit_t unit,
  pcnt_channel_t channel,
  const char* sensorName
) {
  pcnt_config_t pcnt_config = {};

  pcnt_config.pulse_gpio_num = sensorPin;
  pcnt_config.ctrl_gpio_num = PCNT_PIN_NOT_USED;
  pcnt_config.unit = unit;
  pcnt_config.channel = channel;

  // Count only falling edges.
  pcnt_config.pos_mode = PCNT_COUNT_DIS;
  pcnt_config.neg_mode = PCNT_COUNT_INC;

  pcnt_config.lctrl_mode = PCNT_MODE_KEEP;
  pcnt_config.hctrl_mode = PCNT_MODE_KEEP;

  pcnt_config.counter_h_lim = 32767;
  pcnt_config.counter_l_lim = -32768;

  esp_err_t err = pcnt_unit_config(&pcnt_config);

  if (err != ESP_OK) {
    Serial.print(sensorName);
    Serial.print(" PCNT config failed. Error code: ");
    Serial.println(err);
    return false;
  }

  pcnt_set_filter_value(unit, PCNT_FILTER_VALUE);
  pcnt_filter_enable(unit);

  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);

  Serial.print(sensorName);
  Serial.print(" PCNT configured on GPIO ");
  Serial.println(sensorPin);

  return true;
}

void setupPcnt() {
  setupSinglePcnt(
    SENSOR_A_PIN,
    SENSOR_A_PCNT_UNIT,
    SENSOR_A_PCNT_CHANNEL,
    "Sensor A"
  );

  setupSinglePcnt(
    SENSOR_B_PIN,
    SENSOR_B_PCNT_UNIT,
    SENSOR_B_PCNT_CHANNEL,
    "Sensor B"
  );
}

// ============================================================
// RPM CALCULATION
// ============================================================

int16_t readAndClearCounter(pcnt_unit_t unit) {
  int16_t count = 0;
  pcnt_get_counter_value(unit, &count);
  pcnt_counter_clear(unit);
  return count;
}

float calculateRpm(int16_t count, float pulsesPerRev, unsigned long windowMs) {
  float windowSeconds = windowMs / 1000.0f;
  float revolutions = count / pulsesPerRev;
  float revolutionsPerSecond = revolutions / windowSeconds;
  float rpm = revolutionsPerSecond * 60.0f;

  return rpm;
}

// ============================================================
// MAX6675 READ
// ============================================================

double readThermocoupleTempC() {
  double rawTempC = thermocouple.readCelsius();

  if (isnan(rawTempC)) {
    return NAN;
  }

  return rawTempC + THERMOCOUPLE_OFFSET_C;
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(SENSOR_A_PIN, INPUT);
  pinMode(SENSOR_B_PIN, INPUT);

  Serial.println();
  Serial.println("===== UW BAJA DUAL RPM + MAX6675 SD LOGGER =====");

  Serial.println();
  Serial.println("RPM pinout:");
  Serial.print("  Sensor A signal: GPIO ");
  Serial.println(SENSOR_A_PIN);
  Serial.print("  Sensor B signal: GPIO ");
  Serial.println(SENSOR_B_PIN);

  Serial.println();
  Serial.println("MAX6675 pinout:");
  Serial.print("  SCK: GPIO ");
  Serial.println(MAX6675_SCK_PIN);
  Serial.print("  CS:  GPIO ");
  Serial.println(MAX6675_CS_PIN);
  Serial.print("  SO:  GPIO ");
  Serial.println(MAX6675_SO_PIN);

  Serial.println();
  Serial.print("Sensor A pulses/rev: ");
  Serial.println(SENSOR_A_PULSES_PER_REV);

  Serial.print("Sensor B pulses/rev: ");
  Serial.println(SENSOR_B_PULSES_PER_REV);

  Serial.print("Sample interval: ");
  Serial.print(SAMPLE_INTERVAL_MS);
  Serial.println(" ms");

  Serial.println();

  generateNewCsvFilename();

  sdReady = setupSdCard();

  if (sdReady) {
    createNewCsvFile();
  } else {
    Serial.println("WARNING: SD logging disabled.");
  }

  Serial.println();

  setupPcnt();

  // MAX6675 needs a little startup time.
  delay(1000);

  lastSampleMs = millis();

  Serial.println();
  Serial.println("Logging started...");
  Serial.println("-------------------------------------");
}

// ============================================================
// LOOP
// ============================================================

void loop() {
  unsigned long now = millis();

  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    unsigned long windowMs = now - lastSampleMs;
    lastSampleMs = now;

    sampleNumber++;

    int16_t countA = readAndClearCounter(SENSOR_A_PCNT_UNIT);
    int16_t countB = readAndClearCounter(SENSOR_B_PCNT_UNIT);

    float rpmA = calculateRpm(countA, SENSOR_A_PULSES_PER_REV, windowMs);
    float rpmB = calculateRpm(countB, SENSOR_B_PULSES_PER_REV, windowMs);

    float ratio = 0.0f;

    if (rpmB > 0.01f) {
      ratio = rpmA / rpmB;
    }

    double thermocoupleTempC = readThermocoupleTempC();

    appendCsvRow(
      now,
      sampleNumber,
      windowMs,
      countA,
      rpmA,
      countB,
      rpmB,
      ratio,
      thermocoupleTempC
    );

    Serial.print("File: ");
    Serial.print(csvFilename);

    Serial.print(" | t=");
    Serial.print(now);
    Serial.print(" ms");

    Serial.print(" | Sample: ");
    Serial.print(sampleNumber);

    Serial.print(" | Window: ");
    Serial.print(windowMs);
    Serial.print(" ms");

    Serial.print(" | A Count: ");
    Serial.print(countA);
    Serial.print(" | A RPM: ");
    Serial.print(rpmA, 2);

    Serial.print(" || B Count: ");
    Serial.print(countB);
    Serial.print(" | B RPM: ");
    Serial.print(rpmB, 2);

    Serial.print(" || A/B: ");
    if (rpmB > 0.01f) {
      Serial.print(ratio, 3);
    } else {
      Serial.print("N/A");
    }

    Serial.print(" || Thermocouple: ");
    if (isnan(thermocoupleTempC)) {
      Serial.print("N/A");
    } else {
      Serial.print(thermocoupleTempC, 2);
      Serial.print(" C");
    }

    Serial.print(" || SD: ");
    Serial.println(sdReady ? "OK" : "NO");
  }
}
