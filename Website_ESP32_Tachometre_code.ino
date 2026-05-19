#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>

// ==================== CONFIG ====================

const int SENSOR_27_PIN = 27;
const int SENSOR_32_PIN = 32;

const char* WIFI_SSID = "This train has Wi-Fi";
const char* WIFI_PASS = "MuhammadWifi";

// If no matching edge is seen for this long, declare shaft stopped.
const unsigned long STOPPED_TIMEOUT_US = 2000000UL;  // 2 seconds

// Ignore edges that are too close together.
// Helps reject optical flicker/noise.
const unsigned long MIN_EDGE_SPACING_US = 500;       // 0.5 ms

const char* CSV_27_FILENAME = "/shaft_rpm_log_sensor27.csv";
const char* CSV_32_FILENAME = "/shaft_rpm_log_sensor32.csv";

const int DEFAULT_SENSOR32_TEETH = 10;
const int MOVING_AVG_SIZE = 30;

// Signal-health warning threshold for GPIO 32.
// If a new tooth period is more than 2x or less than 1/2 of the previous tooth period,
// the dashboard warns that the tooth timing is unstable.
const float SENSOR32_PERIOD_JUMP_WARNING_RATIO = 2.0f;

// ==================== NTP TIME CONFIG ====================

const char* NTP_SERVER = "pool.ntp.org";

// UTC only.
const char* TZ_INFO = "UTC0";

// ==================== GLOBALS ====================

WebServer server(80);
Preferences prefs;

const int HISTORY_SIZE = 16;

enum SensorMode {
  MODE_SINGLE_TAPE_FULL_REV,
  MODE_TOOTHED_WHEEL_RISE_ONLY
};

struct RevEvent {
  String eventType;          // Sensor 27: RISE_TO_RISE or FALL_TO_FALL. Sensor 32: RISE_TO_RISE_TOOTH
  unsigned long startUs;
  unsigned long endUs;
  unsigned long periodUs;
  uint64_t midEpochUs;
  String midUtcTime;

  float rawRPM;              // Instant RPM from this event.
  float displayRPM;          // Sensor 27: raw RPM. Sensor 32: moving-average RPM.
  int numberOfTeeth;         // Sensor 27: 0. Sensor 32: current tooth count.
};

struct SensorData {
  int pin;
  String name;
  const char* csvFilename;
  SensorMode mode;

  int lastState;

  bool haveLastRise;
  bool haveLastFall;

  unsigned long lastRiseUs;
  unsigned long lastFallUs;
  unsigned long lastAnyEdgeUs;

  float currentRPM;
  float currentRawRPM;
  String currentStateStr;

  bool signalWarningActive;
  String signalWarningMessage;

  bool havePreviousToothPeriod;
  unsigned long previousToothPeriodUs;

  unsigned long totalRisingEvents;
  unsigned long totalFallingEvents;

  int numberOfTeeth;

  float rpmAvgBuffer[MOVING_AVG_SIZE];
  int rpmAvgHead;
  int rpmAvgCount;
  float rpmAvgSum;

  RevEvent history[HISTORY_SIZE];
  int historyHead;
  int historyCount;
};

SensorData sensor27 = {
  SENSOR_27_PIN,
  "Sensor 27",
  CSV_27_FILENAME,
  MODE_SINGLE_TAPE_FULL_REV,
  -1,
  false,
  false,
  0,
  0,
  0,
  0.0,
  0.0,
  "UNKNOWN",
  false,
  "OK",
  false,
  0,
  0,
  0,
  0,
  {},
  0,
  0,
  0.0,
  {},
  0,
  0
};

SensorData sensor32 = {
  SENSOR_32_PIN,
  "Sensor 32",
  CSV_32_FILENAME,
  MODE_TOOTHED_WHEEL_RISE_ONLY,
  -1,
  false,
  false,
  0,
  0,
  0,
  0.0,
  0.0,
  "UNKNOWN",
  false,
  "OK",
  false,
  0,
  0,
  0,
  DEFAULT_SENSOR32_TEETH,
  {},
  0,
  0,
  0.0,
  {},
  0,
  0
};

// ==================== TIME FUNCTIONS ====================

uint64_t getCurrentEpochUs() {
  struct timeval tv;
  gettimeofday(&tv, nullptr);

  // If NTP has not synced yet, the ESP32 time will usually be near 1970.
  if (tv.tv_sec < 1700000000) {
    return 0;
  }

  return ((uint64_t)tv.tv_sec * 1000000ULL) + (uint64_t)tv.tv_usec;
}

String epochUsToUtcSecondString(uint64_t epochUs) {
  if (epochUs == 0) {
    return "TIME_NOT_SYNCED";
  }

  time_t seconds = epochUs / 1000000ULL;

  struct tm timeinfo;
  gmtime_r(&seconds, &timeinfo);

  char buffer[32];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);

  return String(buffer);
}

String getCurrentUtcSecondString() {
  return epochUsToUtcSecondString(getCurrentEpochUs());
}

void setupTime() {
  configTzTime(TZ_INFO, NTP_SERVER);

  Serial.print("Syncing UTC time with NTP");

  struct tm timeinfo;
  int attempts = 0;

  while (!getLocalTime(&timeinfo) && attempts < 20) {
    Serial.print(".");
    delay(500);
    attempts++;
  }

  Serial.println();

  if (attempts < 20) {
    Serial.print("UTC time synced: ");
    Serial.println(getCurrentUtcSecondString());
  } else {
    Serial.println("NTP sync failed. Time will show as TIME_NOT_SYNCED.");
  }
}

// ==================== MOVING AVERAGE FUNCTIONS ====================

void resetMovingAverage(SensorData& sensor) {
  sensor.rpmAvgHead = 0;
  sensor.rpmAvgCount = 0;
  sensor.rpmAvgSum = 0.0f;

  for (int i = 0; i < MOVING_AVG_SIZE; i++) {
    sensor.rpmAvgBuffer[i] = 0.0f;
  }
}

void resetSensor32AverageAndWarning() {
  resetMovingAverage(sensor32);
  sensor32.currentRPM = 0.0f;
  sensor32.signalWarningActive = false;
  sensor32.signalWarningMessage = "OK";
  sensor32.havePreviousToothPeriod = false;
  sensor32.previousToothPeriodUs = 0;
}

float addToMovingAverage(SensorData& sensor, float newRPM) {
  if (sensor.rpmAvgCount < MOVING_AVG_SIZE) {
    sensor.rpmAvgBuffer[sensor.rpmAvgHead] = newRPM;
    sensor.rpmAvgSum += newRPM;
    sensor.rpmAvgHead = (sensor.rpmAvgHead + 1) % MOVING_AVG_SIZE;
    sensor.rpmAvgCount++;
  } else {
    sensor.rpmAvgSum -= sensor.rpmAvgBuffer[sensor.rpmAvgHead];
    sensor.rpmAvgBuffer[sensor.rpmAvgHead] = newRPM;
    sensor.rpmAvgSum += newRPM;
    sensor.rpmAvgHead = (sensor.rpmAvgHead + 1) % MOVING_AVG_SIZE;
  }

  if (sensor.rpmAvgCount == 0) {
    return 0.0f;
  }

  return sensor.rpmAvgSum / sensor.rpmAvgCount;
}

// ==================== CSV FUNCTIONS ====================

String desiredCsvHeader(SensorData& sensor) {
  if (sensor.mode == MODE_TOOTHED_WHEEL_RISE_ONLY) {
    return "Mid UTC Time,Sensor,GPIO Pin,Mode,Event Type,Number of Teeth,Tooth Period (us),Current RPM,Moving Average RPM";
  }

  return "Mid UTC Time,Sensor,GPIO Pin,Event Type,Period (us),RPM";
}

void ensureCsvHeader(SensorData& sensor) {
  String header = desiredCsvHeader(sensor);

  bool needsNewFile = false;

  if (!LittleFS.exists(sensor.csvFilename)) {
    needsNewFile = true;
  } else {
    File existing = LittleFS.open(sensor.csvFilename, FILE_READ);
    if (!existing) {
      needsNewFile = true;
    } else {
      String firstLine = existing.readStringUntil('\n');
      firstLine.trim();
      existing.close();

      // If the file exists from an older version with different columns,
      // recreate it so the downloaded CSV matches this code.
      if (firstLine != header) {
        needsNewFile = true;
      }
    }
  }

  if (needsNewFile) {
    File file = LittleFS.open(sensor.csvFilename, FILE_WRITE);

    if (!file) {
      Serial.print("Failed to create CSV file for ");
      Serial.println(sensor.name);
      return;
    }

    file.println(header);
    file.close();

    Serial.print("CSV file created/reset for ");
    Serial.println(sensor.name);
  }
}

void appendEventToCsv(SensorData& sensor, const RevEvent& ev) {
  File file = LittleFS.open(sensor.csvFilename, FILE_APPEND);

  if (!file) {
    Serial.print("Failed to open CSV file for appending: ");
    Serial.println(sensor.name);
    return;
  }

  if (sensor.mode == MODE_TOOTHED_WHEEL_RISE_ONLY) {
    file.print(ev.midUtcTime);
    file.print(",");

    file.print(sensor.name);
    file.print(",");

    file.print(sensor.pin);
    file.print(",");

    file.print("TOOTHED_WHEEL");
    file.print(",");

    file.print(ev.eventType);
    file.print(",");

    file.print(ev.numberOfTeeth);
    file.print(",");

    file.print(ev.periodUs);
    file.print(",");

    // Current RPM from this exact tooth-to-tooth measurement.
    file.print(ev.rawRPM, 4);
    file.print(",");

    // Moving average RPM from the last 30 measurements.
    file.println(ev.displayRPM, 4);

  } else {
    file.print(ev.midUtcTime);
    file.print(",");

    file.print(sensor.name);
    file.print(",");

    file.print(sensor.pin);
    file.print(",");

    file.print(ev.eventType);
    file.print(",");

    file.print(ev.periodUs);
    file.print(",");

    file.println(ev.displayRPM, 4);
  }

  file.close();
}

// ==================== EVENT PROCESSING ====================

void addEvent(SensorData& sensor, const RevEvent& ev) {
  sensor.history[sensor.historyHead] = ev;
  sensor.historyHead = (sensor.historyHead + 1) % HISTORY_SIZE;

  if (sensor.historyCount < HISTORY_SIZE) {
    sensor.historyCount++;
  }
}

void processSensor27FullRevEvent(
  SensorData& sensor,
  String eventType,
  unsigned long previousEdgeUs,
  unsigned long currentEdgeUs
) {
  unsigned long periodUs = currentEdgeUs - previousEdgeUs;

  if (periodUs < MIN_EDGE_SPACING_US) {
    return;
  }

  float rpm = 60000000.0f / periodUs;

  uint64_t nowEpochUs = getCurrentEpochUs();
  uint64_t midEpochUs = 0;

  if (nowEpochUs != 0) {
    midEpochUs = nowEpochUs - ((uint64_t)periodUs / 2ULL);
  }

  RevEvent ev;
  ev.eventType = eventType;
  ev.startUs = previousEdgeUs;
  ev.endUs = currentEdgeUs;
  ev.periodUs = periodUs;
  ev.midEpochUs = midEpochUs;
  ev.midUtcTime = epochUsToUtcSecondString(midEpochUs);
  ev.rawRPM = rpm;
  ev.displayRPM = rpm;
  ev.numberOfTeeth = 0;

  addEvent(sensor, ev);
  appendEventToCsv(sensor, ev);

  sensor.currentRPM = rpm;

  if (eventType == "RISE_TO_RISE") {
    sensor.totalRisingEvents++;
  } else if (eventType == "FALL_TO_FALL") {
    sensor.totalFallingEvents++;
  }

  Serial.print(ev.midUtcTime);
  Serial.print(" UTC | ");
  Serial.print(sensor.name);
  Serial.print(" GPIO ");
  Serial.print(sensor.pin);
  Serial.print(" | ");
  Serial.print(ev.eventType);
  Serial.print(" | period=");
  Serial.print(ev.periodUs);
  Serial.print(" us | RPM=");
  Serial.println(ev.displayRPM, 4);
}

void processSensor32ToothRiseEvent(
  SensorData& sensor,
  unsigned long previousRiseUs,
  unsigned long currentRiseUs
) {
  unsigned long periodUs = currentRiseUs - previousRiseUs;

  if (periodUs < MIN_EDGE_SPACING_US) {
    return;
  }

  if (sensor.numberOfTeeth < 1) {
    sensor.numberOfTeeth = DEFAULT_SENSOR32_TEETH;
  }

  // Signal-health check:
  // If the tooth-to-tooth period suddenly changes by more than 2x,
  // show a warning on the dashboard. The reading is still used because
  // real shaft speed can change quickly during testing.
  if (sensor.havePreviousToothPeriod) {
    unsigned long previous = sensor.previousToothPeriodUs;

    if ((float)periodUs > ((float)previous * SENSOR32_PERIOD_JUMP_WARNING_RATIO) ||
        (float)periodUs < ((float)previous / SENSOR32_PERIOD_JUMP_WARNING_RATIO)) {
      sensor.signalWarningActive = true;
      sensor.signalWarningMessage = "Unstable tooth timing";
    } else {
      sensor.signalWarningActive = false;
      sensor.signalWarningMessage = "OK";
    }
  } else {
    sensor.signalWarningActive = false;
    sensor.signalWarningMessage = "OK";
  }

  sensor.previousToothPeriodUs = periodUs;
  sensor.havePreviousToothPeriod = true;

  // One rising-edge interval is one tooth interval.
  // A full revolution contains numberOfTeeth tooth intervals.
  float rawRPM = 60000000.0f / ((float)periodUs * (float)sensor.numberOfTeeth);
  float avgRPM = addToMovingAverage(sensor, rawRPM);
  sensor.currentRawRPM = rawRPM;

  uint64_t nowEpochUs = getCurrentEpochUs();
  uint64_t midEpochUs = 0;

  if (nowEpochUs != 0) {
    midEpochUs = nowEpochUs - ((uint64_t)periodUs / 2ULL);
  }

  RevEvent ev;
  ev.eventType = "RISE_TO_RISE_TOOTH";
  ev.startUs = previousRiseUs;
  ev.endUs = currentRiseUs;
  ev.periodUs = periodUs;
  ev.midEpochUs = midEpochUs;
  ev.midUtcTime = epochUsToUtcSecondString(midEpochUs);
  ev.rawRPM = rawRPM;
  ev.displayRPM = avgRPM;
  ev.numberOfTeeth = sensor.numberOfTeeth;

  addEvent(sensor, ev);
  appendEventToCsv(sensor, ev);

  sensor.currentRPM = avgRPM;
  sensor.totalRisingEvents++;

  Serial.print(ev.midUtcTime);
  Serial.print(" UTC | ");
  Serial.print(sensor.name);
  Serial.print(" GPIO ");
  Serial.print(sensor.pin);
  Serial.print(" | ");
  Serial.print(ev.eventType);
  Serial.print(" | teeth=");
  Serial.print(ev.numberOfTeeth);
  Serial.print(" | tooth period=");
  Serial.print(ev.periodUs);
  Serial.print(" us | current RPM=");
  Serial.print(ev.rawRPM, 4);
  Serial.print(" | moving avg RPM=");
  Serial.println(ev.displayRPM, 4);
}

void updateSensor(SensorData& sensor) {
  int state = digitalRead(sensor.pin);
  unsigned long nowUs = micros();

  if (state != sensor.lastState) {
    // First reading only initializes the state.
    if (sensor.lastState == -1) {
      sensor.lastState = state;
      sensor.currentStateStr = (state == HIGH) ? "BLOCKED" : "CLEAR";
      return;
    }

    unsigned long timeSinceLastAnyEdge = nowUs - sensor.lastAnyEdgeUs;

    if (sensor.lastAnyEdgeUs != 0 && timeSinceLastAnyEdge < MIN_EDGE_SPACING_US) {
      return;
    }

    bool risingEdge = (sensor.lastState == LOW && state == HIGH);
    bool fallingEdge = (sensor.lastState == HIGH && state == LOW);

    sensor.currentStateStr = (state == HIGH) ? "BLOCKED" : "CLEAR";

    if (sensor.mode == MODE_TOOTHED_WHEEL_RISE_ONLY) {
      // Sensor 32 mode:
      // toothed wheel, rise-to-rise ONLY.
      // Falling edges are ignored completely for RPM/logging.
      if (risingEdge) {
        if (sensor.haveLastRise) {
          processSensor32ToothRiseEvent(sensor, sensor.lastRiseUs, nowUs);
        }

        sensor.lastRiseUs = nowUs;
        sensor.haveLastRise = true;
      }

    } else {
      // Sensor 27 mode:
      // single tape strip, full rev from matching edge to matching edge.
      if (risingEdge) {
        if (sensor.haveLastRise) {
          processSensor27FullRevEvent(sensor, "RISE_TO_RISE", sensor.lastRiseUs, nowUs);
        }

        sensor.lastRiseUs = nowUs;
        sensor.haveLastRise = true;
      }

      if (fallingEdge) {
        if (sensor.haveLastFall) {
          processSensor27FullRevEvent(sensor, "FALL_TO_FALL", sensor.lastFallUs, nowUs);
        }

        sensor.lastFallUs = nowUs;
        sensor.haveLastFall = true;
      }
    }

    sensor.lastAnyEdgeUs = nowUs;
    sensor.lastState = state;
  }

  // Stopped-shaft detection.
  if ((sensor.haveLastRise || sensor.haveLastFall) &&
      (nowUs - sensor.lastAnyEdgeUs) > STOPPED_TIMEOUT_US) {
    if (sensor.currentRPM != 0.0f) {
      sensor.currentRPM = 0.0f;

      if (sensor.mode == MODE_TOOTHED_WHEEL_RISE_ONLY) {
        // Start a fresh average when the toothed wheel starts moving again.
        resetSensor32AverageAndWarning();
      }
    }
  }
}

// ==================== JSON FUNCTIONS ====================

String sensorToJson(SensorData& sensor) {
  String json = "{";

  json += "\"name\":\"" + sensor.name + "\",";
  json += "\"pin\":" + String(sensor.pin) + ",";
  json += "\"state\":\"" + sensor.currentStateStr + "\",";
  json += "\"rpm\":" + String(sensor.currentRPM, 2) + ",";
  json += "\"rawRPM\":" + String(sensor.currentRawRPM, 2) + ",";
  json += "\"signalWarning\":" + String(sensor.signalWarningActive ? "true" : "false") + ",";
  json += "\"signalWarningMessage\":\"" + sensor.signalWarningMessage + "\",";
  json += "\"lastToothPeriodUs\":" + String(sensor.previousToothPeriodUs) + ",";
  json += "\"riseCount\":" + String(sensor.totalRisingEvents) + ",";
  json += "\"fallCount\":" + String(sensor.totalFallingEvents) + ",";
  json += "\"numberOfTeeth\":" + String(sensor.numberOfTeeth) + ",";
  json += "\"avgSampleCount\":" + String(sensor.rpmAvgCount) + ",";
  json += "\"mode\":\"";

  if (sensor.mode == MODE_TOOTHED_WHEEL_RISE_ONLY) {
    json += "TOOTHED_WHEEL_RISE_ONLY";
  } else {
    json += "SINGLE_TAPE_FULL_REV";
  }

  json += "\",";
  json += "\"history\":[";

  for (int i = 0; i < sensor.historyCount; i++) {
    int idx = (sensor.historyHead - sensor.historyCount + i + HISTORY_SIZE) % HISTORY_SIZE;

    if (i > 0) {
      json += ",";
    }

    json += "{";
    json += "\"midUtcTime\":\"" + sensor.history[idx].midUtcTime + "\",";
    json += "\"type\":\"" + sensor.history[idx].eventType + "\",";
    json += "\"periodUs\":" + String(sensor.history[idx].periodUs) + ",";
    json += "\"numberOfTeeth\":" + String(sensor.history[idx].numberOfTeeth) + ",";
    json += "\"rawRPM\":" + String(sensor.history[idx].rawRPM, 4) + ",";
    json += "\"displayRPM\":" + String(sensor.history[idx].displayRPM, 4);
    json += "}";
  }

  json += "]}";

  return json;
}

// ==================== HTTP HANDLERS ====================

void handleRoot() {
  String html = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP32 Dual Shaft RPM</title>
<style>
  * { box-sizing: border-box; }

  body {
    font-family: -apple-system, BlinkMacSystemFont, sans-serif;
    background: #0e1116;
    color: #e6e6e6;
    margin: 0;
    padding: 18px;
  }

  h1 {
    color: #4fc3f7;
    margin: 0 0 4px 0;
    font-size: 22px;
  }

  .sub {
    color: #7a8290;
    font-size: 13px;
    margin-bottom: 18px;
  }

  .main-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 14px;
  }

  @media (max-width: 800px) {
    .main-grid {
      grid-template-columns: 1fr;
    }
  }

  .sensor-panel {
    background: #12161d;
    border-radius: 12px;
    border: 1px solid #252a35;
    padding: 14px;
  }

  .sensor-title {
    color: #4fc3f7;
    font-size: 19px;
    font-weight: 700;
    margin-bottom: 12px;
  }

  .card {
    background: #1a1f27;
    border-radius: 8px;
    padding: 16px;
    margin-bottom: 14px;
    border: 1px solid #252a35;
  }

  .label {
    color: #7a8290;
    font-size: 11px;
    text-transform: uppercase;
    letter-spacing: 1.5px;
    margin-bottom: 6px;
  }

  .value {
    font-size: 20px;
    font-weight: 500;
  }

  .big {
    font-size: 52px;
    font-weight: 700;
    color: #4fc3f7;
    line-height: 1.1;
  }

  .unit {
    font-size: 18px;
    color: #7a8290;
    font-weight: 400;
  }

  .mini-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 12px;
  }

  .pill {
    display: inline-block;
    padding: 6px 14px;
    border-radius: 16px;
    font-weight: 600;
    font-size: 14px;
    letter-spacing: 1px;
  }

  .blocked {
    background: #3a1414;
    color: #ff6b6b;
  }

  .clear {
    background: #143a1a;
    color: #6bff8e;
  }

  .unknown {
    background: #2a2a2a;
    color: #888;
  }

  table {
    width: 100%;
    border-collapse: collapse;
    font-size: 12px;
  }

  th, td {
    text-align: left;
    padding: 7px 6px;
    border-bottom: 1px solid #252a35;
  }

  th {
    color: #7a8290;
    font-weight: 500;
    font-size: 10px;
    text-transform: uppercase;
    letter-spacing: 1px;
  }

  input {
    width: 90px;
    padding: 8px;
    border-radius: 7px;
    border: 1px solid #343b48;
    background: #0e1116;
    color: #e6e6e6;
    font-size: 16px;
  }

  button {
    padding: 8px 12px;
    border-radius: 7px;
    border: 1px solid #4fc3f7;
    background: #102638;
    color: #4fc3f7;
    font-weight: 700;
    cursor: pointer;
  }

  button:hover {
    background: #143247;
  }

  .good-status {
    background: #143a1a;
    color: #6bff8e;
  }

  .bad-status {
    background: #3a1414;
    color: #ff6b6b;
  }

  a {
    color: #4fc3f7;
    text-decoration: none;
    font-weight: 600;
  }

  a:hover {
    text-decoration: underline;
  }

  .danger-link {
    color: #ff6b6b;
  }

  .small-note {
    color: #7a8290;
    font-size: 12px;
    margin-top: 8px;
    line-height: 1.4;
  }

  .top-card {
    background: #1a1f27;
    border-radius: 8px;
    padding: 14px;
    margin-bottom: 14px;
    border: 1px solid #252a35;
  }

  .form-row {
    display: flex;
    align-items: center;
    gap: 10px;
    flex-wrap: wrap;
  }
</style>
</head>
<body>
  <h1>Dual Shaft RPM Dashboard</h1>
  <div class="sub">GPIO 27 uses single-tape full-rev timing. GPIO 32 uses toothed-wheel rise-to-rise timing with a 30-sample moving average.</div>

  <div class="top-card">
    <div class="label">Current UTC Time</div>
    <div id="currentTime" class="value">--</div>
  </div>

  <div class="main-grid">

    <div class="sensor-panel">
      <div class="sensor-title">Sensor on GPIO 27</div>

      <div class="card">
        <div class="label">Current RPM</div>
        <div class="big"><span id="rpm27">--</span> <span class="unit">RPM</span></div>
      </div>

      <div class="mini-grid">
        <div class="card">
          <div class="label">Sensor State</div>
          <span id="state27" class="pill unknown">--</span>
        </div>
        <div class="card">
          <div class="label">Mode</div>
          <div class="value">Single tape</div>
        </div>
      </div>

      <div class="mini-grid">
        <div class="card">
          <div class="label">Rise-to-Rise Events</div>
          <div id="riseCount27" class="value">--</div>
        </div>
        <div class="card">
          <div class="label">Fall-to-Fall Events</div>
          <div id="fallCount27" class="value">--</div>
        </div>
      </div>

      <div class="card">
        <div class="label">CSV Logging</div>
        <div class="small-note">
          File: shaft_rpm_log_sensor27.csv
        </div>
        <p><a href="/download27">Download Sensor 27 CSV</a></p>
        <p>
          <a class="danger-link" href="/clear27" onclick="return confirm('Clear Sensor 27 CSV log? This cannot be undone.');">
            Clear Sensor 27 CSV Log
          </a>
        </p>
      </div>

      <div class="card">
        <div class="label">Recent Full-Revolution Events</div>
        <table>
          <thead>
            <tr>
              <th>Mid UTC</th>
              <th>Type</th>
              <th>Period us</th>
              <th>RPM</th>
            </tr>
          </thead>
          <tbody id="history27">
            <tr><td colspan="4" style="color:#555">No events yet</td></tr>
          </tbody>
        </table>
      </div>
    </div>

    <div class="sensor-panel">
      <div class="sensor-title">Sensor on GPIO 32</div>

      <div class="card">
        <div class="label">Moving Average RPM</div>
        <div class="big"><span id="rpm32">--</span> <span class="unit">RPM</span></div>
        <div class="small-note">Displayed RPM is the moving average of the last 30 rise-to-rise tooth measurements.</div>
      </div>

      <div class="mini-grid">
        <div class="card">
          <div class="label">Current Tooth RPM</div>
          <div class="value"><span id="rawRpm32">--</span> RPM</div>
          <div class="small-note">Instant RPM from the latest rise-to-rise tooth event. This is now saved to CSV too.</div>
        </div>
        <div class="card">
          <div class="label">Signal Health</div>
          <span id="signalHealth32" class="pill unknown">--</span>
          <div id="signalHealthNote32" class="small-note">Waiting for tooth events.</div>
        </div>
      </div>

      <div class="mini-grid">
        <div class="card">
          <div class="label">Sensor State</div>
          <span id="state32" class="pill unknown">--</span>
        </div>
        <div class="card">
          <div class="label">Mode</div>
          <div class="value">Toothed wheel</div>
        </div>
      </div>

      <div class="mini-grid">
        <div class="card">
          <div class="label">Rise-to-Rise Tooth Events</div>
          <div id="riseCount32" class="value">--</div>
        </div>
        <div class="card">
          <div class="label">Average Samples</div>
          <div id="avgSamples32" class="value">-- / 30</div>
        </div>
      </div>

      <div class="card">
        <div class="label">Moving Average Control</div>
        <button onclick="resetAverage32()">Reset Average</button>
        <div class="small-note">
          Clears the 30-sample moving-average buffer and clears the signal warning.
        </div>
      </div>

      <div class="card">
        <div class="label">Number of Teeth</div>
        <div class="form-row">
          <input id="teeth32Input" type="number" min="1" max="500" step="1" value="10">
          <button onclick="saveTeeth32()">Save</button>
        </div>
        <div class="small-note">
          Default is 10. Formula: RPM = 60,000,000 / (rise-to-rise period in us × teeth).
        </div>
      </div>

      <div class="card">
        <div class="label">CSV Logging</div>
        <div class="small-note">
          File: shaft_rpm_log_sensor32.csv<br>
          CSV stores both the current tooth-by-tooth RPM and the 30-sample moving-average RPM.
        </div>
        <p><a href="/download32">Download Sensor 32 CSV</a></p>
        <p>
          <a class="danger-link" href="/clear32" onclick="return confirm('Clear Sensor 32 CSV log? This cannot be undone.');">
            Clear Sensor 32 CSV Log
          </a>
        </p>
      </div>

      <div class="card">
        <div class="label">Recent Rise-to-Rise Tooth Events</div>
        <table>
          <thead>
            <tr>
              <th>Mid UTC</th>
              <th>Teeth</th>
              <th>Tooth us</th>
              <th>Current RPM</th>
              <th>Avg RPM</th>
            </tr>
          </thead>
          <tbody id="history32">
            <tr><td colspan="5" style="color:#555">No events yet</td></tr>
          </tbody>
        </table>
      </div>
    </div>

  </div>

<script>
let lastTeeth32 = null;
let teethInputFocused = false;

document.addEventListener('DOMContentLoaded', () => {
  const input = document.getElementById('teeth32Input');
  input.addEventListener('focus', () => teethInputFocused = true);
  input.addEventListener('blur', () => teethInputFocused = false);
});

function updateSensor27UI(sensor) {
  document.getElementById('rpm27').textContent = sensor.rpm.toFixed(2);

  const s = document.getElementById('state27');
  s.textContent = sensor.state;
  s.className = 'pill ' + sensor.state.toLowerCase();

  document.getElementById('riseCount27').textContent = sensor.riseCount;
  document.getElementById('fallCount27').textContent = sensor.fallCount;

  const tbody = document.getElementById('history27');

  if (sensor.history.length === 0) {
    tbody.innerHTML = '<tr><td colspan="4" style="color:#555">No events yet</td></tr>';
  } else {
    tbody.innerHTML = sensor.history.slice().reverse().map(e =>
      `<tr>
        <td>${e.midUtcTime}</td>
        <td>${e.type}</td>
        <td>${e.periodUs}</td>
        <td>${e.displayRPM.toFixed(2)}</td>
      </tr>`
    ).join('');
  }
}

function updateSensor32UI(sensor) {
  document.getElementById('rpm32').textContent = sensor.rpm.toFixed(2);
  document.getElementById('rawRpm32').textContent = sensor.rawRPM.toFixed(2);

  const health = document.getElementById('signalHealth32');
  const healthNote = document.getElementById('signalHealthNote32');

  if (sensor.signalWarning) {
    health.textContent = 'WARNING';
    health.className = 'pill bad-status';
    healthNote.textContent = sensor.signalWarningMessage + '. Check alignment, vibration, noise, or missing teeth.';
  } else {
    health.textContent = 'OK';
    health.className = 'pill good-status';
    healthNote.textContent = 'Tooth timing looks stable.';
  }

  const s = document.getElementById('state32');
  s.textContent = sensor.state;
  s.className = 'pill ' + sensor.state.toLowerCase();

  document.getElementById('riseCount32').textContent = sensor.riseCount;
  document.getElementById('avgSamples32').textContent = sensor.avgSampleCount + ' / 30';

  if (lastTeeth32 !== sensor.numberOfTeeth && !teethInputFocused) {
    document.getElementById('teeth32Input').value = sensor.numberOfTeeth;
    lastTeeth32 = sensor.numberOfTeeth;
  }

  const tbody = document.getElementById('history32');

  if (sensor.history.length === 0) {
    tbody.innerHTML = '<tr><td colspan="5" style="color:#555">No events yet</td></tr>';
  } else {
    tbody.innerHTML = sensor.history.slice().reverse().map(e =>
      `<tr>
        <td>${e.midUtcTime}</td>
        <td>${e.numberOfTeeth}</td>
        <td>${e.periodUs}</td>
        <td>${e.rawRPM.toFixed(2)}</td>
        <td>${e.displayRPM.toFixed(2)}</td>
      </tr>`
    ).join('');
  }
}

async function saveTeeth32() {
  const teeth = parseInt(document.getElementById('teeth32Input').value, 10);

  if (!Number.isFinite(teeth) || teeth < 1) {
    alert('Number of teeth must be at least 1.');
    return;
  }

  try {
    const r = await fetch('/set32teeth?teeth=' + encodeURIComponent(teeth));
    const text = await r.text();

    if (!r.ok) {
      alert(text);
      return;
    }

    lastTeeth32 = teeth;
    update();
  } catch (e) {
    alert('Failed to save tooth count.');
    console.error(e);
  }
}

async function resetAverage32() {
  try {
    const r = await fetch('/reset32avg');
    const text = await r.text();

    if (!r.ok) {
      alert(text);
      return;
    }

    update();
  } catch (e) {
    alert('Failed to reset moving average.');
    console.error(e);
  }
}

async function update() {
  try {
    const r = await fetch('/state');
    const d = await r.json();

    document.getElementById('currentTime').textContent = d.currentTime;

    updateSensor27UI(d.sensor27);
    updateSensor32UI(d.sensor32);

  } catch (e) {
    console.error(e);
  }
}

update();
setInterval(update, 300);
</script>
</body>
</html>
)HTML";

  server.send(200, "text/html", html);
}

void handleState() {
  String json = "{";

  json += "\"currentTime\":\"" + getCurrentUtcSecondString() + "\",";
  json += "\"sensor27\":" + sensorToJson(sensor27) + ",";
  json += "\"sensor32\":" + sensorToJson(sensor32);

  json += "}";

  server.send(200, "application/json", json);
}

void handleSet32Teeth() {
  if (!server.hasArg("teeth")) {
    server.send(400, "text/plain", "Missing teeth value.");
    return;
  }

  int teeth = server.arg("teeth").toInt();

  if (teeth < 1 || teeth > 500) {
    server.send(400, "text/plain", "Number of teeth must be between 1 and 500.");
    return;
  }

  sensor32.numberOfTeeth = teeth;
  resetSensor32AverageAndWarning();

  prefs.begin("rpm_config", false);
  prefs.putInt("teeth32", teeth);
  prefs.end();

  server.send(200, "text/plain", "Sensor 32 tooth count saved. Moving average reset.");
}

void handleReset32Average() {
  resetSensor32AverageAndWarning();
  server.send(200, "text/plain", "Sensor 32 moving average and signal warning reset.");
}

void downloadCsv(SensorData& sensor, const char* downloadName) {
  if (!LittleFS.exists(sensor.csvFilename)) {
    server.send(404, "text/plain", "CSV file does not exist yet.");
    return;
  }

  File file = LittleFS.open(sensor.csvFilename, FILE_READ);

  if (!file) {
    server.send(500, "text/plain", "Failed to open CSV file.");
    return;
  }

  String headerValue = "attachment; filename=";
  headerValue += downloadName;

  server.sendHeader("Content-Disposition", headerValue);
  server.streamFile(file, "text/csv");
  file.close();
}

void clearCsv(SensorData& sensor) {
  if (LittleFS.exists(sensor.csvFilename)) {
    LittleFS.remove(sensor.csvFilename);
  }

  ensureCsvHeader(sensor);

  server.send(200, "text/html",
    "<html><body style='font-family:sans-serif;background:#0e1116;color:#e6e6e6;'>"
    "<h2>CSV log cleared.</h2>"
    "<p><a href='/' style='color:#4fc3f7;'>Return to dashboard</a></p>"
    "</body></html>"
  );
}

void handleDownload27() {
  downloadCsv(sensor27, "shaft_rpm_log_sensor27.csv");
}

void handleDownload32() {
  downloadCsv(sensor32, "shaft_rpm_log_sensor32.csv");
}

void handleClear27() {
  clearCsv(sensor27);
}

void handleClear32() {
  clearCsv(sensor32);
}

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(sensor27.pin, INPUT);
  pinMode(sensor32.pin, INPUT);

  prefs.begin("rpm_config", true);
  sensor32.numberOfTeeth = prefs.getInt("teeth32", DEFAULT_SENSOR32_TEETH);
  prefs.end();

  if (sensor32.numberOfTeeth < 1) {
    sensor32.numberOfTeeth = DEFAULT_SENSOR32_TEETH;
  }

  resetSensor32AverageAndWarning();

  Serial.println();
  Serial.println("===== ESP32 DUAL SHAFT RPM DASHBOARD =====");
  Serial.println("Sensor 27 on GPIO 27:");
  Serial.println("  - Single tape mode");
  Serial.println("  - RISE_TO_RISE and FALL_TO_FALL are each treated as one full revolution.");
  Serial.println("Sensor 32 on GPIO 32:");
  Serial.println("  - Toothed wheel mode");
  Serial.println("  - RISE_TO_RISE ONLY");
  Serial.println("  - Default teeth = 10 unless changed from dashboard");
  Serial.println("  - Display uses moving average of last 30 RPM calculations.");
  Serial.println("  - CSV logs both current RPM and moving average RPM.");
  Serial.print("  - Current saved teeth = ");
  Serial.println(sensor32.numberOfTeeth);
  Serial.println();

  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS mount failed. CSV logging will not work.");
  } else {
    Serial.println("LittleFS mounted successfully.");
    ensureCsvHeader(sensor27);
    ensureCsvHeader(sensor32);
  }

  Serial.println();

  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long startAttempt = millis();

  while (WiFi.status() != WL_CONNECTED && (millis() - startAttempt) < 20000) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Connected. RSSI: ");
    Serial.print(WiFi.RSSI());
    Serial.println(" dBm");

    setupTime();

    Serial.print("Open dashboard: http://");
    Serial.println(WiFi.localIP());

    Serial.print("Download Sensor 27 CSV: http://");
    Serial.print(WiFi.localIP());
    Serial.println("/download27");

    Serial.print("Download Sensor 32 CSV: http://");
    Serial.print(WiFi.localIP());
    Serial.println("/download32");
  } else {
    Serial.println("WiFi connection FAILED. Will keep retrying in background.");
    Serial.println("NTP will not sync until Wi-Fi with internet is available.");
  }

  server.on("/", handleRoot);
  server.on("/state", handleState);

  server.on("/set32teeth", HTTP_GET, handleSet32Teeth);
  server.on("/reset32avg", HTTP_GET, handleReset32Average);

  server.on("/download27", HTTP_GET, handleDownload27);
  server.on("/download32", HTTP_GET, handleDownload32);

  server.on("/clear27", HTTP_GET, handleClear27);
  server.on("/clear32", HTTP_GET, handleClear32);

  server.begin();

  Serial.println("HTTP server started on port 80.");
  Serial.println();
  Serial.println("Dual shaft RPM event logs will appear below:");
  Serial.println("---------------------------------------------");
}

// ==================== MAIN LOOP ====================

void loop() {
  server.handleClient();

  updateSensor(sensor27);
  updateSensor(sensor32);
}