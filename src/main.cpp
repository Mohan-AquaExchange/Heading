// Heading and COG module firmware. Requirement IDs refer to
// docs/requirements.md. The earlier wiring test is in main.cpp.test.
//
// Each sensor has its own task, so a fault in one cannot stall the other.
// The main loop owns the settings, offset learning and serial link.
#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <SPI.h>
#include <WiFi.h>
#include <setjmp.h>
#include <sh2.h>
#include <sh2_SensorValue.h>
#include <sh2_err.h>
#include <time.h>

#ifdef GPS_SIMULATOR
#include "gps_sim.h"
#endif
#include "heading_math.h"
#include "pins.h"
#include "ubx.h"
#include "web_page.h"

// ---------------------------------------------------------------- Constants

static const char *WIFI_NAME = "Heading-COG";
static const char *WIFI_PASSWORD = "heading-cog";  // change; 8 or more characters
static const IPAddress WIFI_ADDRESS(192, 168, 4, 1);

constexpr uint32_t HEADING_MAX_AGE_MS = 200;  // P5
constexpr uint32_t GPS_MAX_AGE_MS = 1000;     // P5
constexpr float LEARN_MIN_SPEED = 1.0f;       // C1, m/s
constexpr uint32_t GPS_BAUD = 115200;         // H3
constexpr uint32_t GPS_PERIOD_MS = 100;       // H3, 10 Hz

// ------------------------------------------------------------- Shared state

struct HeadingData {
  bool received = false;
  uint32_t atMs = 0;
  float magnetic = 0;
  uint8_t cal[4] = {0, 0, 0, 0};  // Rotation Vector, gyro, accel, magnetometer
};

struct Settings {
  float declination = 0;
  float offset = 0;
  bool offsetLearned = false;
  float minSpeed = 0.5f;  // P4
  uint32_t rateHz = 10;   // P3
  bool learning = true;
};

struct Message {
  char text[420];
};

static portMUX_TYPE dataLock = portMUX_INITIALIZER_UNLOCKED;
static HeadingData sharedHeading;
static GpsData sharedGps;
static uint32_t sharedGpsAtMs = 0;
static uint32_t sharedGpsCount = 0;

static QueueHandle_t eventQueue;  // text of event lines for the serial link
static QueueHandle_t webQueue;    // newest record only

static void postEvent(const char *format, ...) {
  Message m;
  va_list args;
  va_start(args, format);
  vsnprintf(m.text, sizeof(m.text), format, args);
  va_end(args);
  xQueueSend(eventQueue, &m, 0);
}

// ------------------------------------------------------------------ BNO085

// The sensor library waits forever for some replies. While a time limit is
// set, bnoRead() jumps back here when it runs out. Only plain C code and
// bnoRead() lie between the two points, and sh2_close() then resets that code.
static jmp_buf bnoTimeout;
static bool bnoLimitSet = false;
static uint32_t bnoLimitStartMs = 0;
static uint32_t bnoLimitMs = 0;

static volatile bool bnoWasReset = false;
static HeadingData bnoData;  // used only by the BNO085 task
static const char *bnoStep = "";  // start-up step in progress, for faults

// SPI sends and receives at once, so a packet can arrive during a write. It is
// kept here for the next read.
static uint8_t bnoHeld[SH2_HAL_MAX_TRANSFER_IN];
static unsigned bnoHeldLength = 0;

static bool withTimeLimit(uint32_t limitMs, bool (*action)()) {
  volatile bool ok = false;
  bnoLimitMs = limitMs;
  bnoLimitStartMs = millis();
  bnoLimitSet = true;
  if (setjmp(bnoTimeout) == 0) ok = action();
  bnoLimitSet = false;
  return ok;
}

static bool bnoWaitReady(uint32_t limitMs) {
  const uint32_t start = millis();
  while (digitalRead(PIN_BNO_INT) == HIGH) {
    if (millis() - start >= limitMs) return false;
    delay(1);
  }
  return true;
}

static bool bnoReset() {
  digitalWrite(PIN_BNO_CS, HIGH);
  digitalWrite(PIN_BNO_RST, LOW);
  delay(10);
  digitalWrite(PIN_BNO_RST, HIGH);
  bnoHeldLength = 0;
  return bnoWaitReady(500);
}

static int bnoOpen(sh2_Hal_t *) {
  bnoReset();
  return SH2_OK;
}

static void bnoClose(sh2_Hal_t *) {}

static void bnoSelect() {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
  digitalWrite(PIN_BNO_CS, LOW);
}

static void bnoDeselect() {
  digitalWrite(PIN_BNO_CS, HIGH);
  SPI.endTransaction();
}

static unsigned bnoPacketLength(const uint8_t *header, unsigned size) {
  const unsigned length = (header[0] | (header[1] << 8)) & 0x7FFF;
  return length > size || length < 4 ? 0 : length;
}

static int bnoRead(sh2_Hal_t *, uint8_t *buffer, unsigned size, uint32_t *us) {
  if (bnoLimitSet && millis() - bnoLimitStartMs >= bnoLimitMs) {
    longjmp(bnoTimeout, 1);
  }
  *us = micros();
  if (bnoHeldLength > 0) {
    const unsigned length = bnoHeldLength;
    bnoHeldLength = 0;
    if (length > size) return 0;
    memcpy(buffer, bnoHeld, length);
    return length;
  }
  if (digitalRead(PIN_BNO_INT) == HIGH) {
    delay(1);
    return 0;
  }
  memset(buffer, 0, size);
  bnoSelect();
  SPI.transfer(buffer, 4);
  const unsigned length = bnoPacketLength(buffer, size);
  if (length > 4) SPI.transfer(buffer + 4, length - 4);
  bnoDeselect();
  return length;
}

// The BNO085 accepts a write only while INT is low. Its wake pin (PS0) is tied
// high, so INT goes low only when it has something to send.
static int bnoWrite(sh2_Hal_t *, uint8_t *buffer, unsigned length) {
  if (length < 4 || length > sizeof(bnoHeld)) return SH2_ERR_BAD_PARAM;
  if (!bnoWaitReady(200)) return SH2_ERR_IO;
  memset(bnoHeld, 0, sizeof(bnoHeld));
  bnoSelect();
  SPI.transferBytes(buffer, bnoHeld, length);
  bnoHeldLength = bnoPacketLength(bnoHeld, sizeof(bnoHeld));
  if (bnoHeldLength > length) {
    SPI.transfer(bnoHeld + length, bnoHeldLength - length);
  }
  bnoDeselect();
  return length;
}

static uint32_t bnoTimeUs(sh2_Hal_t *) { return micros(); }

static void onBnoEvent(void *, sh2_AsyncEvent_t *event) {
  if (event->eventId == SH2_RESET) bnoWasReset = true;
}

static void onBnoReading(void *, sh2_SensorEvent_t *event) {
  sh2_SensorValue_t value;
  if (sh2_decodeSensorEvent(&value, event) != SH2_OK) return;
  const uint8_t accuracy = value.status & 0x03;
  switch (value.sensorId) {
    case SH2_ROTATION_VECTOR: {
      const auto &q = value.un.rotationVector;
      bnoData.magnetic = headingFromQuaternion(q.i, q.j, q.k, q.real);
      bnoData.cal[0] = accuracy;
      bnoData.received = true;
      bnoData.atMs = millis();
      portENTER_CRITICAL(&dataLock);
      sharedHeading = bnoData;
      portEXIT_CRITICAL(&dataLock);
      break;
    }
    case SH2_GYROSCOPE_CALIBRATED: bnoData.cal[1] = accuracy; break;
    case SH2_ACCELEROMETER: bnoData.cal[2] = accuracy; break;
    case SH2_MAGNETIC_FIELD_CALIBRATED: bnoData.cal[3] = accuracy; break;
    default: break;
  }
}

static bool enableBnoReport(sh2_SensorId_t id, uint32_t periodUs) {
  sh2_SensorConfig_t config = {};
  config.reportInterval_us = periodUs;
  if (sh2_setSensorConfig(id, &config) != SH2_OK) return false;
  sh2_service();  // take any packet that arrived during the write
  return true;
}

// The first command must go out while the BNO085 still has start-up messages
// waiting, because INT stays high once they have been read. Resets the sensor,
// reads some of those messages, sends the command, then checks that heading
// data arrives. sh2_open() has already learned what the messages contain.
static bool startHeadingReports(int messagesToSkip) {
  static uint8_t skipped[SH2_HAL_MAX_TRANSFER_IN];
  uint32_t us;
  bnoStep = "second reset";
  if (!bnoReset()) return false;
  for (int n = 0; n < messagesToSkip; n++) {
    if (!bnoWaitReady(200)) return false;
    bnoRead(nullptr, skipped, sizeof(skipped), &us);
  }
  bnoStep = "enable heading";
  if (!enableBnoReport(SH2_ROTATION_VECTOR, 20000)) return false;

  bnoStep = "no heading data";
  const uint32_t start = millis();
  while (!bnoData.received) {
    if (millis() - start >= 700) return false;
    sh2_service();
  }
  return true;
}

static bool startBno() {
  static uint8_t attempt = 0;
  static const int skipChoices[] = {1, 0, 2};
  static sh2_Hal_t hal;
  static bool open = false;
  if (open) sh2_close();
  open = false;

  hal.open = bnoOpen;
  hal.close = bnoClose;
  hal.read = bnoRead;
  hal.write = bnoWrite;
  hal.getTimeUs = bnoTimeUs;
  bnoData = HeadingData();
  bnoWasReset = false;

  // Set first: the time limit can end sh2_open() part-way through.
  open = true;
  bnoStep = "no reply after reset";
  if (sh2_open(&hal, onBnoEvent, nullptr) != SH2_OK || !bnoWasReset) {
    return false;
  }
  bnoWasReset = false;
  sh2_setSensorCallback(onBnoReading, nullptr);

  // Heading first: its steady reports keep INT pulsing, so that the commands
  // after it can be sent.
  if (!startHeadingReports(skipChoices[attempt])) {
    attempt = (attempt + 1) % 3;  // try a different moment next time
    return false;
  }
  bnoStep = "enable other reports";
  if (!enableBnoReport(SH2_GYROSCOPE_CALIBRATED, 200000) ||
      !enableBnoReport(SH2_ACCELEROMETER, 200000) ||
      !enableBnoReport(SH2_MAGNETIC_FIELD_CALIBRATED, 200000)) {
    return false;
  }
  bnoStep = "set calibration mode";
  if (sh2_setCalConfig(SH2_CAL_ACCEL | SH2_CAL_GYRO | SH2_CAL_MAG) != SH2_OK) {
    return false;
  }
  bnoWasReset = false;  // the start-up resets are expected
  return true;
}

static bool serviceBno() {
  for (int n = 0;
       n < 8 && (bnoHeldLength > 0 || digitalRead(PIN_BNO_INT) == LOW); n++) {
    sh2_service();
  }
  return true;
}

static bool saveBnoCalibration() { return sh2_saveDcdNow() == SH2_OK; }

static void bnoTask(void *) {
  bool running = false;
  uint32_t lastFaultMs = 0;
  uint32_t startedMs = 0;
  uint32_t goodMagSinceMs = 0;
  uint32_t lastSaveMs = 0;
  uint8_t savedLevel = 0;  // magnetometer accuracy at the last save

  for (;;) {
    if (!running) {
      if (!withTimeLimit(5000, startBno)) {
        if (lastFaultMs == 0 || millis() - lastFaultMs >= 10000) {
          lastFaultMs = millis();
          postEvent("{\"event\":\"bno085_fault\",\"step\":\"%s\",\"int\":%d}",
                    bnoStep, digitalRead(PIN_BNO_INT));
        }
        delay(500);
        continue;
      }
      running = true;
      lastFaultMs = 0;
      startedMs = goodMagSinceMs = millis();
      postEvent("{\"event\":\"bno085_started\"}");
    }

    const bool serviced = withTimeLimit(1000, serviceBno);
    const uint32_t now = millis();
    const uint32_t lastMs = bnoData.received ? bnoData.atMs : startedMs;
    if (!serviced || bnoWasReset || now - lastMs > 1000) {  // F9
      running = false;
      continue;
    }

    // F8: save once accuracy has held for 5 s, and again if it improves.
    const uint8_t mag = bnoData.cal[3];
    if (mag < 2 || mag <= savedLevel) {
      goodMagSinceMs = now;
    } else if (now - goodMagSinceMs >= 5000 &&
               (lastSaveMs == 0 || now - lastSaveMs >= 30000)) {
      lastSaveMs = now;
      if (withTimeLimit(2000, saveBnoCalibration)) {
        savedLevel = mag;
        postEvent("{\"event\":\"calibration_saved\",\"mag\":%u}", mag);
      } else {
        postEvent("{\"event\":\"calibration_save_failed\"}");
        running = false;  // the library may still be waiting: start afresh
      }
    }
    delay(1);
  }
}

// --------------------------------------------------------------------- GPS

#ifdef GPS_SIMULATOR
static SimControl simControl;  // guarded by dataLock

// Stands in for the GPS serial port.
class SimulatedPort {
 public:
  void setRxBufferSize(size_t) {}
  void begin(uint32_t baud, uint32_t, int, int) { sim_.setPortBaud(baud); }
  void updateBaudRate(uint32_t baud) { sim_.setPortBaud(baud); }
  void flush() {}
  void write(const uint8_t *data, size_t size) { sim_.write(data, size); }
  int read() { return sim_.read(); }
  int available() {
    portENTER_CRITICAL(&dataLock);
    const SimControl control = simControl;
    portEXIT_CRITICAL(&dataLock);
    sim_.tick(millis(), control);
    return sim_.available();
  }

 private:
  GpsSimulator sim_;
};
static SimulatedPort gpsSerial;
#else
static HardwareSerial gpsSerial(2);
#endif
static UbxParser ubx;

static void sendToGps(UbxValset &message) {
  const uint8_t *data = message.finish();
  gpsSerial.write(data, message.size());
}

static bool gpsAccepted() {
  const uint32_t start = millis();
  while (millis() - start < 500) {
    while (gpsSerial.available()) {
      if (ubx.feed(gpsSerial.read()) && ubx.cls == 0x05 && ubx.length == 2 &&
          ubx.payload[0] == 0x06 && ubx.payload[1] == 0x8A) {
        return ubx.id == 0x01;  // 1 accepted, 0 refused
      }
    }
    delay(2);
  }
  return false;
}

// H3. Settings go to the receiver's RAM, so they are sent again whenever it
// loses power.
static bool configureGps() {
  for (uint32_t baud : {GPS_BAUD, uint32_t(38400), uint32_t(9600)}) {
    gpsSerial.updateBaudRate(baud);
    delay(20);
    while (gpsSerial.available()) gpsSerial.read();
    ubx.reset();

    UbxValset setup;
    setup.add(0x10740001, 1)               // UART1 sends UBX
        .add(0x10740002, 0)                // UART1 sends no NMEA
        .add(0x20910007, 1)                // NAV-PVT for every solution
        .add(0x30210001, GPS_PERIOD_MS)    // measurement period
        .add(0x30210002, 1);               // one solution per measurement
    sendToGps(setup);
    if (!gpsAccepted()) continue;

    if (baud != GPS_BAUD) {
      UbxValset speed;
      speed.add(0x40520001, GPS_BAUD);
      sendToGps(speed);
      gpsSerial.flush();
      delay(100);
      gpsSerial.updateBaudRate(GPS_BAUD);
    }
    return true;
  }
  return false;
}

static void gpsTask(void *) {
  bool configured = false;
  bool working = false;
  bool reportedFault = false;
  uint32_t lastMs = 0;

  for (;;) {
    if (!configured) {
      configured = configureGps();
      lastMs = millis();
      if (!configured) {
        if (!reportedFault) {
          postEvent("{\"event\":\"gps_fault\"}");
          reportedFault = true;
        }
        delay(200);
        continue;
      }
    }

    while (gpsSerial.available()) {
      GpsData data;
      if (!ubx.feed(gpsSerial.read()) || !decodeNavPvt(ubx, &data)) continue;
      lastMs = millis();
      portENTER_CRITICAL(&dataLock);
      sharedGps = data;
      sharedGpsAtMs = lastMs;
      sharedGpsCount++;
      portEXIT_CRITICAL(&dataLock);
      if (!working) postEvent("{\"event\":\"gps_started\"}");
      working = true;
      reportedFault = false;
    }
    if (millis() - lastMs > 1500) {  // F9
      configured = false;
      working = false;
    }
    delay(5);
  }
}

// --------------------------------------------------------------------- Web

static AsyncWebServer server(80);
static AsyncWebSocket socket("/ws");
static SemaphoreHandle_t latestLock;
static Message latestRecord;

static void startWeb() {
  latestLock = xSemaphoreCreateMutex();
  strlcpy(latestRecord.text, "null", sizeof(latestRecord.text));

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(WIFI_ADDRESS, WIFI_ADDRESS, IPAddress(255, 255, 255, 0));
  const bool up = WiFi.softAP(WIFI_NAME, WIFI_PASSWORD);
  WiFi.setSleep(false);
  postEvent("{\"event\":\"%s\",\"name\":\"%s\",\"address\":\"192.168.4.1\"}",
            up ? "wifi_started" : "wifi_fault", WIFI_NAME);

  socket.onEvent([](AsyncWebSocket *, AsyncWebSocketClient *client,
                    AwsEventType type, void *, uint8_t *, size_t) {
    // A slow browser misses records; it is not cut off.
    if (type == WS_EVT_CONNECT) client->setCloseClientOnQueueFull(false);
  });
  server.addHandler(&socket);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "text/html",
                  reinterpret_cast<const uint8_t *>(WEB_PAGE),
                  sizeof(WEB_PAGE) - 1);
  });
  server.on("/api/latest", HTTP_GET, [](AsyncWebServerRequest *request) {
    xSemaphoreTake(latestLock, portMAX_DELAY);
    const String body(latestRecord.text);
    xSemaphoreGive(latestLock);
    request->send(200, "application/json", body);
  });
  server.begin();
}

static void webTask(void *) {
  static Message record;
  for (;;) {
    if (xQueueReceive(webQueue, &record, pdMS_TO_TICKS(500))) {
      xSemaphoreTake(latestLock, portMAX_DELAY);
      latestRecord = record;
      xSemaphoreGive(latestLock);
      if (socket.count() > 0) socket.textAll(record.text);
    }
    socket.cleanupClients(4);
  }
}

// ---------------------------------------------------------------- Settings

static Preferences store;
static Settings settings;
static OffsetLearner learner;

static void loadSettings() {
#ifdef GPS_SIMULATOR
  store.begin("heading_sim", false);  // never touch the real settings
#else
  store.begin("heading", false);
#endif
  settings.declination = store.getFloat("decl", settings.declination);
  settings.offset = store.getFloat("hoff", settings.offset);
  settings.offsetLearned = store.getBool("hoffok", settings.offsetLearned);
  settings.minSpeed = store.getFloat("minspd", settings.minSpeed);
  settings.rateHz = store.getUInt("rate", settings.rateHz);
  settings.learning = store.getBool("learn", settings.learning);
}

static void saveOffset(float offset, bool learned) {  // C5
  settings.offset = wrap180(offset);
  settings.offsetLearned = learned;
  store.putFloat("hoff", settings.offset);
  store.putBool("hoffok", learned);
}

static void printSettings() {
  Serial.printf(
      "{\"event\":\"settings\",\"declination\":%.2f,\"offset\":%.2f,"
      "\"learned\":%s,\"min_speed\":%.2f,\"rate\":%lu,\"learning\":%s,"
      "\"pairs\":%d}\n",
      settings.declination, settings.offset,
      settings.offsetLearned ? "true" : "false", settings.minSpeed,
      static_cast<unsigned long>(settings.rateHz),
      settings.learning ? "true" : "false", learner.pairCount());
}

#ifdef GPS_SIMULATOR
static bool readNumber(const char *text, float low, float high, float *out) {
  if (!text) return false;
  char *end;
  const float value = strtof(text, &end);
  if (end == text || *end != '\0' || !(value >= low && value <= high)) {
    return false;
  }
  *out = value;
  return true;
}

static void runSimCommand(const char *action) {
  const char *first = strtok(nullptr, " \t");
  const char *second = strtok(nullptr, " \t");
  auto is = [action](const char *word) {
    return action && strcasecmp(action, word) == 0;
  };
  SimControl next = simControl;  // only this task changes it
  float speed = 0, angle = 0;
  bool ok = true;
  if (is("route")) {
    next.mode = SimControl::kRoute;
  } else if (is("stop")) {
    next.mode = SimControl::kFixed;
    next.speed = 0;
  } else if (is("go") && readNumber(first, 0, 50, &speed) &&
             readNumber(second, 0, 360, &angle)) {
    next.mode = SimControl::kFixed;
    next.speed = speed;
    next.angle = angle;
  } else if (is("follow") && readNumber(first, 0, 50, &speed) &&
             readNumber(second, -180, 180, &angle)) {
    next.mode = SimControl::kFollow;
    next.speed = speed;
    next.angle = angle;
  } else if (is("fix") && readNumber(first, 0, 3, &angle) &&
             (angle == 0 || angle == 2 || angle == 3)) {
    next.fix = static_cast<uint8_t>(angle);
  } else if (is("unplug") || is("plug")) {
    next.plugged = is("plug");
  } else {
    ok = false;
  }
  if (!ok) {
    Serial.println(
        "{\"event\":\"sim_help\",\"commands\":[\"sim route\",\"sim stop\","
        "\"sim go <m/s> <course>\",\"sim follow <m/s> <course - heading>\","
        "\"sim fix <0|2|3>\",\"sim unplug\",\"sim plug\"]}");
    return;
  }
  portENTER_CRITICAL(&dataLock);
  simControl = next;
  portEXIT_CRITICAL(&dataLock);
  Serial.printf("{\"event\":\"sim\",\"action\":\"%s\"}\n", action);
}
#endif

// F10 and C6.
static void runCommand(char *line) {
  char *name = strtok(line, " \t");
  char *text = strtok(nullptr, " \t");
  if (!name) return;
#ifdef GPS_SIMULATOR
  if (strcasecmp(name, "sim") == 0) {
    runSimCommand(text);
    return;
  }
#endif
  char *end = text;
  const float value = text ? strtof(text, &end) : 0;
  const bool isNumber = text && end != text && *end == '\0' && isfinite(value);
  auto is = [name](const char *word) { return strcasecmp(name, word) == 0; };
  auto arg = [text](const char *word) {
    return text && strcasecmp(text, word) == 0;
  };

  if (is("status")) {
  } else if (is("decl") && isNumber && fabsf(value) <= 180) {
    settings.declination = value;
    store.putFloat("decl", value);
    learner.reset();  // earlier runs used the old value
  } else if (is("offset") && arg("clear")) {
    saveOffset(0, false);
    learner.reset();
  } else if (is("offset") && isNumber && fabsf(value) <= 180) {
    saveOffset(value, false);
    learner.reset();
  } else if (is("speed") && isNumber && value >= 0.1f && value <= 20) {
    settings.minSpeed = value;
    store.putFloat("minspd", value);
  } else if (is("rate") && isNumber && value >= 1 && value <= 20) {
    settings.rateHz = static_cast<uint32_t>(value);
    store.putUInt("rate", settings.rateHz);
  } else if (is("learn") && (arg("on") || arg("off"))) {
    settings.learning = arg("on");
    store.putBool("learn", settings.learning);
    learner.reset();
  } else {
    Serial.println(
        "{\"event\":\"help\",\"commands\":[\"status\",\"decl <deg, east +>\","
        "\"offset <deg>\",\"offset clear\",\"learn on|off\","
        "\"speed <0.1-20 m/s>\",\"rate <1-20 Hz>\"]}");
    return;
  }
  printSettings();
}

static void readCommands() {
  static char line[64];
  static size_t length = 0;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[length] = '\0';
      if (length) runCommand(line);
      length = 0;
    } else if (length < sizeof(line) - 1) {
      line[length++] = c;
    }
  }
}

// ----------------------------------------------------------------- Records

struct Reading {
  uint32_t nowMs = 0;
  HeadingData heading;
  GpsData gps;
  uint32_t gpsCount = 0;
  bool headingFresh = false, gpsFresh = false;
  bool headingOk = false, cogOk = false;
};

static Reading takeReading() {
  Reading r;
  portENTER_CRITICAL(&dataLock);
  r.heading = sharedHeading;
  r.gps = sharedGps;
  r.gpsCount = sharedGpsCount;
  const uint32_t gpsAtMs = sharedGpsAtMs;
  portEXIT_CRITICAL(&dataLock);
  r.nowMs = millis();
  r.headingFresh = r.heading.received &&
                   r.nowMs - r.heading.atMs <= HEADING_MAX_AGE_MS;
  r.gpsFresh = r.gpsCount > 0 && r.nowMs - gpsAtMs <= GPS_MAX_AGE_MS;
  r.headingOk = r.headingFresh && r.heading.cal[0] > 0;  // F6
  r.cogOk = r.gpsFresh && r.gps.fix > 0 &&
            r.gps.speed >= settings.minSpeed;  // F5
  return r;
}

static void learnOffset(const Reading &r) {  // F14
  static uint32_t lastCount = 0;
  if (!settings.learning) return;
  const bool usable = r.headingOk && r.cogOk && r.gps.fix == 3 &&
                      r.gps.speed >= LEARN_MIN_SPEED;
  if (usable && r.gpsCount == lastCount) return;
  lastCount = r.gpsCount;

  const auto result = learner.update(
      r.nowMs, usable, wrap360(r.heading.magnetic + settings.declination),
      r.gps.course, settings.offset);
  switch (result) {
    case OffsetLearner::Result::kNone:
      break;
    case OffsetLearner::Result::kRunStored:
      Serial.println("{\"event\":\"run_accepted\"}");
      break;
    case OffsetLearner::Result::kPairStored:
      Serial.printf("{\"event\":\"pair_accepted\",\"pairs\":%d}\n",
                    learner.pairCount());
      break;
    case OffsetLearner::Result::kUpdated:
      Serial.printf("{\"event\":\"offset_updated\",\"from\":%.2f,\"to\":%.2f}\n",
                    settings.offset, learner.candidate());
      saveOffset(learner.candidate(), true);
      break;
    case OffsetLearner::Result::kRejected:  // C4
      Serial.printf(
          "{\"event\":\"offset_rejected\",\"in_use\":%.2f,\"measured\":%.2f,"
          "\"reason\":\"change over 10 degrees: check mounting and "
          "interference\"}\n",
          settings.offset, learner.candidate());
      break;
  }
}

static void appendf(Message *m, const char *format, ...) {
  const size_t used = strlen(m->text);
  va_list args;
  va_start(args, format);
  vsnprintf(m->text + used, sizeof(m->text) - used, format, args);
  va_end(args);
}

static void appendNumber(Message *m, const char *name, bool valid,
                         double value, int decimals) {
  if (valid) {
    appendf(m, ",\"%s\":%.*f", name, decimals, value);
  } else {
    appendf(m, ",\"%s\":null", name);
  }
}

static void sendRecord(const Reading &r) {
  static bool hadFix = false;
  static Message m;
  if (r.gpsFresh && r.gps.fix > 0) hadFix = true;

  const float heading = roundHeading(
      r.heading.magnetic + settings.declination + settings.offset);  // F4
  const float cog = roundHeading(r.gps.course);
  const bool fixOk = r.gpsFresh && r.gps.fix > 0;

  snprintf(m.text, sizeof(m.text), "{\"ms\":%lu",
           static_cast<unsigned long>(r.nowMs));
  if (r.gpsFresh && r.gps.hasTime && hadFix) {
    const time_t seconds = r.gps.unixMs / 1000;
    struct tm utc;
    gmtime_r(&seconds, &utc);
    char text[24];
    strftime(text, sizeof(text), "%Y-%m-%dT%H:%M:%S", &utc);
    appendf(&m, ",\"utc\":\"%s.%03dZ\"", text,
            static_cast<int>(r.gps.unixMs % 1000));
  } else {
    appendf(&m, ",\"utc\":null");
  }
  appendNumber(&m, "hdg", r.headingOk, heading, 1);
  appendNumber(&m, "cog", r.cogOk, cog, 1);
  appendNumber(&m, "drift", r.headingOk && r.cogOk, wrap180(cog - heading), 1);
  appendNumber(&m, "sog", fixOk, r.gps.speed, 2);
  appendNumber(&m, "lat", fixOk, r.gps.lat, 6);
  appendNumber(&m, "lon", fixOk, r.gps.lon, 6);
  appendf(&m, ",\"fix\":%u", fixOk ? r.gps.fix : 0);
  appendNumber(&m, "sats", r.gpsFresh, r.gps.sats, 0);
  if (r.headingFresh) {
    const uint8_t *c = r.heading.cal;
    appendf(&m, ",\"cal\":[%u,%u,%u,%u]", c[0], c[1], c[2], c[3]);
  } else {
    appendf(&m, ",\"cal\":null");
  }
  appendNumber(&m, "hoff", true, settings.offset, 1);
  appendf(&m, ",\"hoff_ok\":%s", settings.offsetLearned ? "true" : "false");
#ifdef GPS_SIMULATOR
  appendf(&m, ",\"sim\":true");
#endif
  appendf(&m, "}");

  Serial.println(m.text);
  xQueueOverwrite(webQueue, &m);
}

// -------------------------------------------------------------------- Main

void setup() {
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  delay(200);
  Serial.println();

  eventQueue = xQueueCreate(8, sizeof(Message));
  webQueue = xQueueCreate(1, sizeof(Message));
  loadSettings();
  printSettings();

  pinMode(PIN_BNO_CS, OUTPUT);
  digitalWrite(PIN_BNO_CS, HIGH);
  pinMode(PIN_BNO_RST, OUTPUT);
  digitalWrite(PIN_BNO_RST, HIGH);
  pinMode(PIN_BNO_INT, INPUT_PULLUP);
  SPI.begin(PIN_BNO_SCK, PIN_BNO_MISO, PIN_BNO_MOSI, -1);
  gpsSerial.setRxBufferSize(2048);
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);

  xTaskCreatePinnedToCore(bnoTask, "bno085", 8192, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(gpsTask, "gps", 6144, nullptr, 3, nullptr, 1);
  startWeb();
  xTaskCreatePinnedToCore(webTask, "web", 6144, nullptr, 1, nullptr, 0);
}

void loop() {
  static uint32_t nextMs = millis();

  readCommands();
  static Message event;
  while (xQueueReceive(eventQueue, &event, 0)) Serial.println(event.text);

  const Reading reading = takeReading();
#ifdef GPS_SIMULATOR
  if (reading.headingFresh) {
    const float base = wrap360(reading.heading.magnetic + settings.declination);
    portENTER_CRITICAL(&dataLock);
    simControl.baseHeading = base;
    portEXIT_CRITICAL(&dataLock);
  }
#endif
  learnOffset(reading);

  if (static_cast<int32_t>(reading.nowMs - nextMs) >= 0) {
    const uint32_t period = 1000 / settings.rateHz;
    nextMs += period;
    if (static_cast<int32_t>(reading.nowMs - nextMs) >= 0) {
      nextMs = reading.nowMs + period;  // fell behind: do not send a burst
    }
    sendRecord(reading);
  }
  delay(2);
}
