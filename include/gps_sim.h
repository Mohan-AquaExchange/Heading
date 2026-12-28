#pragma once

// A software NEO-M9N for bench tests. It accepts the same UBX settings as the
// real receiver and sends the same NAV-PVT messages.
// No Arduino code, so it runs on a PC.
#include "heading_math.h"
#include "ubx.h"

struct SimControl {
  enum Mode { kRoute, kFixed, kFollow };
  Mode mode = kRoute;
  float speed = 1.5f;       // m/s, for kFixed and kFollow
  float angle = 0;          // course for kFixed, course minus heading for kFollow
  float baseHeading = 0;    // true heading before the mounting offset
  uint8_t fix = 3;
  bool plugged = true;
};

class GpsSimulator {
 public:
  static constexpr uint32_t kRunMs = 30000;   // route: each straight run
  static constexpr uint32_t kStopMs = 10000;  // route: each stop
  static constexpr uint32_t kFirstFixMs = 10000;

  void setPortBaud(uint32_t baud) { portBaud_ = baud; }

  // Bytes from the firmware.
  void write(const uint8_t *data, int size) {
    if (!plugged_ || portBaud_ != baud_) return;
    for (int n = 0; n < size; n++) {
      if (commands_.feed(data[n]) && commands_.cls == 0x06 &&
          commands_.id == 0x8A) {
        applySettings();
      }
    }
  }

  // Bytes to the firmware. Call tick() first.
  int available() const { return count_; }
  int read() {
    if (count_ == 0) return -1;
    const uint8_t b = out_[head_];
    head_ = (head_ + 1) % sizeof(out_);
    count_--;
    return b;
  }

  void tick(uint32_t nowMs, const SimControl &c) {
    if (!c.plugged) {
      if (plugged_) powerOff();
      return;
    }
    if (!plugged_ || !started_) {
      plugged_ = started_ = true;
      poweredAtMs_ = lastSentMs_ = nowMs;
    }
    if (nowMs - lastSentMs_ < periodMs_) return;
    const uint32_t elapsed = nowMs - lastSentMs_;
    lastSentMs_ += periodMs_;
    if (elapsed >= 2 * periodMs_) lastSentMs_ = nowMs;

    move(nowMs, c, periodMs_ / 1000.0f);
    if (portBaud_ != baud_) return;
    if (sendPvt_) {
      sendNavPvt(nowMs, c);
    } else {
      static const char line[] = "$GNGGA,,,,,,0,00,99.99,,,,,,*56\r\n";
      for (int n = 0; line[n]; n++) put(line[n]);
    }
  }

 private:
  void powerOff() {
    plugged_ = false;
    baud_ = 38400;
    periodMs_ = 1000;
    sendPvt_ = false;
    count_ = 0;
    commands_.reset();
  }

  void put(uint8_t b) {
    if (count_ == static_cast<int>(sizeof(out_))) return;
    out_[(head_ + count_++) % sizeof(out_)] = b;
  }

  void send(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t length) {
    uint8_t a = 0, b = 0;
    auto sum = [&](uint8_t v) {
      put(v);
      a += v;
      b += a;
    };
    put(0xB5);
    put(0x62);
    sum(cls);
    sum(id);
    sum(length & 0xFF);
    sum(length >> 8);
    for (int n = 0; n < length; n++) sum(payload[n]);
    put(a);
    put(b);
  }

  void applySettings() {
    const uint8_t *p = commands_.payload;
    uint32_t newBaud = baud_;
    for (int at = 4; at + 5 <= commands_.length;) {
      uint32_t key;
      memcpy(&key, p + at, 4);
      at += 4;
      const uint8_t code = (key >> 28) & 0x07;
      const int bytes = code == 4 ? 4 : (code == 3 ? 2 : 1);
      uint32_t value = 0;
      for (int n = 0; n < bytes && at + n < commands_.length; n++) {
        value |= static_cast<uint32_t>(p[at + n]) << (8 * n);
      }
      at += bytes;
      if (key == 0x20910007) sendPvt_ = value != 0;
      if (key == 0x30210001 && value >= 40) periodMs_ = value;
      if (key == 0x40520001) newBaud = value;
    }
    const uint8_t ack[] = {0x06, 0x8A};
    send(0x05, 0x01, ack, sizeof(ack));
    baud_ = newBaud;
  }

  float random() {  // -1 to 1
    seed_ = seed_ * 1664525u + 1013904223u;
    return static_cast<int32_t>(seed_) / 2147483648.0f;
  }

  void move(uint32_t nowMs, const SimControl &c, float seconds) {
    float course = c.angle;
    speed_ = c.speed;
    if (c.mode == SimControl::kFollow) {
      course = c.baseHeading + c.angle;
    } else if (c.mode == SimControl::kRoute) {
      // Out and back along 060 / 240 degrees, with a stop at each end.
      const uint32_t t = (nowMs - poweredAtMs_) % (2 * (kRunMs + kStopMs));
      const bool back = t >= kRunMs + kStopMs;
      course = back ? 240 : 60;
      speed_ = t % (kRunMs + kStopMs) < kRunMs ? 1.5f : 0;
    }
    const double metres = speed_ * seconds;
    lat_ += metres * cos(course * kDegToRad) / 111320.0;
    lon_ += metres * sin(course * kDegToRad) /
            (111320.0 * cos(lat_ * kDegToRad));
    // Course noise from 0.05 m/s of sideways error; meaningless when stopped.
    course_ = speed_ < 0.05f
                  ? wrap360(180 + 180 * random())
                  : wrap360(course + atanf(0.05f / speed_) / kDegToRad * random());
    speed_ = fabsf(speed_ + 0.03f * random());
  }

  void sendNavPvt(uint32_t nowMs, const SimControl &c) {
    uint8_t p[92] = {0};
    auto i4 = [&p](int at, double v) {
      const int32_t n = static_cast<int32_t>(lround(v));
      memcpy(p + at, &n, 4);
    };
    const uint32_t up = nowMs - poweredAtMs_;
    const uint8_t fix = up < kFirstFixMs ? 0 : c.fix;
    const uint32_t s = up / 1000;  // the simulated clock starts at midnight
    p[4] = 2026 & 0xFF;
    p[5] = 2026 >> 8;
    p[6] = 1;
    p[7] = 1 + (s / 86400) % 28;
    p[8] = (s / 3600) % 24;
    p[9] = (s / 60) % 60;
    p[10] = s % 60;
    p[11] = fix ? 0x07 : 0;
    i4(16, (up % 1000) * 1e6);
    p[20] = fix;
    p[21] = fix ? 0x01 : 0;
    p[23] = fix == 3 ? 14 : (fix == 2 ? 4 : 0);
    if (fix) {
      i4(24, lon_ * 1e7);
      i4(28, lat_ * 1e7);
      i4(60, speed_ * 1000);
      i4(64, course_ * 1e5);
    }
    send(0x01, 0x07, p, sizeof(p));
  }

  UbxParser commands_;
  uint8_t out_[512];
  int head_ = 0, count_ = 0;
  bool plugged_ = true, started_ = false, sendPvt_ = false;
  uint32_t portBaud_ = 0, baud_ = 38400, periodMs_ = 1000;
  uint32_t poweredAtMs_ = 0, lastSentMs_ = 0, seed_ = 1;
  double lat_ = 12.0, lon_ = 77.0;
  float speed_ = 0, course_ = 0;
};
