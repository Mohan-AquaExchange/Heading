#pragma once

// u-blox UBX protocol: message parser, NAV-PVT decoder and settings writer.
// No Arduino code, so it runs on a PC.
#include <math.h>
#include <stdint.h>
#include <string.h>

struct GpsData {
  bool hasTime = false;
  int64_t unixMs = 0;
  uint8_t fix = 0;  // 0 none, 2 = 2D, 3 = 3D
  uint8_t sats = 0;
  double lat = 0, lon = 0;
  float speed = 0;   // m/s
  float course = 0;  // degrees
};

class UbxParser {
 public:
  uint8_t cls = 0, id = 0;
  uint16_t length = 0;
  uint8_t payload[128];

  void reset() { state_ = 0; }

  // Returns true when a complete message with a good checksum has arrived.
  bool feed(uint8_t b) {
    switch (state_) {
      case 0:
        if (b == 0xB5) state_ = 1;
        return false;
      case 1:
        state_ = b == 0x62 ? 2 : (b == 0xB5 ? 1 : 0);
        ckA_ = ckB_ = 0;
        return false;
      case 2: cls = b; break;
      case 3: id = b; break;
      case 4: length = b; break;
      case 5:
        length |= static_cast<uint16_t>(b) << 8;
        index_ = 0;
        if (length > sizeof(payload)) {
          state_ = 0;
          return false;
        }
        sum(b);
        state_ = length ? 6 : 7;
        return false;
      case 6:
        payload[index_++] = b;
        sum(b);
        if (index_ == length) state_ = 7;
        return false;
      case 7:
        state_ = b == ckA_ ? 8 : 0;
        return false;
      default:
        state_ = 0;
        return b == ckB_;
    }
    sum(b);
    state_++;
    return false;
  }

 private:
  void sum(uint8_t b) {
    ckA_ += b;
    ckB_ += ckA_;
  }
  uint8_t state_ = 0, ckA_ = 0, ckB_ = 0;
  uint16_t index_ = 0;
};

inline int64_t daysFromCivil(int y, int m, int d) {
  y -= m <= 2;
  const int era = y / 400;
  const int yoe = y - era * 400;
  const int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return static_cast<int64_t>(era) * 146097 + doe - 719468;
}

inline bool decodeNavPvt(const UbxParser &m, GpsData *out) {
  if (m.cls != 0x01 || m.id != 0x07 || m.length < 92) return false;
  const uint8_t *p = m.payload;
  auto i4 = [p](int at) {
    int32_t v;
    memcpy(&v, p + at, 4);
    return v;
  };
  *out = GpsData();
  out->hasTime = (p[11] & 0x03) == 0x03;  // date and time both valid
  if (out->hasTime) {
    const int year = p[4] | (p[5] << 8);
    const int64_t seconds = daysFromCivil(year, p[6], p[7]) * 86400 +
                            p[8] * 3600 + p[9] * 60 + p[10];
    // The nanosecond part can be negative.
    out->unixMs = seconds * 1000 + lround(i4(16) / 1e6);
  }
  const uint8_t type = p[20];
  if ((p[21] & 0x01) && (type == 2 || type == 3)) out->fix = type;
  out->sats = p[23];
  out->lon = i4(24) * 1e-7;
  out->lat = i4(28) * 1e-7;
  out->speed = i4(60) * 1e-3f;
  out->course = static_cast<float>(i4(64) * 1e-5);
  return true;
}

// Builds one UBX-CFG-VALSET message that changes the receiver's RAM only.
class UbxValset {
 public:
  UbxValset() {
    const uint8_t start[] = {0xB5, 0x62, 0x06, 0x8A, 0, 0, 0, 0x01, 0, 0};
    memcpy(data_, start, sizeof(start));
    size_ = sizeof(start);
  }
  // The key itself says how many bytes its value takes.
  UbxValset &add(uint32_t key, uint32_t value) {
    const uint8_t sizeCode = (key >> 28) & 0x07;
    const int bytes = sizeCode == 4 ? 4 : (sizeCode == 3 ? 2 : 1);
    put(key, 4);
    put(value, bytes);
    return *this;
  }
  const uint8_t *finish() {
    const uint16_t length = size_ - 6;
    data_[4] = length & 0xFF;
    data_[5] = length >> 8;
    uint8_t a = 0, b = 0;
    for (int n = 2; n < size_; n++) {
      a += data_[n];
      b += a;
    }
    data_[size_++] = a;
    data_[size_++] = b;
    return data_;
  }
  int size() const { return size_; }

 private:
  void put(uint32_t v, int bytes) {
    for (int n = 0; n < bytes; n++) data_[size_++] = (v >> (8 * n)) & 0xFF;
  }
  uint8_t data_[96];
  int size_ = 0;
};
