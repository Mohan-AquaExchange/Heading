// PC tests for the angle, offset-learning and GPS message code.
#include <stdio.h>
#include <stdlib.h>

#include <initializer_list>

#include "../../include/gps_sim.h"
#include "../../include/heading_math.h"
#include "../../include/ubx.h"

static int failures = 0;
#define CHECK(c) \
  do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failures++; } } while (0)
static bool near(float a, float b, float tol = 0.05f) {
  return fabsf(wrap180(a - b)) <= tol;
}
using R = OffsetLearner::Result;

// A run at 10 Hz, then a stop. The wind pushes the course by drift degrees.
static uint32_t now = 1000;
static R drive(OffsetLearner &l, float trueHeading, float offset, float drift,
               float current, int seconds = 25, float turn = 0) {
  R last = R::kNone;
  for (int n = 0; n <= seconds * 10; n++, now += 100) {
    const float h = trueHeading + turn * n / (seconds * 10.0f);
    R r = l.update(now, true, wrap360(h - offset), wrap360(h + drift), current);
    if (r != R::kNone) last = r;
  }
  R r = l.update(now += 100, false, 0, 0, current);
  return r != R::kNone ? r : last;
}

static R threePairs(OffsetLearner &l, float offset, float current) {
  R r = R::kNone;
  for (int n = 0; n < 3; n++) {
    drive(l, 2, offset, 6, current);         // near north, so it crosses 0/360
    r = drive(l, 182, offset, -6, current);  // drift reverses on the way back
  }
  return r;
}

int main() {
  // Wrapping and rounding
  CHECK(wrap360(-1) == 359 && wrap360(360) == 0 && wrap360(725) == 5);
  CHECK(wrap180(190) == -170 && wrap180(-90) == -90 && wrap180(180) == 180);
  CHECK(roundHeading(359.97f) == 0 && roundHeading(-0.00001f) < 360);

  // Quaternions: turning clockwise by h is a rotation of -h about Z
  for (int h = 0; h < 360; h += 15) {
    const float half = -h * kDegToRad / 2;
    CHECK(near(headingFromQuaternion(0, 0, sinf(half), cosf(half)), h));
    // The same heading pitched up by 20 degrees about the sensor's X axis
    const float p = 10 * kDegToRad;
    CHECK(near(headingFromQuaternion(cosf(half) * sinf(p), sinf(half) * sinf(p),
                                     sinf(half) * cosf(p), cosf(half) * cosf(p)), h));
  }

  AngleMean m;
  m.add(359); m.add(1);
  CHECK(near(m.mean(), 0));

  { OffsetLearner l;  // T10: 8 degrees wrong is corrected
    CHECK(threePairs(l, 3, 11) == R::kUpdated && near(l.candidate(), 3, 0.2f)); }
  { OffsetLearner l;  // T10: 20 degrees wrong is rejected
    CHECK(threePairs(l, 3, 23) == R::kRejected); }
  { OffsetLearner l;  // offset close to 180 wraps
    CHECK(threePairs(l, 179, -177) == R::kUpdated && near(l.candidate(), 179, 0.2f)); }
  { OffsetLearner l;  // needs three pairs
    CHECK(drive(l, 90, 0, 0, 0) == R::kRunStored);
    CHECK(drive(l, 270, 0, 0, 0) == R::kPairStored && l.pairCount() == 1); }
  { OffsetLearner l;  // too short, turning, or not opposite
    CHECK(drive(l, 90, 0, 0, 0, 19) == R::kNone);
    CHECK(drive(l, 90, 0, 0, 0, 25, 30) == R::kNone);
    CHECK(drive(l, 90, 0, 0, 0) == R::kRunStored);
    CHECK(drive(l, 245, 0, 0, 0) == R::kRunStored);
    CHECK(drive(l, 285, 0, 0, 0) == R::kPairStored); }
  { OffsetLearner l;  // too far apart in time
    drive(l, 90, 0, 0, 0);
    now += 31 * 60 * 1000;
    CHECK(drive(l, 270, 0, 0, 0) == R::kRunStored); }
  { OffsetLearner l;  // a run may cross the 49-day clock wrap
    now = 0xFFFFFFFFu - 10000;
    CHECK(drive(l, 90, 0, 0, 0) == R::kRunStored);
    CHECK(drive(l, 270, 0, 0, 0) == R::kPairStored); }
  { OffsetLearner l;  // more runs than it can hold
    for (int n = 0; n < 20; n++) drive(l, 90, 0, 0, 0);
    CHECK(drive(l, 270, 0, 0, 0) == R::kPairStored); }

  // Known UBX-MON-VER poll checks the checksum code
  { UbxParser u; bool ok = false;
    for (uint8_t b : {0xB5, 0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34}) ok = u.feed(b);
    CHECK(ok && u.cls == 0x0A && u.id == 0x04); }

  // Settings message survives its own parser with the right layout
  { UbxValset v; v.add(0x40520001, 115200).add(0x30210001, 100).add(0x10740002, 0);
    const uint8_t *d = v.finish(); UbxParser u; bool ok = false;
    for (int n = 0; n < v.size(); n++) ok = u.feed(d[n]);
    CHECK(ok && u.length == 4 + 8 + 6 + 5);
    CHECK(u.payload[1] == 1 && u.payload[4] == 0x01 && u.payload[7] == 0x40);
    CHECK(u.payload[8] == 0x00 && u.payload[9] == 0xC2 && u.payload[10] == 0x01); }

  // NAV-PVT with a negative nanosecond part
  { UbxParser u; u.cls = 1; u.id = 7; u.length = 92; memset(u.payload, 0, 128);
    auto put = [&u](int at, int32_t v) { memcpy(u.payload + at, &v, 4); };
    u.payload[4] = 2026 & 255; u.payload[5] = 2026 >> 8;
    u.payload[6] = 12; u.payload[7] = 23; u.payload[8] = 6; u.payload[9] = 33;
    u.payload[10] = 10; u.payload[11] = 3; put(16, -200000000);
    u.payload[20] = 3; u.payload[21] = 1; u.payload[23] = 14;
    put(24, 770000000); put(28, -120000000); put(60, 1240); put(64, 9120000);
    GpsData g;
    CHECK(decodeNavPvt(u, &g) && g.hasTime && g.unixMs == 1798007589800LL);
    CHECK(g.fix == 3 && g.sats == 14 && near(g.course, 91.2f) && fabsf(g.speed - 1.24f) < 1e-4f);
    CHECK(fabs(g.lat + 12) < 1e-9 && fabs(g.lon - 77) < 1e-9);
    u.payload[21] = 0; decodeNavPvt(u, &g); CHECK(g.fix == 0);
    u.length = 80; CHECK(!decodeNavPvt(u, &g)); }

  { GpsSimulator sim; SimControl c; UbxParser u; GpsData g;
    uint32_t t = 5000; int pvt = 0; bool acked = false;
    auto run = [&](int ms) {
      pvt = 0; acked = false;
      for (int n = 0; n < ms; n += 5) {
        t += 5;
        sim.tick(t, c);
        while (sim.available()) {
          if (!u.feed(sim.read())) continue;
          if (u.cls == 5 && u.id == 1) acked = true;
          if (decodeNavPvt(u, &g)) pvt++;
        }
      }
    };
    auto setup = [&] {
      UbxValset v; v.add(0x10740001, 1).add(0x10740002, 0).add(0x20910007, 1).add(0x30210001, 100).add(0x30210002, 1);
      const uint8_t *d = v.finish(); sim.write(d, v.size());
    };
    auto fast = [&] {
      UbxValset v; v.add(0x40520001, 115200);
      const uint8_t *d = v.finish(); sim.write(d, v.size());
    };
    sim.setPortBaud(115200); setup(); run(500); CHECK(!acked && pvt == 0);  // wrong speed
    sim.setPortBaud(38400); setup(); run(100); CHECK(acked);
    fast(); run(500); CHECK(pvt == 0);  // it has moved to 115200
    sim.setPortBaud(115200); run(1000); CHECK(pvt >= 9 && pvt <= 11 && g.fix == 0);
    run(10000); CHECK(g.fix == 3 && g.sats == 14 && g.hasTime);
    c.mode = SimControl::kFixed; c.speed = 2; c.angle = 90;
    const double lon = g.lon; run(10000);
    CHECK(near(g.course, 90, 2) && fabsf(g.speed - 2) < 0.1f);
    CHECK(fabs((g.lon - lon) * 111320 * cos(12 * kDegToRad) - 20) < 0.5);
    c.mode = SimControl::kFollow; c.baseHeading = 355; c.angle = 8; run(500);
    CHECK(near(g.course, 3, 2));
    c.fix = 0; run(300); CHECK(g.fix == 0);
    c.plugged = false; run(500); CHECK(pvt == 0);
    c.plugged = true; run(500); CHECK(pvt == 0);  // settings lost with power
    sim.setPortBaud(38400); setup(); run(500); CHECK(acked && pvt > 0);

    // T10 on the bench: learn from a simulated course, turning by hand
    c = SimControl(); c.mode = SimControl::kFollow; c.angle = 3;
    run(11000); OffsetLearner l; R last = R::kNone;
    for (int leg = 0; leg < 6; leg++) {
      c.baseHeading = leg % 2 ? 265 : 80;
      for (int n = 0; n < 250; n++) { run(100); l.update(t, g.fix == 3, c.baseHeading, g.course, 11); }
      last = l.update(t, false, 0, 0, 11);
    }
    CHECK(last == R::kUpdated && near(l.candidate(), 3, 0.5f)); }

  printf(failures ? "%d FAILED\n" : "all tests passed\n", failures);
  return failures != 0;
}
