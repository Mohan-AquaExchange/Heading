#pragma once

// Angle helpers and GPS offset learning. No Arduino code, so it runs on a PC.
#include <math.h>
#include <stdint.h>

constexpr float kDegToRad = 0.01745329252f;

inline float wrap360(float deg) {
  deg = fmodf(deg, 360.0f);
  if (deg < 0) deg += 360.0f;
  return deg >= 360.0f ? 0.0f : deg;
}

inline float wrap180(float deg) {
  deg = wrap360(deg);
  return deg > 180.0f ? deg - 360.0f : deg;
}

// Rounds to 0.1 degree without ever returning 360.0.
inline float roundHeading(float deg) {
  return wrap360(roundf(wrap360(deg) * 10.0f) / 10.0f);
}

// Clockwise magnetic heading of the sensor's +Y axis. The BNO085 quaternion
// turns sensor axes into a world frame of X east, Y north, Z up.
inline float headingFromQuaternion(float i, float j, float k, float real) {
  const float east = 2.0f * (i * j - real * k);
  const float north = 1.0f - 2.0f * (i * i + k * k);
  return wrap360(atan2f(east, north) / kDegToRad);
}

// F12: averages angles as vectors.
class AngleMean {
 public:
  void reset() { sin_ = cos_ = 0; count_ = 0; }
  void add(float deg) {
    sin_ += sin(deg * static_cast<double>(kDegToRad));
    cos_ += cos(deg * static_cast<double>(kDegToRad));
    count_++;
  }
  float mean() const {
    return static_cast<float>(atan2(sin_, cos_) / kDegToRad);
  }
  // 1 when all angles agree, near 0 when they cancel out.
  float agreement() const {
    return count_ ? static_cast<float>(hypot(sin_, cos_) / count_) : 0.0f;
  }

 private:
  double sin_ = 0, cos_ = 0;
  uint32_t count_ = 0;
};

// C1-C4: learns the mounting offset from pairs of opposite straight runs.
class OffsetLearner {
 public:
  static constexpr uint32_t kMinRunMs = 20000;
  static constexpr float kMaxHeadingChange = 5.0f;
  static constexpr float kPairTolerance = 20.0f;
  static constexpr uint32_t kPairWindowMs = 30UL * 60UL * 1000UL;
  static constexpr int kPairsNeeded = 3;
  static constexpr float kMaxUpdate = 10.0f;

  enum class Result { kNone, kRunStored, kPairStored, kUpdated, kRejected };

  void reset() {
    active_ = false;
    runCount_ = 0;
    pairCount_ = 0;
    pairs_.reset();
  }

  // Call once per GPS reading. usable: C1's validity, fix and speed checks.
  // baseHeading: true heading before the mounting offset is added.
  Result update(uint32_t nowMs, bool usable, float baseHeading, float cog,
                float currentOffset) {
    if (!usable) return finishRun(currentOffset);

    Result result = Result::kNone;
    if (active_ && nowMs - lastMs_ > 1000) result = finishRun(currentOffset);
    if (active_) {
      const float change = wrap180(baseHeading - firstHeading_);
      const float low = fminf(lowChange_, change);
      const float high = fmaxf(highChange_, change);
      if (high - low >= kMaxHeadingChange) {
        result = finishRun(currentOffset);
      } else {
        lowChange_ = low;
        highChange_ = high;
      }
    }
    if (!active_) {
      active_ = true;
      startMs_ = nowMs;
      firstHeading_ = baseHeading;
      lowChange_ = highChange_ = 0;
      headings_.reset();
      differences_.reset();
    }
    lastMs_ = nowMs;
    headings_.add(baseHeading);
    differences_.add(cog - baseHeading);
    return result;
  }

  int pairCount() const { return pairCount_; }
  float candidate() const { return candidate_; }  // after kUpdated/kRejected

 private:
  struct Run {
    float heading;
    float difference;
    uint32_t endMs;
  };
  static constexpr int kMaxRuns = 8;

  void removeRun(int index) {
    for (int n = index; n + 1 < runCount_; n++) runs_[n] = runs_[n + 1];
    runCount_--;
  }

  Result finishRun(float currentOffset) {
    if (!active_) return Result::kNone;
    active_ = false;
    if (lastMs_ - startMs_ < kMinRunMs) return Result::kNone;

    const Run run = {headings_.mean(), differences_.mean(), lastMs_};
    for (int n = runCount_ - 1; n >= 0; n--) {
      if (run.endMs - runs_[n].endMs > kPairWindowMs) removeRun(n);
    }
    for (int n = runCount_ - 1; n >= 0; n--) {
      const float apart = fabsf(wrap180(run.heading - runs_[n].heading));
      if (180.0f - apart > kPairTolerance) continue;
      AngleMean pair;
      pair.add(run.difference);
      pair.add(runs_[n].difference);
      removeRun(n);
      return addPair(pair, currentOffset);
    }
    if (runCount_ == kMaxRuns) removeRun(0);
    runs_[runCount_++] = run;
    return Result::kRunStored;
  }

  Result addPair(const AngleMean &pair, float currentOffset) {
    // Differences near 180 degrees apart have no meaningful average.
    if (pair.agreement() < 0.2f) return Result::kNone;
    pairs_.add(pair.mean());
    if (++pairCount_ < kPairsNeeded) return Result::kPairStored;

    candidate_ = wrap180(pairs_.mean());
    pairs_.reset();
    pairCount_ = 0;
    return fabsf(wrap180(candidate_ - currentOffset)) > kMaxUpdate
               ? Result::kRejected
               : Result::kUpdated;
  }

  bool active_ = false;
  uint32_t startMs_ = 0, lastMs_ = 0;
  float firstHeading_ = 0, lowChange_ = 0, highChange_ = 0;
  AngleMean headings_, differences_, pairs_;
  Run runs_[kMaxRuns] = {};
  int runCount_ = 0;
  int pairCount_ = 0;
  float candidate_ = 0;
};
