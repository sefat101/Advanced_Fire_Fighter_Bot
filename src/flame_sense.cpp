#include "flame_sense.h"

#include "config.h"

static int16_t clip0(int32_t v) { return v < 0 ? 0 : (int16_t)v; }

void FlameSense::reset() { *this = FlameSense(); }

bool FlameSense::addSample(const uint16_t raw[3]) {
  for (uint8_t i = 0; i < 3; i++) sum_[i] += raw[i];
  if (++count_ < cfg::SAMPLES_PER_FRAME) return false;
  count_ = 0;

  // The samples cover one full ripple period of a mains lamp, so the ripple averages out.
  for (uint8_t i = 0; i < 3; i++) {
    frame_[i] = 1023 - (int16_t)(sum_[i] / cfg::SAMPLES_PER_FRAME);  // the module output falls as light rises
    sum_[i] = 0;
  }

  if (calibrating_) {
    for (uint8_t i = 0; i < 3; i++) calSum_[i] += frame_[i];
    calFrames_++;
  }

  for (uint8_t i = 0; i < 3; i++) {
    const int32_t frameQ = (int32_t)frame_[i] << 6;
    if (frameQ < ambientQ_[i]) {
      ambientQ_[i] += (frameQ - ambientQ_[i]) / 64;    // it got darker: follow within a second
    } else if (tracking_ && frame_[i] - ambient(i) < cfg::DETECT_RISE / 2) {
      ambientQ_[i] += (frameQ - ambientQ_[i]) / 1024;  // slow daylight change: follow in about 10 s
    }
    const int32_t riseQ = (int32_t)(frame_[i] - ambient(i)) << 4;
    smoothQ_[i] += (riseQ - smoothQ_[i]) / 8;          // about 80 ms
    rise_[i] = clip0(smoothQ_[i] >> 4);
  }

  // Flicker. Each sensor's slow part (below about 1 Hz) is removed. What is left is compared
  // with the same signal summed over all sensors. A flame makes the sensors that see it move
  // together, in proportion to how well they see it. A steady lamp makes none of them move.
  int32_t d[3], all = 0;
  for (uint8_t i = 0; i < 3; i++) {
    const int32_t xQ = (int32_t)frame_[i] << 6;
    if (flickerFrames_ == 0) { slowQ_[i] = xQ; cov_[i] = 0; }
    slowQ_[i] += (xQ - slowQ_[i]) / 16;
    d[i] = (xQ - slowQ_[i]) / 16;  // x4
    all += d[i];
  }
  if (flickerFrames_ == 0) acQ_ = 0;
  for (uint8_t i = 0; i < 3; i++) cov_[i] += (d[i] * all - cov_[i]) / 32;  // about 0.3 s
  acQ_ += ((all < 0 ? -all : all) * 16 - acQ_) / 32;
  if (flickerFrames_ < 255) flickerFrames_++;
  return true;
}

void FlameSense::finishCalibration() {
  // Ambient is still zero here, so flickerPct() describes all the light in the room.
  const bool flameInView = cfg::FLICKER_MIN_PCT != 0 && peak() >= cfg::DETECT_RISE && hasFlicker();
  calibrating_ = false;
  for (uint8_t i = 0; i < 3; i++) {
    int32_t mean = calFrames_ ? calSum_[i] / calFrames_ : 0;
    const int16_t limit = flameInView ? cfg::AMBIENT_DEFAULT : cfg::AMBIENT_MAX;
    if (mean > limit) mean = limit;
    ambientQ_[i] = mean << 6;
    smoothQ_[i] = 0;
    rise_[i] = 0;
    calSum_[i] = 0;
  }
  calFrames_ = 0;
  restartFlicker();
}

void FlameSense::absorb() {
  for (uint8_t i = 0; i < 3; i++) {
    ambientQ_[i] = (int32_t)frame_[i] << 6;
    smoothQ_[i] = 0;
    rise_[i] = 0;
  }
}

int16_t FlameSense::peak() const {
  int16_t p = rise_[0];
  if (rise_[1] > p) p = rise_[1];
  if (rise_[2] > p) p = rise_[2];
  return p;
}

int16_t FlameSense::level() const {
  int16_t top = 0;
  for (uint8_t i = 0; i < 3; i++) {
    const int16_t v = rise_[i] + ambient(i);
    if (v > top) top = v;
  }
  return top;
}

int16_t FlameSense::peakNow() const {
  int16_t p = 0;
  for (uint8_t i = 0; i < 3; i++) {
    const int16_t r = frame_[i] - ambient(i);
    if (r > p) p = r;
  }
  return p;
}

int16_t FlameSense::bearing() const {
  const int32_t sum = (int32_t)rise_[LEFT] + rise_[CENTER] + rise_[RIGHT];
  if (sum < cfg::OUT_RISE) return 0;
  return (int16_t)(((int32_t)rise_[RIGHT] - rise_[LEFT]) * 100 / sum);
}

int16_t FlameSense::bearingDeg() const {
  return (int16_t)((int32_t)bearing() * cfg::BEARING_TO_DEG / 100);
}

void FlameSense::restartFlicker() { flickerFrames_ = 0; }

bool FlameSense::flickerReady() const { return flickerFrames_ >= 40; }

uint8_t FlameSense::flickerPct() const {
  const int32_t level = (int32_t)rise_[LEFT] + rise_[CENTER] + rise_[RIGHT];
  if (!flickerReady() || level < cfg::LOST_RISE) return 0;
  const int32_t pct = (acQ_ * 100 / 64) / level;
  return pct > 100 ? 100 : (uint8_t)pct;
}

bool FlameSense::hasFlicker() const {
  if (cfg::FLICKER_MIN_PCT == 0 || level() >= cfg::HOT_LEVEL) return true;  // too bright to judge: assume fire
  return flickerPct() >= cfg::FLICKER_MIN_PCT && acQ_ >= (int32_t)cfg::FLICKER_MIN_COUNTS * 64;
}

int16_t FlameSense::flickerBearing() const {
  int32_t sum = cov_[LEFT] + cov_[CENTER] + cov_[RIGHT];
  if (sum < 1) sum = 1;
  if (!flickerReady() || level() > cfg::FLICKER_MAX_LEVEL || acQ_ < (int32_t)cfg::FLICKER_MIN_COUNTS * 48) return bearing();
  int32_t diff = cov_[RIGHT] - cov_[LEFT];
  while (diff > 10000000L || diff < -10000000L) { diff /= 16; sum /= 16; }  // keep x100 inside 32 bits
  if (sum < 1) sum = 1;
  const int32_t b = diff * 100 / sum;
  return b > 100 ? 100 : (b < -100 ? -100 : (int16_t)b);
}

int16_t FlameSense::flickerBearingDeg() const {
  return (int16_t)((int32_t)flickerBearing() * cfg::BEARING_TO_DEG / 100);
}
