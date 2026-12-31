// Turns three raw flame-sensor readings into: how strong, which direction, and
// whether the light behaves like a flame. No Arduino calls, so it runs in PC tests.
//
// Direction is measured in two ways:
//   bearing()         from the brightness of each sensor. Fast, usable while driving.
//   flickerBearing()  only from the part of the light that flickers. A steady lamp in the
//                     same view adds nothing to it. Needs the robot to stand still.
#pragma once
#include <stdint.h>

class FlameSense {
 public:
  enum Channel : uint8_t { LEFT = 0, CENTER = 1, RIGHT = 2 };

  void reset();

  // Give one raw ADC reading (0..1023) per channel. Returns true when a frame is complete.
  bool addSample(const uint16_t raw[3]);

  // Ambient learning. Call finishCalibration() once at the end of the start-up period.
  void setCalibrating(bool on) { calibrating_ = on; }  // the robot must stand still
  void finishCalibration();
  void setTracking(bool on) { tracking_ = on; }  // slow ambient tracking while searching
  void absorb();                                 // accept the present light as ambient

  int16_t rise(uint8_t ch) const { return rise_[ch]; }  // smoothed, above ambient
  int16_t peak() const;                                 // strongest channel, smoothed
  int16_t peakNow() const;                              // strongest channel, last frame only
  int16_t level() const;                                // strongest channel including ambient
  int16_t bearing() const;                              // -100 (left) .. +100 (right)
  int16_t bearingDeg() const;

  // Flicker. Call restartFlicker() once the robot stands still.
  void restartFlicker();
  bool flickerReady() const;
  uint8_t flickerPct() const;                           // variation at flame speed, % of level
  int16_t flickerCounts() const { return (int16_t)(acQ_ / 64); }  // the same in ADC counts
  bool hasFlicker() const;                              // strong enough to be a flame
  int16_t flickerBearing() const;                       // falls back to bearing() if there is none
  int16_t flickerBearingDeg() const;
  int16_t ambient(uint8_t ch) const { return (int16_t)(ambientQ_[ch] >> 6); }

 private:
  uint16_t sum_[3] = {0, 0, 0};
  uint8_t count_ = 0;
  int16_t frame_[3] = {0, 0, 0};     // light strength of the last frame, 0..1023
  int32_t ambientQ_[3] = {0, 0, 0};  // x64
  int32_t smoothQ_[3] = {0, 0, 0};   // x16
  int16_t rise_[3] = {0, 0, 0};
  int32_t calSum_[3] = {0, 0, 0};    // start-up average
  uint16_t calFrames_ = 0;
  int32_t slowQ_[3] = {0, 0, 0};     // x64, slow average used by the flicker filter
  int32_t cov_[3] = {0, 0, 0};       // x16, how much each sensor takes part in the flicker
  int32_t acQ_ = 0;                  // x64, average size of the flicker, all sensors together
  uint8_t flickerFrames_ = 0;
  bool calibrating_ = false;
  bool tracking_ = false;
};
