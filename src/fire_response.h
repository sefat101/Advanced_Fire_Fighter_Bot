// Decides what the robot does. One update per sensor frame (10 ms), never waits.
//
//   SEARCH -> CONFIRM -> ALIGN -> APPROACH -> SUPPRESS <-> ASSESS -> VERIFY -> WATCH -> SEARCH
//
#pragma once
#include <stdint.h>

#include "flame_sense.h"

enum class State : uint8_t {
  CALIBRATE, SEARCH, CONFIRM, ALIGN, APPROACH, REACQUIRE,
  SUPPRESS, ASSESS, REPOSITION, VERIFY, WATCH, SAFE_STOP
};
const char* stateName(State s);

struct Command {
  int16_t left = 0, right = 0;  // -255..255
  bool brake = false;           // hold the wheels instead of letting them roll
  bool pump = false;
  int16_t nozzle = 90;
};

class FireResponse {
 public:
  explicit FireResponse(FlameSense& s) : sense_(s) {}
  void begin(uint32_t now);
  const Command& update(uint32_t now);

  State state() const { return state_; }
  uint8_t firesOut() const { return firesOut_; }
  uint8_t rejected() const { return rejected_; }
  uint32_t pumpUsedMs() const { return pumpUsedMs_; }

 private:
  void enter(State s);
  void drive(int16_t l, int16_t r);
  void stop();
  void aim(int16_t deg);

  void search();
  void confirm();
  void align();
  bool faceFlame();
  void approach();
  void reacquire();
  void suppress();
  void assess();
  void reposition();
  void verify();
  void watch();

  uint32_t inState() const { return now_ - since_; }

  FlameSense& sense_;
  Command cmd_;
  State state_ = State::CALIBRATE;
  uint32_t now_ = 0, since_ = 0, last_ = 0;

  uint8_t phase_ = 0, hits_ = 0, turns_ = 0;
  uint8_t legs_ = 0, sideLegs_ = 1;  // expanding square search
  bool secondSide_ = false;
  uint32_t phaseAt_ = 0;
  uint16_t turnMs_ = 0;
  int8_t side_ = 1;                  // where the flame was last seen
  int16_t score_ = 0;
  int16_t lastBearing_ = 0;
  int16_t bestRise_ = 0;
  uint32_t bestAt_ = 0, seenAt_ = 0, darkAt_ = 0;
  bool dark_ = false, stepped_ = false;
  bool mixedLight_ = false;          // a steady light shares the view with the flame

  int16_t aimDeg_ = 0, halfWidth_ = 0, sweep_ = 0;
  int8_t sweepDir_ = 1;
  int16_t riseBefore_ = 0, flickerBefore_ = 0;  // just before the burst
  uint8_t failed_ = 0, noGain_ = 0, backs_ = 0;
  int8_t stepDir_ = 1;
  uint32_t pumpUsedMs_ = 0;
  uint8_t firesOut_ = 0, rejected_ = 0;
};
