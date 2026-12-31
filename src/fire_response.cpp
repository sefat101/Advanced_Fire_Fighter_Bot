#include "fire_response.h"

#include "config.h"

using namespace cfg;

static int16_t clampI(int32_t v, int16_t lo, int16_t hi) {
  return v < lo ? lo : (v > hi ? hi : (int16_t)v);
}
static int16_t absI(int16_t v) { return v < 0 ? -v : v; }

const char* stateName(State s) {
  switch (s) {
    case State::CALIBRATE: return "CALIBRATE";
    case State::SEARCH: return "SEARCH";
    case State::CONFIRM: return "CONFIRM";
    case State::ALIGN: return "ALIGN";
    case State::APPROACH: return "APPROACH";
    case State::REACQUIRE: return "REACQUIRE";
    case State::SUPPRESS: return "SUPPRESS";
    case State::ASSESS: return "ASSESS";
    case State::REPOSITION: return "REPOSITION";
    case State::VERIFY: return "VERIFY";
    case State::WATCH: return "WATCH";
    case State::SAFE_STOP: return "SAFE_STOP";
  }
  return "?";
}

void FireResponse::begin(uint32_t now) {
  now_ = last_ = now;
  sense_.setCalibrating(true);
  enter(State::CALIBRATE);
}

void FireResponse::enter(State s) {
  const bool fromDriving = state_ == State::APPROACH;
  state_ = s;
  since_ = phaseAt_ = now_;
  phase_ = hits_ = turns_ = 0;
  dark_ = stepped_ = false;
  cmd_.pump = false;                       // only SUPPRESS turns it on again
  sense_.setTracking(s == State::SEARCH);
  stop();

  switch (s) {
    case State::SEARCH:
      cmd_.nozzle = SERVO_CENTER;
      failed_ = noGain_ = backs_ = 0;
      halfWidth_ = SWEEP_START_DEG;
      break;
    case State::CONFIRM:
      score_ = 0;
      break;
    case State::APPROACH:
      cmd_.nozzle = SERVO_CENTER;
      lastBearing_ = sense_.bearing();
      bestRise_ = sense_.peak();
      bestAt_ = seenAt_ = now_;
      break;
    case State::SUPPRESS:
      riseBefore_ = sense_.peak();
      flickerBefore_ = sense_.flickerCounts();
      // The flicker bearing is only valid if it was measured standing still.
      aim(fromDriving ? sense_.bearingDeg() : sense_.flickerBearingDeg());
      sweep_ = 0;
      break;
    default:
      break;
  }
}

void FireResponse::drive(int16_t l, int16_t r) {
  cmd_.left = clampI(l, -255, 255);
  cmd_.right = clampI(r, -255, 255);
  cmd_.brake = false;
}

void FireResponse::stop() {
  cmd_.left = cmd_.right = 0;
  cmd_.brake = true;
}

void FireResponse::aim(int16_t deg) {
  aimDeg_ = deg;
  cmd_.nozzle = clampI((int32_t)SERVO_CENTER + SERVO_RIGHT_SIGN * deg, SERVO_MIN, SERVO_MAX);
}

const Command& FireResponse::update(uint32_t now) {
  now_ = now;
  if (cmd_.pump) pumpUsedMs_ += now_ - last_;
  last_ = now_;

  // The water limit is checked in every state, before anything else.
  if (pumpUsedMs_ >= PUMP_BUDGET_MS && state_ != State::SAFE_STOP) enter(State::SAFE_STOP);

  switch (state_) {
    case State::CALIBRATE:
      if (inState() >= CALIBRATE_MS) {
        sense_.finishCalibration();
        enter(State::SEARCH);
      }
      break;
    case State::SEARCH: search(); break;
    case State::CONFIRM: confirm(); break;
    case State::ALIGN: align(); break;
    case State::APPROACH: approach(); break;
    case State::REACQUIRE: reacquire(); break;
    case State::SUPPRESS: suppress(); break;
    case State::ASSESS: assess(); break;
    case State::REPOSITION: reposition(); break;
    case State::VERIFY: verify(); break;
    case State::WATCH: watch(); break;
    case State::SAFE_STOP: stop(); break;
  }
  return cmd_;
}

// Look left, right and back to centre, then move on along a square that grows with every
// second side (an expanding square search). The sensors are read the whole time, so a flame
// is noticed during a turn and not only when the robot has stopped.
void FireResponse::search() {
  hits_ = sense_.peakNow() >= DETECT_RISE ? hits_ + 1 : 0;
  if (hits_ >= 3) {
    if (absI(sense_.bearing()) > 5) side_ = sense_.bearing() > 0 ? 1 : -1;
    enter(State::CONFIRM);
    return;
  }

  const uint32_t t = now_ - phaseAt_;
  uint16_t length = 0;
  switch (phase_) {
    case 0: length = TURN_90_MS; drive(-TURN_PWM, TURN_PWM); break;
    case 1: length = SETTLE_MS; stop(); break;
    case 2: length = 2 * TURN_90_MS; drive(TURN_PWM, -TURN_PWM); break;
    case 3: length = SETTLE_MS; stop(); break;
    case 4: length = TURN_90_MS; drive(-TURN_PWM, TURN_PWM); break;
    case 5: length = SETTLE_MS; stop(); break;
    case 6: length = SEARCH_FORWARD_MS; drive(SEARCH_PWM, SEARCH_PWM); break;
    case 7:  // end of one side of the square
      length = legs_ + 1 >= sideLegs_ ? TURN_90_MS : 0;
      drive(TURN_PWM, -TURN_PWM);
      break;
  }
  if (t >= length) {
    if (++phase_ > 7) {
      phase_ = 0;
      if (++legs_ >= sideLegs_) {
        legs_ = 0;
        secondSide_ = !secondSide_;
        if (!secondSide_ && sideLegs_ < SEARCH_MAX_LEGS) sideLegs_++;
      }
    }
    phaseAt_ = now_;
  }
}

// Stand still and collect evidence. Bright light counts a little, bright light that
// flickers counts three times as much, and darkness takes evidence away.
void FireResponse::confirm() {
  if (phase_ == 0) {  // first let the wheels stop: movement also makes the light vary
    if (inState() < SETTLE_MS) return;
    sense_.restartFlicker();
    phase_ = 1;
  }
  const int16_t p = sense_.peak();
  if (p < DETECT_RISE / 2) {
    score_ -= 3;
  } else if (p >= DETECT_RISE && sense_.hasFlicker()) {
    score_ += 3;
  }
  if (score_ >= (int16_t)CONFIRM_SCORE) {
    enter(State::ALIGN);
    return;
  }
  if (score_ <= -45) {  // the turn carried the sensors past it: look back
    enter(State::REACQUIRE);
    return;
  }
  if (inState() >= CONFIRM_TIMEOUT_MS) {
    if (p >= DETECT_RISE) {  // bright but steady: a lamp or sunlight
      rejected_++;
      sense_.absorb();
    }
    enter(State::SEARCH);
  }
}

// Turn towards the flame in short pulses. The length of each pulse is proportional to
// the remaining angle, and the angle is measured again after every pulse.
// Returns true when the robot faces the flame. Used by ALIGN and REPOSITION.
bool FireResponse::faceFlame() {
  const uint32_t t = now_ - phaseAt_;
  switch (phase_) {
    case 0:  // wheels stop
      if (t < SETTLE_MS) return false;
      if (sense_.peak() < LOST_RISE) { enter(State::REACQUIRE); return false; }
      sense_.restartFlicker();
      phase_ = 1;
      phaseAt_ = now_;
      return false;
    case 1: {  // measure from the flickering part of the light
      if (t < LOOK_MS) return false;
      const int16_t deg = sense_.flickerBearingDeg();
      mixedLight_ = absI(deg - sense_.bearingDeg()) > MIXED_LIGHT_DEG;
      if (absI(deg) > 3) side_ = deg > 0 ? 1 : -1;
      if (absI(deg) <= ALIGN_OK_DEG || turns_ >= ALIGN_MAX_TURNS) return true;
      turnMs_ = (uint16_t)((uint32_t)absI(deg) * TURN_90_MS / 90);
      if (turnMs_ < 40) turnMs_ = 40;
      drive(side_ * TURN_PWM, -side_ * TURN_PWM);
      turns_++;
      phase_ = 2;
      phaseAt_ = now_;
      return false;
    }
    default:  // turning
      if (t >= turnMs_) {
        stop();
        phase_ = 0;
        phaseAt_ = now_;
      }
      return false;
  }
}

void FireResponse::align() {
  if (turns_ == 0 && phase_ == 1 && sense_.level() >= HOT_LEVEL) {  // started too close
    stepDir_ = -1;
    enter(State::REPOSITION);
    return;
  }
  if (faceFlame()) enter(sense_.peak() >= STOP_RISE ? State::SUPPRESS : State::APPROACH);
}

// Drive to the spray distance. Steering follows the bearing, speed drops as the light grows.
void FireResponse::approach() {
  const int16_t p = sense_.peak();
  if (p >= LOST_RISE) seenAt_ = now_;
  if (now_ - seenAt_ > 300) { enter(State::REACQUIRE); return; }

  if (sense_.level() >= HOT_LEVEL) { stepDir_ = -1; enter(State::REPOSITION); return; }
  if (p >= STOP_RISE) {
    if (++hits_ >= 5) { enter(mixedLight_ ? State::ALIGN : State::SUPPRESS); return; }
  } else {
    hits_ = 0;
  }

  // Another light is in view and pulls the brightness bearing to one side. Drive a short
  // leg straight ahead, then stop and measure the flicker bearing again.
  if (mixedLight_ && inState() > MIXED_LEG_MS) { enter(State::ALIGN); return; }

  if (p > bestRise_ + bestRise_ / 8) { bestRise_ = p; bestAt_ = now_; }
  if (now_ - bestAt_ > NO_PROGRESS_MS || inState() > APPROACH_LIMIT_MS) {
    enter(State::SUPPRESS);  // small flame or blocked wheels: act from here
    return;
  }

  const int16_t b = mixedLight_ ? 0 : sense_.bearing();
  if (absI(b) > 5) side_ = b > 0 ? 1 : -1;
  const int32_t steer = ((int32_t)STEER_KP * b + (int32_t)STEER_KD * 10 * (b - lastBearing_)) / 100;
  lastBearing_ = b;
  const int16_t base = clampI(APPROACH_FAST_PWM - (int32_t)(APPROACH_FAST_PWM - APPROACH_SLOW_PWM) * p / STOP_RISE,
                              APPROACH_SLOW_PWM, APPROACH_FAST_PWM);
  drive(base + steer, base - steer);
}

// The flame left the view. Look towards the side where it was last seen, then the other side.
void FireResponse::reacquire() {
  hits_ = sense_.peakNow() >= DETECT_RISE ? hits_ + 1 : 0;
  if (hits_ >= 3) { enter(State::CONFIRM); return; }
  const uint32_t t = now_ - phaseAt_;
  uint16_t length = 0;
  switch (phase_) {
    case 0: case 2: length = TURN_90_MS / 3; drive(side_ * TURN_PWM, -side_ * TURN_PWM); break;
    case 1: case 3: length = SETTLE_MS; stop(); break;
    case 4: case 6: case 8: case 10: length = TURN_90_MS / 3; drive(-side_ * TURN_PWM, side_ * TURN_PWM); break;
    case 5: case 7: case 9: case 11: length = SETTLE_MS; stop(); break;
    default: enter(State::SEARCH); return;
  }
  if (t >= length) { phase_++; phaseAt_ = now_; }
}

// One burst. The nozzle sweeps around the measured direction of the flame. The burst ends
// early when the flame disappears, after a short soak.
void FireResponse::suppress() {
  if (inState() < AIM_MS) return;
  cmd_.pump = true;

  if (inState() - AIM_MS >= (uint32_t)(phase_ + 1) * 20) {  // a small step every 20 ms
    phase_++;
    sweep_ += sweepDir_ * 2;
    if (sweep_ >= halfWidth_) { sweep_ = halfWidth_; sweepDir_ = -1; }
    if (sweep_ <= -halfWidth_) { sweep_ = -halfWidth_; sweepDir_ = 1; }
    cmd_.nozzle = clampI((int32_t)SERVO_CENTER + SERVO_RIGHT_SIGN * (aimDeg_ + sweep_), SERVO_MIN, SERVO_MAX);
  }

  if (sense_.peak() < OUT_RISE) {
    if (!dark_) { dark_ = true; darkAt_ = now_; }
    if (now_ - darkAt_ >= SOAK_MS) { enter(State::VERIFY); return; }
  } else {
    dark_ = false;
  }
  if (inState() >= AIM_MS + BURST_MS) enter(State::ASSESS);
}

// Pump off, look again, and choose the next action from what the burst achieved.
void FireResponse::assess() {
  if (phase_ == 0) {
    if (inState() < 150) return;
    sense_.restartFlicker();
    phase_ = 1;
  }
  if (inState() < ASSESS_MS) return;
  const int16_t p = sense_.peak();
  if (p < OUT_RISE) { enter(State::VERIFY); return; }
  // Light is left. It counts as a lamp only if the light became weaker, is steady now, and
  // the flicker fell to a third. Anything less could be a calm flame.
  if (!sense_.hasFlicker() && p <= riseBefore_ - OUT_RISE && sense_.flickerCounts() * 3 <= flickerBefore_) {
    sense_.absorb();
    enter(State::VERIFY);
    return;
  }
  if (p <= riseBefore_ - riseBefore_ / 5) {  // at least 20 % weaker: it works, continue
    noGain_ = 0;
    enter(State::SUPPRESS);
    return;
  }
  failed_++;
  noGain_++;
  halfWidth_ = clampI(halfWidth_ + SWEEP_GROW_DEG, SWEEP_START_DEG, SWEEP_MAX_DEG);
  if (failed_ >= MAX_FAILED_BURSTS) { enter(State::SAFE_STOP); return; }
  if (sense_.level() >= HOT_LEVEL) { stepDir_ = -1; enter(State::REPOSITION); return; }
  if (noGain_ >= 2) {  // the water misses: change the distance and measure the direction again
    noGain_ = 0;
    halfWidth_ = SWEEP_START_DEG;
    stepDir_ = p < CLOSER_MAX_RISE ? 1 : -1;
    enter(State::REPOSITION);
    return;
  }
  enter(State::SUPPRESS);
}

// One short step forwards or backwards, then turn to face the flame again.
void FireResponse::reposition() {
  if (!stepped_) {
    drive(stepDir_ * SEARCH_PWM, stepDir_ * SEARCH_PWM);
    if (inState() < (stepDir_ > 0 ? STEP_CLOSER_MS : STEP_BACK_MS)) return;
    stop();
    stepped_ = true;
    phaseAt_ = now_;
    return;
  }
  if (stepDir_ < 0 && turns_ == 0 && phase_ == 1 && sense_.level() >= HOT_LEVEL && backs_ < 4) {
    backs_++;
    stepped_ = false;  // still too close: another step back
    since_ = now_;
    phase_ = 0;
    return;
  }
  if (faceFlame()) enter(State::SUPPRESS);
}

// The flame must stay dark for a full second before it counts as out.
void FireResponse::verify() {
  if (sense_.peak() >= LOST_RISE) { enter(State::SUPPRESS); return; }
  if (inState() >= VERIFY_MS) {
    firesOut_++;
    enter(State::WATCH);
  }
}

// Keep the nozzle on the spot. If the fire comes back, spray at once without a new search.
void FireResponse::watch() {
  hits_ = sense_.peak() >= DETECT_RISE / 2 + 20 ? hits_ + 1 : 0;
  if (hits_ >= 8) {
    if (firesOut_) firesOut_--;
    failed_ = noGain_ = 0;
    enter(State::SUPPRESS);
    return;
  }
  if (inState() >= WATCH_MS) enter(State::SEARCH);
}
