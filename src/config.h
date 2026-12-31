// All pins and tuning values in one place.
// Pins are the wiring of the robot. Values marked TUNE must be checked on the bench.
#pragma once
#include <stdint.h>

namespace cfg {

// ---------------------------------------------------------------- pins
constexpr uint8_t PIN_ENA = 5, PIN_IN1 = 8, PIN_IN2 = 9;    // left motors
constexpr uint8_t PIN_ENB = 6, PIN_IN3 = 10, PIN_IN4 = 11;  // right motors
constexpr uint8_t PIN_RELAY = 3;                            // pump relay
constexpr uint8_t PIN_SERVO = 4;                            // nozzle servo
constexpr uint8_t PIN_LED = 13;                             // on-board status LED
// Flame sensors: left A0, centre A1, right A2 (see main.cpp)
constexpr bool RELAY_ACTIVE_LOW = true;

// ---------------------------------------------------------------- sensing
constexpr uint16_t MAINS_HZ = 50;               // 50 or 60. Lamps ripple at twice this.
constexpr uint8_t SAMPLES_PER_FRAME = 4;        // spread over one ripple period
constexpr uint32_t SAMPLE_US = 1000000UL / (2UL * MAINS_HZ) / SAMPLES_PER_FRAME;
constexpr uint16_t CALIBRATE_MS = 1500;         // ambient light is measured at start
constexpr int16_t AMBIENT_MAX = 350;            // highest room light that is accepted as normal
constexpr int16_t AMBIENT_DEFAULT = 60;         // used when a flame is already in view at start

constexpr int16_t DETECT_RISE = 90;             // TUNE  counts above ambient: possible flame
constexpr int16_t LOST_RISE = 50;               // below this the flame is no longer visible
constexpr int16_t OUT_RISE = 40;                // below this the flame is treated as out
constexpr int16_t STOP_RISE = 600;              // TUNE  reading at the wanted spray distance
constexpr int16_t CLOSER_MAX_RISE = 740;        // never step closer above this

// Total light including ambient (0..1023). The sensor output flattens near the top.
constexpr int16_t HOT_LEVEL = 890;              // too close: back away
constexpr int16_t FLICKER_MAX_LEVEL = 680;      // above this flicker is hidden, brightness is used instead

// ---------------------------------------------------------------- confirmation
// A flame flickers, a lamp does not. Both limits must be passed.
constexpr uint8_t FLICKER_MIN_PCT = 2;          // TUNE  % of the light. 0 = accept steady light as fire
constexpr uint8_t FLICKER_MIN_COUNTS = 4;       // TUNE  ADC counts, well above the sensor noise
constexpr uint16_t CONFIRM_SCORE = 120;         // evidence needed before the robot reacts
constexpr uint16_t CONFIRM_TIMEOUT_MS = 2000;

// ---------------------------------------------------------------- driving
constexpr int16_t TURN_PWM = 200;
constexpr uint16_t TURN_90_MS = 320;            // TUNE  time for about 90 degrees at TURN_PWM
constexpr int16_t SEARCH_PWM = 200;
constexpr uint16_t SEARCH_FORWARD_MS = 450;
constexpr uint8_t SEARCH_MAX_LEGS = 6;          // longest side of the growing search square, in steps
constexpr int16_t APPROACH_FAST_PWM = 200;
constexpr int16_t APPROACH_SLOW_PWM = 140;      // TUNE  slowest speed that still moves the robot
constexpr int16_t STEER_KP = 70;                // steering per 100 % bearing error
constexpr int16_t STEER_KD = 30;
constexpr uint16_t BRAKE_MS = 70;
constexpr uint16_t SETTLE_MS = 180;             // stand still before trusting a reading
constexpr uint16_t LOOK_MS = 450;               // time to measure the flicker bearing
constexpr uint16_t APPROACH_LIMIT_MS = 7000;
constexpr uint16_t NO_PROGRESS_MS = 1500;
constexpr uint16_t STEP_CLOSER_MS = 300;
constexpr uint16_t STEP_BACK_MS = 220;

constexpr int16_t MIXED_LIGHT_DEG = 7;          // brightness and flicker bearings disagree: a lamp is in view
constexpr uint16_t MIXED_LEG_MS = 550;

// ---------------------------------------------------------------- nozzle
constexpr int16_t SERVO_CENTER = 90, SERVO_MIN = 20, SERVO_MAX = 160;
constexpr int8_t SERVO_RIGHT_SIGN = +1;         // +1: larger angle points right. -1 if mirrored
// Bearing scale. The exact value depends on how far the outer sensors point outwards:
//   10 deg -> 100   15 deg -> 69   20 deg -> 55   30 deg -> 43   (60 degree sensor modules)
// 75 worked for all of these in simulation, because the robot measures again after each turn.
// Check it in bench mode: a candle 20 degrees to the right should read about deg=20.
constexpr int16_t BEARING_TO_DEG = 75;          // TUNE
constexpr int16_t ALIGN_OK_DEG = 5;
constexpr uint8_t ALIGN_MAX_TURNS = 5;
constexpr int16_t SWEEP_START_DEG = 5;          // half width of the first sweep
constexpr int16_t SWEEP_GROW_DEG = 5;           // added when a burst did not help
constexpr int16_t SWEEP_MAX_DEG = 25;

// ---------------------------------------------------------------- water
constexpr uint16_t AIM_MS = 200;                // servo travel time before the pump starts
constexpr uint16_t BURST_MS = 1600;             // longest single burst
constexpr uint16_t SOAK_MS = 500;               // keep wetting after the flame disappears
constexpr uint16_t ASSESS_MS = 650;             // pump off, look again
constexpr uint16_t VERIFY_MS = 1000;            // must stay dark this long
constexpr uint16_t WATCH_MS = 6000;             // guard against re-ignition
constexpr uint16_t PUMP_BUDGET_MS = 25000;      // TUNE  total pump time the tank allows
constexpr uint8_t MAX_FAILED_BURSTS = 8;
constexpr uint16_t PUMP_HARD_LIMIT_MS = 2500;   // independent cut-off in main.cpp

}  // namespace cfg
