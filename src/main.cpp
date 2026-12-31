// Advanced Fire Fighter Bot: hardware layer.
// Reads the sensors on time, lets FireResponse decide, and drives the outputs.
#include <Arduino.h>
#include <Servo.h>
#ifdef __AVR__
#include <avr/wdt.h>
#endif

#include "config.h"
#include "fire_response.h"
#include "flame_sense.h"

// 1 = sensors and serial output only. Motors, servo and pump stay off. Use it to tune config.h.
#ifndef BENCH_MODE
#define BENCH_MODE 0
#endif

static FlameSense sense;
static FireResponse response(sense);
static Servo nozzle;

static void setPump(bool on) {
  digitalWrite(cfg::PIN_RELAY, on != cfg::RELAY_ACTIVE_LOW ? HIGH : LOW);
}

#if !BENCH_MODE
// L298N: enable high with both inputs equal holds the motor (fast stop).
// Enable low lets it roll.
static void setSide(uint8_t en, uint8_t inA, uint8_t inB, int16_t v, bool hold) {
  digitalWrite(inA, v > 0 ? HIGH : LOW);
  digitalWrite(inB, v < 0 ? HIGH : LOW);
  analogWrite(en, v != 0 ? abs(v) : (hold ? 255 : 0));
}

static void applyMotors(const Command& c, uint32_t now) {
  static bool wasMoving = false;
  static uint32_t stoppedAt = 0;
  const bool moving = c.left || c.right;
  if (wasMoving && !moving) stoppedAt = now;
  wasMoving = moving;
  const bool hold = c.brake && now - stoppedAt < cfg::BRAKE_MS;
  setSide(cfg::PIN_ENA, cfg::PIN_IN1, cfg::PIN_IN2, c.left, hold);
  setSide(cfg::PIN_ENB, cfg::PIN_IN3, cfg::PIN_IN4, c.right, hold);
}

// A second, independent limit: whatever the state machine asks for, the pump never runs
// longer than PUMP_HARD_LIMIT_MS without a pause.
static void applyPump(bool want, uint32_t now) {
  static bool on = false, locked = false;
  static uint32_t onSince = 0;
  if (!want) locked = false;
  if (want && !on && !locked) { on = true; onSince = now; }
  if (on && now - onSince >= cfg::PUMP_HARD_LIMIT_MS) { on = false; locked = true; }
  if (!want) on = false;
  setPump(on);
}
#endif

static void updateLed(uint32_t now) {
  uint16_t period = 1000;                                                    // slow: searching
  if (response.state() == State::SAFE_STOP) period = 150;                    // fast: needs a person
  else if (response.state() != State::SEARCH && response.state() != State::CALIBRATE) period = 400;
  digitalWrite(cfg::PIN_LED, (now / (period / 2)) & 1);
}

static void report(uint32_t now) {
  static uint32_t at = 0;
  if (now - at < 200) return;
  at = now;
  Serial.print(stateName(response.state()));
  Serial.print(F(",L="));  Serial.print(sense.rise(FlameSense::LEFT));
  Serial.print(F(",C="));  Serial.print(sense.rise(FlameSense::CENTER));
  Serial.print(F(",R="));  Serial.print(sense.rise(FlameSense::RIGHT));
  Serial.print(F(",deg=")); Serial.print(sense.bearingDeg());
  Serial.print(F(",fdeg=")); Serial.print(sense.flickerBearingDeg());
  Serial.print(F(",flick=")); Serial.print(sense.flickerPct());
  Serial.print(F(",pump_ms=")); Serial.print(response.pumpUsedMs());
  Serial.print(F(",out=")); Serial.println(response.firesOut());
}

void setup() {
  setPump(false);                     // level first, direction second: the relay never sees "on"
  pinMode(cfg::PIN_RELAY, OUTPUT);

  const uint8_t outs[] = {cfg::PIN_ENA, cfg::PIN_IN1, cfg::PIN_IN2, cfg::PIN_ENB,
                          cfg::PIN_IN3, cfg::PIN_IN4, cfg::PIN_LED};
  for (uint8_t i = 0; i < sizeof(outs); i++) pinMode(outs[i], OUTPUT);

  Serial.begin(115200);
#if !BENCH_MODE
  nozzle.attach(cfg::PIN_SERVO);
  nozzle.write(cfg::SERVO_CENTER);
#endif
  response.begin(millis());
#ifdef __AVR__
  wdt_enable(WDTO_500MS);             // a hang resets the board, and the pump goes off
#endif
}

void loop() {
#ifdef __AVR__
  wdt_reset();
#endif
  static uint32_t nextSample = 0;
  const uint32_t us = micros();
  if ((int32_t)(us - nextSample) < 0) return;
  nextSample += cfg::SAMPLE_US;
  if ((int32_t)(us - nextSample) > 20000) nextSample = us + cfg::SAMPLE_US;  // recover after a long gap

  const uint16_t raw[3] = {(uint16_t)analogRead(A0), (uint16_t)analogRead(A1), (uint16_t)analogRead(A2)};
  if (!sense.addSample(raw)) return;

  const uint32_t now = millis();
  const Command& c = response.update(now);
#if !BENCH_MODE
  static int16_t lastNozzle = -1;
  applyMotors(c, now);
  applyPump(c.pump, now);
  if (c.nozzle != lastNozzle) { nozzle.write(c.nozzle); lastNozzle = c.nozzle; }
#else
  (void)c;
#endif
  updateLed(now);
  report(now);
}
