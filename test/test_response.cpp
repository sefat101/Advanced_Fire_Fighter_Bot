// PC tests for the sensing and decision code. No Arduino needed:
//   g++ -std=c++11 -Isrc test/test_response.cpp src/flame_sense.cpp src/fire_response.cpp -o run_tests && ./run_tests
#include <cmath>
#include <cstdio>
#include <functional>

#include "config.h"
#include "fire_response.h"
#include "flame_sense.h"

static int failures = 0;
#define CHECK(cond, text)                                   \
  do {                                                      \
    if (!(cond)) failures++;                                \
    printf("  %s  %s\n", (cond) ? "ok  " : "FAIL", text);  \
  } while (0)

static const double PI = 3.14159265358979;

// Light sources in front of three sensors that point 15 degrees left, ahead and 15 degrees right.
struct Scene {
  double flame = 0, flameDeg = 0;  // brightness in ADC counts, direction (right positive)
  double depth = 0.15;             // how strongly the flame flickers
  double lamp = 0, lampDeg = 0;    // mains lamp, ripples at 100 Hz
  double ambient = 40;

  uint16_t raw(int ch, double t) const {
    auto lobe = [&](double deg) { const double a = deg - (ch - 1) * 15; return exp(-a * a / (2 * 25.5 * 25.5)); };
    double s = ambient;
    s += flame * (1 + depth * (0.7 * sin(2 * PI * 2.7 * t) + 0.4 * sin(2 * PI * 6.3 * t))) * lobe(flameDeg);
    s += lamp * (1 + 0.3 * sin(2 * PI * 100 * t)) * lobe(lampDeg);
    if (s > 1010) s = 1010;
    return (uint16_t)(1023 - s);
  }
};

struct Bench {
  Scene scene;
  FlameSense sense;
  FireResponse robot{sense};
  double t = 0;
  bool pumpWhileMoving = false, pumpOutsideSuppress = false;
  double pumpRun = 0, longestPumpRun = 0;

  Bench() { robot.begin(0); }

  void run(double seconds, std::function<void(const Command&)> each = nullptr) {
    const double end = t + seconds;
    while (t < end) {
      const uint16_t raw[3] = {scene.raw(0, t), scene.raw(1, t), scene.raw(2, t)};
      t += cfg::SAMPLE_US / 1e6;
      if (!sense.addSample(raw)) continue;
      const Command& c = robot.update((uint32_t)(t * 1000));
      if (c.pump && (c.left || c.right)) pumpWhileMoving = true;
      if (c.pump && robot.state() != State::SUPPRESS) pumpOutsideSuppress = true;
      pumpRun = c.pump ? pumpRun + 0.01 : 0;
      if (pumpRun > longestPumpRun) longestPumpRun = pumpRun;
      if (each) each(c);
    }
  }
  bool runUntil(State s, double limit) {
    const double end = t + limit;
    while (t < end) { run(0.01); if (robot.state() == s) return true; }
    return false;
  }
};

int main() {
  printf("A steady lamp is not treated as fire\n");
  {
    Bench b;
    b.run(2);
    b.scene.lamp = 400;
    b.run(60);
    CHECK(b.robot.pumpUsedMs() == 0, "pump stays off for 60 s");
    CHECK(b.robot.rejected() > 0, "the lamp was examined and rejected");
  }

  printf("A flame that is already burning at power-on is found\n");
  {
    Bench b;
    b.scene.flame = 600;
    CHECK(b.runUntil(State::SUPPRESS, 8), "reaches SUPPRESS within 8 s");
  }

  printf("Direction with a lamp in the same view (flame at -25, lamp at +35 degrees)\n");
  {
    FlameSense s;
    Scene sc;
    double t = 0;
    auto feed = [&](double seconds) {
      for (const double end = t + seconds; t < end; t += 0.0025) {
        const uint16_t raw[3] = {sc.raw(0, t), sc.raw(1, t), sc.raw(2, t)};
        s.addSample(raw);
      }
    };
    s.setCalibrating(true);
    feed(1.5);
    s.finishCalibration();
    sc.flame = 300; sc.flameDeg = -25; sc.lamp = 200; sc.lampDeg = 35;
    feed(0.5);
    s.restartFlicker();
    feed(0.45);
    printf("        brightness says %d degrees, flicker says %d degrees\n", s.bearingDeg(), s.flickerBearingDeg());
    CHECK(abs(s.flickerBearingDeg() + 25) <= 8, "flicker bearing within 8 degrees of the flame");
    CHECK(abs(s.bearingDeg() + 25) > 15, "brightness alone is more than 15 degrees wrong");
  }

  printf("The robot turns towards the flame\n");
  {
    Bench b;
    b.run(2);
    b.scene.flame = 300; b.scene.flameDeg = 30;
    b.runUntil(State::ALIGN, 6);
    int right = 0, left = 0;
    b.run(1.2, [&](const Command& c) { right += c.left > 0 && c.right < 0; left += c.left < 0 && c.right > 0; });
    CHECK(right > 0 && left == 0, "flame on the right: right turn only");
  }

  printf("Fire goes out, then comes back\n");
  {
    Bench b;
    b.run(2);
    b.scene.flame = 650;
    CHECK(b.runUntil(State::SUPPRESS, 6), "sprays");
    b.run(0.8);
    b.scene.flame = 0;
    CHECK(b.runUntil(State::WATCH, 4), "confirmed out, then watches");
    CHECK(b.robot.firesOut() == 1, "one fire counted");
    b.run(2);
    b.scene.flame = 500;
    CHECK(b.runUntil(State::SUPPRESS, 0.5), "re-ignition: sprays again within 0.5 s");
  }

  printf("A flame that will not go out\n");
  {
    Bench b;
    b.run(2);
    b.scene.flame = 650;
    b.run(120);
    CHECK(b.robot.state() == State::SAFE_STOP, "stops and asks for help");
    CHECK(b.robot.firesOut() == 0, "never reported as out");
    CHECK(b.robot.pumpUsedMs() <= cfg::PUMP_BUDGET_MS + 20u, "water limit respected");
    CHECK(b.longestPumpRun * 1000 <= cfg::BURST_MS + 20, "no burst longer than BURST_MS");
    CHECK(!b.pumpWhileMoving, "pump never runs while driving");
    CHECK(!b.pumpOutsideSuppress, "pump runs in SUPPRESS only");
  }

  printf("A calm flame that hardly flickers during the burst\n");
  {
    Bench b;
    b.run(2);
    b.scene.flame = 650;
    b.runUntil(State::SUPPRESS, 6);
    b.scene.depth = 0;
    b.run(15);
    CHECK(b.robot.firesOut() == 0, "unchanged light is not reported as out");
  }

  printf(failures ? "\n%d check(s) failed\n" : "\nAll checks passed\n", failures);
  return failures ? 1 : 0;
}
