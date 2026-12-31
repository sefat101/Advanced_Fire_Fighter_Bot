// A simulated robot in a simulated room. It runs the real firmware source (src/), with only
// the Arduino functions replaced.
//
// The physical values are assumptions for a small 4-wheel chassis. They were NOT measured on
// the robot. Use the simulator to compare behaviour and to find logic errors, not to predict
// exact results.
//
//   ./sim <seed> <room> <water reach in m> <sensor angle in deg> [log|path]
//   rooms: front, near, far, mixed (flame and lamp), lamp (no fire), dark (no fire)
#include <cstdio>
#include <cstring>
#include <random>

#include "Arduino.h"
#include "Servo.h"

void setup();
void loop();

static const double PI_ = 3.14159265358979, RAD = PI_ / 180;
static std::mt19937 rng;
static double uniform(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
static double noise(double s) { return std::normal_distribution<double>(0, s)(rng); }
static double wrap(double a) {
  while (a > PI_) a -= 2 * PI_;
  while (a < -PI_) a += 2 * PI_;
  return a;
}

struct TimeUp {};
SerialMock Serial;

static struct World {
  double t = 0, tEnd = 120, pending = 0;

  // robot
  double x = 0, y = 0, heading = PI_ / 2, vLeft = 0, vRight = 0;  // anticlockwise positive
  int in1 = 0, in2 = 0, in3 = 0, in4 = 0, ena = 0, enb = 0, relay = HIGH;
  bool relayIsOutput = false;
  double servo = 90, servoTarget = 90;
  double battery = 1, mismatch = 0, grip = 1;  // differ from run to run
  double sensorAngle = 15;                     // left and right sensors point this far outwards
  double reach = 0.5;                          // water jet
  const double jetHalfWidth = 0.035;

  // fire
  bool fire = true;
  double fireX = 0, fireY = 1, brightness = 150;  // ADC counts at 1 m
  double heat = 1;                                // 1 = full size, 0 = out
  double secondsToKill = 0.6, regrow = 0.1;       // seconds of water on target; growth per second
  double flicker = 0.2, wander = 0, f1 = 0, f2 = 0, f3 = 0, p1 = 0, p2 = 0, p3 = 0;
  double relightAt = -1;
  bool relit = false;

  // lamp (100 Hz ripple) and room light
  bool lamp = false;
  double lampX = 0, lampY = 0, lampBrightness = 0, ripple = 0.3;
  double ambient = 40;

  // results
  double outAt = -1, firstSpray = -1, pumpSeconds = 0, onTargetSeconds = 0, closest = 9;

  bool pumpOn() const { return relayIsOutput && relay == LOW; }
  bool burning() const { return fire && heat > 0; }
} w;

static bool showLog = false, showPath = false;

static double flameNow() {
  if (!w.burning()) return 0;
  const double f = 1 + w.wander +
                   w.flicker * (0.5 * sin(w.f1 * w.t + w.p1) + 0.35 * sin(w.f2 * w.t + w.p2) + 0.3 * sin(w.f3 * w.t + w.p3));
  return w.brightness * pow(w.heat, 0.7) * std::max(0.3, f);
}

// Light on one sensor, in ADC counts. Half sensitivity at +-30 degrees (60 degree module).
static double sensorLight(int channel) {
  const double mount = (1 - channel) * w.sensorAngle * RAD;
  double sum = w.ambient;
  auto add = [&](double sx, double sy, double power) {
    const double dx = sx - w.x, dy = sy - w.y, d2 = std::max(0.0025, dx * dx + dy * dy);
    const double a = wrap(atan2(dy, dx) - (w.heading + mount)) / RAD;
    sum += power / d2 * exp(-a * a / (2 * 25.5 * 25.5));
  };
  add(w.fireX, w.fireY, flameNow());
  if (w.lamp) add(w.lampX, w.lampY, w.lampBrightness * (1 + w.ripple * sin(2 * PI_ * 100 * w.t)));
  return 1010 * (1 - exp(-sum / 1010)) + noise(1.5);  // the output flattens near the top
}

static void moveWheel(double& v, int enable, int a, int b, double gain, double dt) {
  double target = 0, tau;
  if (enable == 0) tau = 0.16;      // rolls out
  else if (a == b) tau = 0.035;     // held
  else {
    const double push = std::max(0.0, enable / 255.0 - 0.40) / 0.60;  // does not move below 40 % PWM
    target = (a ? 1 : -1) * 0.42 * push * w.battery * gain;
    tau = 0.07;
  }
  v += (target - v) * (1 - exp(-dt / tau));
}

static void tick(double dt) {
  moveWheel(w.vLeft, w.ena, w.in1, w.in2, 1 + w.mismatch, dt);
  moveWheel(w.vRight, w.enb, w.in3, w.in4, 1 - w.mismatch, dt);
  const double v = (w.vLeft + w.vRight) / 2;
  w.heading = wrap(w.heading + (w.vRight - w.vLeft) / 0.13 * 0.95 * w.grip * dt);
  w.x = std::max(-2.0, std::min(2.0, w.x + v * cos(w.heading) * dt));
  w.y = std::max(-1.0, std::min(3.0, w.y + v * sin(w.heading) * dt));

  const double servoStep = 600 * dt;
  w.servo += std::max(-servoStep, std::min(servoStep, w.servoTarget - w.servo));
  w.wander += -w.wander / 0.4 * dt + noise(0.11 * sqrt(dt));

  const double dx = w.fireX - w.x, dy = w.fireY - w.y, distance = hypot(dx, dy);
  if (w.burning()) w.closest = std::min(w.closest, distance);

  bool wet = false;
  if (w.pumpOn()) {
    if (w.firstSpray < 0) w.firstSpray = w.t;
    w.pumpSeconds += dt;
    const double jet = w.heading - (w.servo - 90) * RAD;
    wet = w.fire && distance <= w.reach && fabs(wrap(atan2(dy, dx) - jet)) < atan2(w.jetHalfWidth, distance);
    if (wet) w.onTargetSeconds += dt;
  }
  if (w.heat > 0) {
    w.heat = wet ? w.heat - dt / w.secondsToKill : std::min(1.0, w.heat + w.regrow * dt);
    if (w.heat <= 0) {
      w.heat = 0;
      w.outAt = w.t;
      if (!w.relit && uniform(0, 1) < 0.15) w.relightAt = w.t + uniform(1, 4);  // some fires come back once
    }
  }
  if (w.relightAt > 0 && w.t >= w.relightAt) {
    w.relightAt = -1;
    w.relit = true;
    w.heat = 0.3;
    w.outAt = -1;
  }
}

static void advance(double dt) {
  w.t += dt;
  w.pending += dt;
  while (w.pending >= 0.001) {
    w.pending -= 0.001;
    tick(0.001);
    static int ms = 0;
    if (showPath && ms++ % 50 == 0)
      printf("%.2f %.3f %.3f %.1f %.1f %d %.3f %.3f %.3f\n", w.t, w.x, w.y, w.heading / RAD, w.servo, w.pumpOn(), w.heat, w.fireX, w.fireY);
  }
  if (w.t >= w.tEnd) throw TimeUp();
}

// ------------------------------------------------------------------ Arduino functions
void pinMode(int pin, int mode) { if (pin == 3 && mode == OUTPUT) w.relayIsOutput = true; }
void digitalWrite(int pin, int v) {
  switch (pin) {
    case 3: w.relay = v; break;
    case 8: w.in1 = v; break;
    case 9: w.in2 = v; break;
    case 10: w.in3 = v; break;
    case 11: w.in4 = v; break;
  }
  advance(4e-6);
}
void analogWrite(int pin, int v) {
  if (pin == 5) w.ena = v;
  if (pin == 6) w.enb = v;
  advance(6e-6);
}
int analogRead(int pin) {
  advance(112e-6);
  const int raw = (int)lround(1023 - sensorLight(pin - A0));
  return constrain(raw, 0, 1023);
}
void delay(unsigned long ms) { advance(ms / 1000.0); }
void delayMicroseconds(unsigned int us) { advance(us * 1e-6); }
unsigned long millis() { return (unsigned long)(w.t * 1000); }
unsigned long micros() { advance(20e-6); return (unsigned long)(w.t * 1e6); }
void Servo::write(int degrees) { w.servoTarget = constrain(degrees, 0, 180); }

void SerialMock::endLine() {
  if (showLog) {
    const double dx = w.fireX - w.x, dy = w.fireY - w.y;
    printf("%6.1f s  %-95s true: %.2f m, %.0f deg, heat %.2f\n", w.t, line.c_str(), hypot(dx, dy),
           -wrap(atan2(dy, dx) - w.heading) / RAD, w.heat);
  }
  line.clear();
}

// ------------------------------------------------------------------ one run
int main(int argc, char** argv) {
  if (argc < 5) { puts("usage: sim <seed> <room> <reach m> <sensor angle deg> [log|path]"); return 1; }
  const unsigned seed = atoi(argv[1]);
  const std::string room = argv[2];
  showLog = argc > 5 && !strcmp(argv[5], "log");
  showPath = argc > 5 && !strcmp(argv[5], "path");

  rng.seed(seed);
  const bool front = room == "front", close = front || room == "near";
  const double r = close ? uniform(0.30, 0.50) : uniform(0.6, 1.6);
  const double a = (front ? uniform(-15, 15) : close ? uniform(-60, 60) : uniform(-80, 80)) * RAD;
  w.fireX = -r * sin(a);
  w.fireY = r * cos(a);
  w.brightness = uniform(80, 260);
  if (close) w.brightness = std::max(w.brightness, 560 * r * r);
  w.secondsToKill = uniform(0.15, 1.2);
  w.regrow = uniform(0.05, 0.2);
  w.flicker = uniform(0.10, 0.30);
  w.ambient = uniform(10, 90);
  w.f1 = 2 * PI_ * uniform(1.5, 4); w.f2 = 2 * PI_ * uniform(4, 8); w.f3 = 2 * PI_ * uniform(8, 13);
  w.p1 = uniform(0, 6); w.p2 = uniform(0, 6); w.p3 = uniform(0, 6);
  w.battery = uniform(0.88, 1.10);
  w.mismatch = uniform(-0.06, 0.06);
  w.grip = uniform(0.9, 1.1);
  w.ripple = uniform(0.05, 0.5);
  w.reach = atof(argv[3]);
  w.sensorAngle = atof(argv[4]);

  const double lampA = uniform(-80, 80) * RAD, lampR = uniform(0.5, 1.3);
  if (room == "lamp") {
    w.fire = false; w.lamp = true;
    w.lampX = -lampR * sin(lampA); w.lampY = lampR * cos(lampA);
    w.lampBrightness = uniform(150, 350);
    w.tEnd = 60;
  } else if (room == "mixed") {
    w.lamp = true;
    w.lampX = -1.3 * lampR * sin(lampA); w.lampY = 1.3 * lampR * cos(lampA);
    w.lampBrightness = uniform(100, 250);
  } else if (room == "dark") {
    w.fire = false; w.tEnd = 60;
  }

  try {
    setup();
    for (;;) {
      loop();
      advance(5e-6);
      if (w.fire && w.heat <= 0 && w.relightAt < 0 && w.t - w.outAt > 12) break;
    }
  } catch (TimeUp&) {}

  if (!showLog && !showPath)  // seed, out?, time out, pump s, on target s, first spray, closest distance, end time
    printf("%u %d %.2f %.2f %.2f %.2f %.2f %.2f\n", seed, w.fire && w.heat <= 0, w.outAt, w.pumpSeconds, w.onTargetSeconds,
           w.firstSpray, w.closest, w.t);
}
