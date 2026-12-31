// Small stand-in for the Arduino core, used to run the firmware on a PC.
// Time is simulated: every delay, pin write and ADC reading moves the world forward.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>

using std::abs;
using std::max;
using std::min;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define A0 14
#define A1 15
#define A2 16
#define F(text) text
#define constrain(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))

void pinMode(int pin, int mode);
void digitalWrite(int pin, int value);
void analogWrite(int pin, int value);
int analogRead(int pin);
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
unsigned long millis();
unsigned long micros();

struct SerialMock {
  void begin(long) {}
  void print(const char* text) { line += text; }
  template <class T> void print(T value) { line += std::to_string((long)value); }
  template <class T> void println(T value) { print(value); endLine(); }
  void endLine();  // in world.cpp: prints the line together with the true position
  std::string line;
};
extern SerialMock Serial;
