#pragma once
#include <stdint.h>
#include <cassert>
constexpr int RELEASE=0, FORWARD=1, BACKWARD=2;
unsigned long clockMs=0;
unsigned long millis() { return clockMs; }
struct AF_DCMotor {
  int port, direction=RELEASE, pwm=0;
  explicit AF_DCMotor(int pin): port(pin) {}
  void run(int state) { direction=state; }
  void setSpeed(int speed) { pwm=speed; }
};
