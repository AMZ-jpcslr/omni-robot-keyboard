// Arduino UNO + Adafruit Motor Shield v1. USBのD0/D1は使用しない。
#include <AFMotor.h>
#include <SoftwareSerial.h>

constexpr uint8_t LEFT_PORT = 4;   // M4。実際の左輪がM1なら1に変更
constexpr uint8_t RIGHT_PORT = 2;  // M2
constexpr uint8_t MAX_PWM = 160;
constexpr unsigned long TIMEOUT_MS = 240;
AF_DCMotor motorL(LEFT_PORT);
AF_DCMotor motorR(RIGHT_PORT);
SoftwareSerial radio(A0, A1);  // RX, TX
uint8_t frame[6], used = 0;
unsigned long received = 0, partial = 0;
bool armed = false;
uint16_t lastSeq = 0;

void halt() {
  motorL.run(RELEASE);
  motorR.run(RELEASE);
  armed = false;
}

void setup() {
  halt();
  radio.begin(9600);
}

void applyFrame() {
  uint8_t check = 0;
  for (uint8_t x : frame) check ^= x;
  const uint16_t seq = (uint16_t(frame[1]) << 8) | frame[2];
  const char cmd = frame[3];
  const uint8_t speed = frame[4];
  const uint16_t delta = seq - lastSeq;
  if (check || speed > MAX_PWM || (cmd != 'S' &&
      (!armed || !speed || !delta || delta >= 0x8000 || millis() - received >= TIMEOUT_MS))) {
    halt();
    return;
  }
  if (cmd == 'S') {
    halt();
    armed = true;
  } else {
    if (cmd != 'F' && cmd != 'B' && cmd != 'L' && cmd != 'R') {
      halt();
      return;
    }
    motorL.setSpeed(speed);
    motorR.setSpeed(speed);
    motorL.run(cmd == 'F' || cmd == 'R' ? FORWARD : BACKWARD);
    motorR.run(cmd == 'F' || cmd == 'L' ? FORWARD : BACKWARD);
  }
  received = millis();
  lastSeq = seq;
  frame[0] = 0x5A;
  frame[5] ^= 0xA5 ^ 0x5A;
  radio.write(frame, sizeof(frame));
}

void loop() {
  if (armed && millis() - received >= TIMEOUT_MS) halt();
  if (used && millis() - partial >= 25) {
    used = 0;
    halt();
  }
  if (radio.available() <= 0) return;
  const uint8_t next = radio.read();
  if (!used) {
    if (next != 0xA5) {
      halt();
      return;
    }
    partial = millis();
  }
  frame[used++] = next;
  if (used == sizeof(frame)) {
    used = 0;
    applyFrame();
  }
}
