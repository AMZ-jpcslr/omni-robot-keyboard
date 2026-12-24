#include <AFMotor.h>

AF_DCMotor motorL(4); // M1に接続する左タイヤ
AF_DCMotor motorR(2); // M2に接続する右タイヤ

void setup() {
  Serial.begin(9600);
  motorL.setSpeed(200); // 速度 (0〜255)
  motorR.setSpeed(200);
  stopMotors();
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'F') {        // 前進
      motorL.run(FORWARD);
      motorR.run(FORWARD);
    } else if (cmd == 'B') { // 後退
      motorL.run(BACKWARD);
      motorR.run(BACKWARD);
    } else if (cmd == 'L') { // 左旋回
      motorL.run(BACKWARD);
      motorR.run(FORWARD);
    } else if (cmd == 'R') { // 右旋回
      motorL.run(FORWARD);
      motorR.run(BACKWARD);
    } else if (cmd == 'S') { // 停止
      stopMotors();
    }
  }
}

void stopMotors() {
  motorL.run(RELEASE);
  motorR.run(RELEASE);
}