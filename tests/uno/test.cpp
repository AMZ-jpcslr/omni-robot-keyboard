// Host-only test. Compile with tests/uno on the include path.
#include "../../wireless/uno/uno.ino"

void feed(uint8_t value) { radio.next=value; loop(); }
void send(uint16_t n, char cmd, uint8_t pwm=90, bool corrupt=false) {
  uint8_t data[]={0xA5, uint8_t(n>>8), uint8_t(n), uint8_t(cmd), pwm};
  uint8_t check=0;
  for (auto x:data) { feed(x); check^=x; }
  feed(check ^ uint8_t(corrupt));
}
void stopped() { assert(motorL.direction==RELEASE && motorR.direction==RELEASE); }

int main() {
  setup();
  send(1,'F'); stopped();
  assert(radio.count==0);
  send(2,'S',0); send(3,'F');
  assert(motorL.direction==FORWARD && motorR.direction==FORWARD && motorL.pwm==90);
  const uint8_t ack[]={0x5A,0,3,'F',90,0x45};
  assert(!memcmp(radio.reply,ack,6));
  send(4,'L'); assert(motorL.direction==BACKWARD && motorR.direction==FORWARD);
  send(5,'R'); assert(motorL.direction==FORWARD && motorR.direction==BACKWARD);
  send(6,'B'); assert(motorL.direction==BACKWARD && motorR.direction==BACKWARD);
  send(6,'B'); stopped();
  send(7,'S',0); send(8,'F'); clockMs+=240; loop(); stopped();
  send(9,'F'); stopped();
  send(10,'S',0); send(11,'F',161); stopped();
  send(12,'S',0); send(13,'F',90,true); stopped();
  send(14,'S',0); send(15,'F'); feed(0xA5); clockMs+=25; loop(); stopped();
  send(65535,'S',0); send(0,'F'); assert(motorL.direction==FORWARD);
  send(1,'S',0); stopped();
}
