#pragma once
#include <cstring>
constexpr int A0=14, A1=15;
struct SoftwareSerial {
  int next=-1, count=0;
  unsigned char reply[6]={};
  SoftwareSerial(int rx, int tx) { assert(rx==A0 && tx==A1); }
  void begin(int baud) { assert(baud==9600); }
  int available() { return next >= 0; }
  int read() { int value=next; next=-1; return value; }
  void write(const unsigned char* data, size_t size) {
    assert(size==sizeof(reply));
    memcpy(reply, data, size);
    count++;
  }
};
