#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#define OUTPUT 1
#define HIGH 1
#define LOW 0
#define ADC_11db 3
extern uint32_t fake_now;
inline uint32_t millis() { return fake_now; }
inline void delay(unsigned) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline void analogSetPinAttenuation(int, int) {}
inline unsigned analogReadMilliVolts(int) { return 1850; }
struct FakeSerial {
  std::string text;
  void begin(unsigned) {}
  int available() { return 0; }
  int read() { return -1; }
  void println(const char* line) { text += std::string(line) + "\n"; }
  template<typename... Args> void printf(const char* fmt, Args... args) {
    char buffer[1024]; std::snprintf(buffer, sizeof(buffer), fmt, args...); text += buffer;
  }
};
extern FakeSerial Serial;
