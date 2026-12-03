// Host stand-in for the Arduino core: pins, time, Serial, Timer1 and Timer3 registers.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string>
#include <vector>
#include <deque>

typedef uint8_t byte;
typedef bool boolean;

#define F_CPU 16000000UL
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define LED_BUILTIN 13
#define PIN_COUNT 70
#define _BV(b) (1 << (b))

#define WGM12 3
#define CS11 1
#define CS10 0
#define OCIE1A 1
#define OCF1A 1
#define WGM32 3
#define CS31 1
#define CS30 0
#define OCIE3A 1
#define OCF3A 1

#define ISR(vec) void isr_##vec(void)

inline volatile uint8_t TCCR1A, TCCR1B, TIMSK1, TIFR1;
inline volatile uint16_t OCR1A, TCNT1;
inline volatile uint8_t TCCR3A, TCCR3B, TIMSK3, TIFR3;
inline volatile uint16_t OCR3A, TCNT3;

struct __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper *>(s))

inline uint8_t fakePin[PIN_COUNT];
inline int fakePinOverride[PIN_COUNT];  // -1: none, else value returned by digitalRead
inline uint32_t fakePinWrites;
inline uint32_t fakeMicros;
inline uint32_t fakeMicrosStep;  // added to the clock on every micros() call
inline uint32_t fakeDelayMs;
inline void (*fakeDelayHook)(uint32_t);  // called with the delay so a test can let time pass

inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t p, uint8_t v) { fakePin[p] = v; fakePinWrites++; }
inline int digitalRead(uint8_t p) { return fakePinOverride[p] >= 0 ? fakePinOverride[p] : fakePin[p]; }
inline uint32_t micros() { uint32_t v = fakeMicros; fakeMicros += fakeMicrosStep; return v; }
inline void delay(uint32_t ms) { fakeDelayMs += ms; if (fakeDelayHook) fakeDelayHook(ms); }
inline void noInterrupts() {}
inline void interrupts() {}

struct FakeSerial {
  std::string out;
  std::string in;
  void begin(unsigned long) {}
  int available() { return (int)in.size(); }
  int read() {
    if (in.empty()) return -1;
    int c = (unsigned char)in[0];
    in.erase(0, 1);
    return c;
  }
  void print(char c) { out += c; }
  void print(const char *s) { out += s; }
  void print(const __FlashStringHelper *s) { out += reinterpret_cast<const char *>(s); }
  void print(unsigned char v) { out += std::to_string((unsigned)v); }
  void print(int v) { out += std::to_string(v); }
  void print(unsigned int v) { out += std::to_string(v); }
  void print(unsigned long v) { out += std::to_string(v); }
  template <class T> void println(T v) { print(v); out += '\n'; }
  void println() { out += '\n'; }
};
inline FakeSerial Serial;
