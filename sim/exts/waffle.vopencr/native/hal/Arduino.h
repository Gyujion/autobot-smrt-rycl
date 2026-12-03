// Host replacement for the OpenCR Arduino core (hardware access only).
// The firmware and its libraries under ../vendor compile unmodified against this.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <algorithm>
#include "avr/pgmspace.h"

#include "variant.h"

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define INPUT_ANALOG 3
#define INPUT_PULLDOWN 4
#define CHANGE 2
#define FALLING 3
#define RISING 4
#define ENABLE 1
#define DISABLE 0
#define TRUE 1
#define FALSE 0
#define PI 3.1415926535897932384626433832795
#define DEG_TO_RAD 0.017453292519943295769236876
#define RAD_TO_DEG 57.295779513082320876798154814
#ifndef UNUSED
#define UNUSED(x) (void)(x)
#endif
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
using std::max;
using std::min;

typedef uint8_t byte;
typedef bool boolean;
typedef uint16_t word;
typedef void (*voidFuncPtr)(void);

uint32_t millis(void);
uint32_t micros(void);
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
int digitalRead(uint8_t pin);
int analogRead(uint8_t pin);
void tone(uint32_t pin, uint32_t frequency, uint32_t duration = 0);
void noTone(uint32_t pin);
void delay_ms(uint32_t ms);
uint32_t pulseIn(uint32_t pin, uint32_t state, uint32_t timeout = 1000000L);
void attachInterrupt(uint8_t pin, voidFuncPtr callback, int mode);
uint8_t getPushButton(void);  // OpenCR variant: both push switches as bits

// OpenCR variant helpers (variant.cpp on the board)
float getPowerInVoltage(void);
void setLedOn(uint8_t led_num);
void setLedOff(uint8_t led_num);
void setLedToggle(uint8_t led_num);

class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) = 0;
  virtual size_t write(const uint8_t *buf, size_t len) {
    size_t n = 0;
    while (len--) n += write(*buf++);
    return n;
  }
  size_t print(const char *s) { return write((const uint8_t *)s, strlen(s)); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(int v) { return printf_("%d", v); }
  size_t print(unsigned int v) { return printf_("%u", v); }
  size_t print(long v) { return printf_("%ld", v); }
  size_t print(unsigned long v) { return printf_("%lu", v); }
  size_t print(double v, int digits = 2) { return printf_("%.*f", digits, v); }
  template <typename T> size_t println(T v) { return print(v) + print("\n"); }
  size_t println(void) { return print("\n"); }

 private:
  size_t printf_(const char *fmt, ...);
};

class HardwareSerial : public Print {
 public:
  virtual void begin(uint32_t baud) { (void)baud; }
  virtual void begin(uint32_t baud, uint8_t config) { (void)config; begin(baud); }
  virtual void end(void) {}
  virtual int available(void) { return 0; }
  virtual int read(void) { return -1; }
  virtual int peek(void) { return -1; }
  virtual void flush(void) {}
  using Print::write;
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *buf, size_t len) override { (void)buf; return len; }
  size_t write(uint8_t *buf, size_t len) { return write((const uint8_t *)buf, len); }
  operator bool() { return true; }
};

// USB CDC to the SBC: a pseudo-terminal in the simulator
class USBSerial : public HardwareSerial {
 public:
  void begin(uint32_t baud) override;
  using HardwareSerial::begin;
  int available(void) override;
  int read(void) override;
  using HardwareSerial::write;
  size_t write(const uint8_t *buf, size_t len) override;
  uint32_t getTxCnt(void);  // bytes sent / received (the firmware blinks the TX/RX LEDs on change)
  uint32_t getRxCnt(void);
};

// DYNAMIXEL TTL bus (Serial3): the virtual servos
class DxlBusSerial : public HardwareSerial {
 public:
  int available(void) override;
  int read(void) override;
  using HardwareSerial::write;
  size_t write(const uint8_t *buf, size_t len) override;
};

// Debug UART (SerialBT2): firmware DEBUG_PRINT lines go to the simulator log
class LogSerial : public HardwareSerial {
 public:
  using HardwareSerial::write;
  size_t write(const uint8_t *buf, size_t len) override;
};

extern USBSerial Serial;
extern HardwareSerial Serial2;
extern DxlBusSerial Serial3;
extern HardwareSerial Serial4;
extern LogSerial SerialBT2;

void drv_dxl_init(void);
