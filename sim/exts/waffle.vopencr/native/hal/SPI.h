// Host replacement for the OpenCR SPI library: SPI_IMU talks to the virtual ICM-20648 (hal.cpp).
#pragma once
#include "Arduino.h"

#define SPI_MODE0 0
#define SPI_MODE1 1
#define SPI_MODE2 2
#define SPI_MODE3 3
#define MSBFIRST 1
#define LSBFIRST 0
#define SPI_CLOCK_DIV2 2
#define SPI_CLOCK_DIV4 4
#define SPI_CLOCK_DIV8 8
#define SPI_CLOCK_DIV16 16
#define SPI_CLOCK_DIV32 32
#define SPI_CLOCK_DIV64 64
#define SPI_CLOCK_DIV128 128

class SPIClass {
 public:
  void begin(void) {}
  void beginFast(void) {}
  static void end() {}
  void setDataMode(uint8_t) {}
  void setBitOrder(uint8_t) {}
  void setClockDivider(uint8_t) {}
  uint8_t transfer(uint8_t data) const;
  void transfer(void *buf, size_t count) { transfer(buf, buf, count); }
  void transfer(const void *buf, void *retbuf, size_t count);
  void write(uint8_t data) { transfer(data); }
};

extern SPIClass SPI_IMU;
extern SPIClass SPI;
