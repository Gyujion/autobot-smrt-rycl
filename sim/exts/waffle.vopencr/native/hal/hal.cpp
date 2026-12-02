// OpenCR board hardware for the host: clock, pins, USB CDC (pseudo-terminal), debug UART, SPI with an
// ICM-20648 register model. The DYNAMIXEL bus (Serial3) is in servo_bus.cpp.
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <deque>
#include <string>
#include <thread>
#include <unistd.h>

#include "Arduino.h"
#include "SPI.h"
#include "sim.h"

namespace {
const auto t0 = std::chrono::steady_clock::now();
std::atomic<int64_t> sim_us{-1};  // board time driven by the simulator, -1 until it sets one
int64_t sim_base = 0;               // board time at the first physics time, so the clock never steps back
int64_t steady_us() {
  return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t0).count();
}
uint8_t pins[128] = {0};
uint8_t leds[8] = {0};
}  // namespace

namespace sim {
void set_clock_us(int64_t us) {  // simulator thread only
  if (sim_us < 0) sim_base = steady_us() - us;  // the firmware booted on the steady clock: continue from there
  sim_us = sim_base + us;
}
int64_t clock_us() {
  const int64_t s = sim_us;
  return s >= 0 ? s : steady_us();
}
}  // namespace sim

uint32_t micros(void) { return (uint32_t)sim::clock_us(); }
uint32_t millis(void) { return micros() / 1000; }
void delay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
void delay_ms(uint32_t ms) { delay(ms); }
void delayMicroseconds(uint32_t us) { std::this_thread::sleep_for(std::chrono::microseconds(us)); }
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t value);
int digitalRead(uint8_t pin) { return pins[pin & 127]; }
int analogRead(uint8_t) { return 0; }
void tone(uint32_t, uint32_t, uint32_t) {}
void noTone(uint32_t) {}
uint32_t pulseIn(uint32_t, uint32_t, uint32_t) { return 0; }
void attachInterrupt(uint8_t, voidFuncPtr, int) {}
uint8_t getPushButton(void) { return 0; }
void drv_dxl_init(void) {}

float getPowerInVoltage(void) {
  static const float v = getenv("VOPENCR_BATTERY_V") ? (float)atof(getenv("VOPENCR_BATTERY_V")) : 12.0f;
  return v;
}
void setLedOn(uint8_t n) { leds[n & 7] = 1; }
void setLedOff(uint8_t n) { leds[n & 7] = 0; }
void setLedToggle(uint8_t n) { leds[n & 7] ^= 1; }

size_t Print::printf_(const char *fmt, ...) {
  char buf[64];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  return write((const uint8_t *)buf, n < 0 ? 0 : (size_t)n);
}

// ---- USB CDC to the SBC
namespace {
std::deque<uint8_t> usb_rx;
uint32_t usb_tx_cnt = 0, usb_rx_cnt = 0;
void usb_poll() {
  uint8_t buf[512];
  ssize_t n;
  while ((n = ::read(sim::pty_master(), buf, sizeof(buf))) > 0) usb_rx.insert(usb_rx.end(), buf, buf + n);
}
}  // namespace

void USBSerial::begin(uint32_t) {}
int USBSerial::available(void) {
  usb_poll();
  return (int)usb_rx.size();
}
int USBSerial::read(void) {
  if (usb_rx.empty()) usb_poll();
  if (usb_rx.empty()) return -1;
  int c = usb_rx.front();
  usb_rx.pop_front();
  ++usb_rx_cnt;
  return c;
}
size_t USBSerial::write(const uint8_t *buf, size_t len) {
  usb_tx_cnt += len;
  ssize_t n = ::write(sim::pty_master(), buf, len);  // nobody reading and the buffer full: dropped, like USB
  return n < 0 ? 0 : (size_t)n;
}
uint32_t USBSerial::getTxCnt(void) { return usb_tx_cnt; }
uint32_t USBSerial::getRxCnt(void) { return usb_rx_cnt; }

// ---- DYNAMIXEL bus
int DxlBusSerial::available(void) { return sim::bus_available(); }
int DxlBusSerial::read(void) { return sim::bus_read(); }
size_t DxlBusSerial::write(const uint8_t *buf, size_t len) {
  sim::bus_write(buf, len);
  return len;
}

// ---- debug UART
size_t LogSerial::write(const uint8_t *buf, size_t len) {
  static std::string line;
  for (size_t i = 0; i < len; ++i) {
    if (buf[i] == '\n') {
      sim::log_line(line.c_str());
      line.clear();
    } else if (buf[i] != '\r') {
      line += (char)buf[i];
    }
  }
  return len;
}

USBSerial Serial;
HardwareSerial Serial2;
DxlBusSerial Serial3;
HardwareSerial Serial4;
LogSerial SerialBT2;

// ---- SPI: ICM-20648 on SPI_IMU, chip select BDPIN_SPI_CS_IMU
// Register banks as in the datasheet; only what the firmware touches has meaning: WHO_AM_I (bank 0, 0x00) = 0xE0,
// ACCEL_XOUT_H (0x2D..0x32) and GYRO_XOUT_H (0x33..0x38), big-endian, at the ranges the firmware sets
// (gyro 2000 dps = 16.4 LSB/(deg/s), accel 2 g = 16384 LSB/g). The MPU9250 probe reads 0x75 = 0 and moves on.
namespace {
uint8_t icm[4][128] = {{0}};
uint8_t icm_bank = 0, icm_addr = 0;
bool icm_first = true, icm_read = false, icm_bank_sel = false;

int16_t sat(double v) { return (int16_t)std::max(-32768.0, std::min(32767.0, std::round(v))); }
void icm_latch() {  // sensor sample at the start of a transaction
  std::lock_guard<std::mutex> lock(sim::mutex);
  for (int i = 0; i < 3; ++i) {
    int16_t a = sat(sim::imu.acc[i] / 9.80665 * 16384.0);
    int16_t g = sat(sim::imu.gyro[i] * 180.0 / M_PI * 16.4);
    icm[0][0x2D + 2 * i] = (uint8_t)(a >> 8);
    icm[0][0x2E + 2 * i] = (uint8_t)a;
    icm[0][0x33 + 2 * i] = (uint8_t)(g >> 8);
    icm[0][0x34 + 2 * i] = (uint8_t)g;
  }
}
}  // namespace

void digitalWrite(uint8_t pin, uint8_t value) {
  pins[pin & 127] = value;
  if (pin == BDPIN_SPI_CS_IMU && value == LOW) {
    icm_first = true;
    icm[0][0x00] = 0xE0;
    icm_latch();
  }
}

uint8_t SPIClass::transfer(uint8_t data) const {
  if (icm_first) {
    icm_first = false;
    icm_read = data & 0x80;
    icm_addr = data & 0x7F;
    icm_bank_sel = !icm_read && icm_addr == 0x7F;
    return 0;
  }
  if (icm_bank_sel) {
    icm_bank = (data >> 4) & 3;
    return 0;
  }
  uint8_t out = icm[icm_bank][icm_addr & 127];
  if (!icm_read) icm[icm_bank][icm_addr & 127] = data;
  ++icm_addr;
  return out;
}

void SPIClass::transfer(const void *buf, void *retbuf, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    uint8_t out = transfer(buf ? ((const uint8_t *)buf)[i] : (uint8_t)0);
    if (retbuf) ((uint8_t *)retbuf)[i] = out;
  }
}

SPIClass SPI_IMU;
SPIClass SPI;
