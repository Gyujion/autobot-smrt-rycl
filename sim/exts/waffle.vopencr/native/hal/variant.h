// Pin numbers copied from OpenCR 1.5.3 variants/OpenCR/chip.h (the real board), plus the analog aliases.
#pragma once
#include <stdint.h>
#ifndef __OPENCR__
#define __OPENCR__ 1  // the board build defines it on the command line (build.sh too)
#endif
#define LED_BUILTIN 13
#define BDPIN_LED_USER_1 22
#define BDPIN_LED_USER_2 23
#define BDPIN_LED_USER_3 24
#define BDPIN_LED_USER_4 25
#define BDPIN_DIP_SW_1 26
#define BDPIN_DIP_SW_2 27
#define BDPIN_SPI_CS_IMU 28
#define BDPIN_BAT_PWR_ADC 29
#define BDPIN_BUZZER 31
#define BDPIN_DXL_PWR_EN 32
#define BDPIN_PUSH_SW_1 34
#define BDPIN_PUSH_SW_2 35
#define BDPIN_LED_STATUS 36
#define BDPIN_GPIO_1 50
#define BDPIN_GPIO_2 51
#define BDPIN_GPIO_3 52
#define BDPIN_GPIO_4 53
#define BDPIN_GPIO_5 54
#define BDPIN_GPIO_6 55
#define BDPIN_GPIO_7 56
#define BDPIN_GPIO_8 57
#define BDPIN_GPIO_9 58
#define BDPIN_GPIO_10 59
#define A0 0
#define A1 1
#define A2 2
#define A3 3
#define A4 4
#define A5 5

// The board core includes Arduino.h from variant.h (RC100.h includes only variant.h)
#include "Arduino.h"
