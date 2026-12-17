// Board pin map (ESP32-WROOM-32, F450). Shared by the HAL and the sketch.
#pragma once
#include <stdint.h>

static const int PIN_SDA = 21, PIN_SCL = 22;
static const uint32_t I2C_HZ = 400000;
static const int PIN_GPS_RX = 16, PIN_GPS_TX = 17;
static const int PIN_PPM = 19;
static const int PIN_BAT = 34;
static const float BAT_DIVIDER = 7.5f / (30.0f + 7.5f);
static const int PIN_LED = 2;
static const int PIN_MOTOR[4] = {13, 4, 14, 27};  // M1 FL, M2 RL, M3 RR, M4 FR
static const uint32_t USB_BAUD = 115200;
