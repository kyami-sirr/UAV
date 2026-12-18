// Register writes and conversions follow quadfs_v36 (rig-validated), with the filter changes from the plan.
#include "hal_sensors.h"
#include <Arduino.h>
#include <Wire.h>
#include "hal_board.h"

I2cErrors i2c_err = {0};

static const uint8_t MPU = 0x68;
static uint8_t who_am_i = 0;

static bool wr(uint8_t dev, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(dev);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool rd(uint8_t dev, uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(dev);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;  // repeated start: shorter bus time than STOP + START
  if (Wire.requestFrom(dev, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void i2cBegin() {
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(5);
}

uint8_t mpuWhoAmI() { return who_am_i; }

static bool mpu_ready = false;  // false -> mpuRead reports failure: never fly on an unconfigured IMU

static bool mpuInitOnce() {
  if (!rd(MPU, 0x75, &who_am_i, 1)) { i2c_err.imu++; return false; }
  if (who_am_i != 0x71 && who_am_i != 0x73) return false;
  // The MPU keeps its registers across an ESP32 reset (USB powers both). Firmware that ran the
  // AK8963 through the MPU's own I2C master (USER_CTRL.I2C_MST_EN) hides 0x0C until a chip reset.
  bool ok = wr(MPU, 0x6B, 0x80);  // PWR_MGMT_1: device reset
  delay(100);
  ok &= wr(MPU, 0x6B, 0x00);  // wake
  delay(10);
  static const uint8_t cfg[][2] = {
      {0x6A, 0x00},  // USER_CTRL: I2C master off, so bypass can reach the AK8963
      {0x37, 0x02},  // INT_PIN_CFG: I2C bypass to the AK8963
      {0x19, 0x00},  // SMPLRT_DIV 0: 1 kHz
      {0x1A, 0x01},  // CONFIG: gyro DLPF 184 Hz
      {0x1B, 0x08},  // GYRO_CONFIG: +-500 dps
      {0x1C, 0x10},  // ACCEL_CONFIG: +-8 g
      {0x1D, 0x02},  // ACCEL_CONFIG2: acc DLPF 99 Hz
  };
  for (auto& c : cfg) ok &= wr(MPU, c[0], c[1]);
  delay(10);
  // read back: the scales in fc_sensors (65.5 LSB/dps, 4096 LSB/g) are only right if these stuck
  for (auto& c : cfg) {
    uint8_t v;
    ok &= rd(MPU, c[0], &v, 1) && v == c[1];
  }
  if (!ok) i2c_err.imu++;
  return ok;
}

bool mpuInit() {
  delay(250);  // sensor power-up, as v36
  for (int i = 0; i < 10 && !mpu_ready; i++) {
    mpu_ready = mpuInitOnce();
    if (!mpu_ready) delay(50);
  }
  return mpu_ready;
}

bool mpuRead(int16_t acc[3], int16_t gyr[3]) {
  if (!mpu_ready) return false;
  uint8_t b[14];
  if (!rd(MPU, 0x3B, b, 14)) { i2c_err.imu++; return false; }
  for (int i = 0; i < 3; i++) {
    acc[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]);
    gyr[i] = (int16_t)(b[8 + 2 * i] << 8 | b[9 + 2 * i]);  // bytes 6..7 are temperature
  }
  return true;
}
