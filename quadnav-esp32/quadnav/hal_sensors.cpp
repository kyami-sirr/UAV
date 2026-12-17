// Register writes and conversions follow quadfs_v36 (rig-validated), with the filter changes from the plan.
#include "hal_sensors.h"
#include <Arduino.h>
#include <Wire.h>
#include "hal_board.h"

I2cErrors i2c_err = {0, 0, 0};

static const uint8_t MPU = 0x68, AK = 0x0C, BMP = 0x76;
static uint8_t who_am_i = 0;
static uint16_t dig_T1, dig_P1;
static int16_t dig_T2, dig_T3, dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;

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

bool akInit() {
  bool ok = wr(AK, 0x0A, 0x00);  // power down before a mode change
  delay(20);
  ok &= wr(AK, 0x0A, 0x16);  // 16-bit, continuous 100 Hz
  delay(20);
  if (!ok) i2c_err.mag++;
  return ok;
}

bool akRead(int16_t h[3]) {
  uint8_t b[7];  // HXL..HZH + ST2 (reading ST2 releases the data latch)
  if (!rd(AK, 0x03, b, 7)) { i2c_err.mag++; return false; }
  if (b[6] & 0x08) return false;
  for (int i = 0; i < 3; i++) h[i] = (int16_t)(b[2 * i] | b[2 * i + 1] << 8);
  return true;
}

bool bmpInit() {
  uint8_t c[24];
  if (!rd(BMP, 0x88, c, 24)) { i2c_err.baro++; return false; }
  auto u = [&](int i) { return (uint16_t)(c[2 * i] | c[2 * i + 1] << 8); };
  dig_T1 = u(0); dig_T2 = (int16_t)u(1); dig_T3 = (int16_t)u(2);
  dig_P1 = u(3); dig_P2 = (int16_t)u(4); dig_P3 = (int16_t)u(5); dig_P4 = (int16_t)u(6); dig_P5 = (int16_t)u(7);
  dig_P6 = (int16_t)u(8); dig_P7 = (int16_t)u(9); dig_P8 = (int16_t)u(10); dig_P9 = (int16_t)u(11);
  bool ok = wr(BMP, 0xF5, 0x10) && wr(BMP, 0xF4, 0x57);  // filter x16 / osrs_t x2, osrs_p x16, normal mode
  if (!ok) i2c_err.baro++;
  return ok && dig_P1 != 0;
}

bool bmpReadPa(float* pa) {  // Bosch 64-bit integer compensation, as in v36 read_baro()
  uint8_t b[6];
  if (!rd(BMP, 0xF7, b, 6)) { i2c_err.baro++; return false; }
  int32_t adc_P = (int32_t)((uint32_t)b[0] << 12 | (uint32_t)b[1] << 4 | b[2] >> 4);
  int32_t adc_T = (int32_t)((uint32_t)b[3] << 12 | (uint32_t)b[4] << 4 | b[5] >> 4);
  int32_t var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
  int32_t var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
  int32_t t_fine = var1 + var2;
  int64_t v1 = (int64_t)t_fine - 128000;
  int64_t v2 = v1 * v1 * (int64_t)dig_P6;
  v2 = v2 + ((v1 * (int64_t)dig_P5) * 131072);
  v2 = v2 + (((int64_t)dig_P4) * 34359738368LL);
  v1 = ((v1 * v1 * (int64_t)dig_P3) >> 8) + ((v1 * (int64_t)dig_P2) * 4096);
  v1 = ((((int64_t)1) << 47) + v1) * ((int64_t)dig_P1) >> 33;
  if (v1 == 0) return false;
  int64_t p = 1048576 - adc_P;
  p = (((p * 2147483648LL) - v2) * 3125) / v1;
  v1 = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
  v2 = (((int64_t)dig_P8) * p) >> 19;
  p = ((p + v1 + v2) >> 8) + (((int64_t)dig_P7) << 4);
  *pa = (float)p / 256.0f;
  return true;
}
