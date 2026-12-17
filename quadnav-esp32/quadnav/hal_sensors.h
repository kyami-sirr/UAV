// I2C sensor drivers: MPU9250 (acc/gyro), AK8963 (mag, via bypass), BMP280 (baro). Raw values only.
#pragma once
#include <stdint.h>

struct I2cErrors { uint32_t imu, mag, baro; };
extern I2cErrors i2c_err;

void i2cBegin();
bool mpuInit();  // retries; false if WHO_AM_I is not 0x71/0x73 or the config does not read back (mpuRead then fails)
bool mpuRead(int16_t acc[3], int16_t gyr[3]);
bool akInit();
bool akRead(int16_t h[3]);  // false on bus error or magnetic overflow (ST2 bit 3)
bool bmpInit();
bool bmpReadPa(float* pa);
uint8_t mpuWhoAmI();  // last WHO_AM_I value read by mpuInit
