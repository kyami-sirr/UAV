// MPU9250 over I2C (copied from QuadNav: reset, config read-back, retries).
#pragma once
#include <stdint.h>

struct I2cErrors { uint32_t imu; };
extern I2cErrors i2c_err;

void i2cBegin();
bool mpuInit();  // retries; false if WHO_AM_I is not 0x71/0x73 or the config does not read back (mpuRead then fails)
bool mpuRead(int16_t acc[3], int16_t gyr[3]);
uint8_t mpuWhoAmI();  // last WHO_AM_I value read by mpuInit
