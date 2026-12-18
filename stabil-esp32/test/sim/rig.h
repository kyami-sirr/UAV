// Ball-joint rig model for closed-loop tests: rigid quad on a pivot 3 cm below the CG (unstable),
// stops at +-20 deg, first-order motor lag, gyro noise + 105 Hz vibration tone + bias.
#pragma once
#include <cstdint>
#include <random>

class RigSim {
 public:
  explicit RigSim(uint32_t seed = 1) : rng_(seed) {}
  void reset(float roll0_deg, float pitch0_deg);
  void step(float dt, const uint16_t us[4]);
  void imuRaw(int16_t acc[3], int16_t gyr[3]);  // MPU9250 raw (+-500 dps, +-8 g), sensor axes
  float rollDeg() const, pitchDeg() const, yawDeg() const;
  float rate(int axis) const { return w_[axis]; }  // deg/s
  void push(int axis, float deg_s) { w_[axis] += deg_s; }  // disturbance
  void setAngle(int axis, float deg) { a_[axis] = deg; }
  float vib_amp = 8.f, vib_hz = 105.f, noise = 0.3f, motor_tau = 0.04f;

 private:
  std::mt19937 rng_;
  float a_[3] = {}, w_[3] = {}, thrust_[4] = {}, t_ = 0;
};
