// Onboard virtual translation model for rig mode: fakes pos/vel/GPS/baro from the real
// attitude and the commanded motor PWM. Also holds the shared F450 constants (sim reuses them).
#pragma once
#include <cstdint>
#include "fc_math.h"
#include "fc_settings.h"
#include "fc_ubx.h"

namespace qn {

namespace f450 {
constexpr float MASS = 0.945f;   // kg
constexpr float ARM = 0.225f;    // m
constexpr float IXX = 8.398e-3f, IYY = 8.588e-3f, IZZ = 16.926e-3f;  // kg m^2
constexpr float MOTOR_TAU = 0.05f;
constexpr float YAW_TORQUE_K = 0.016f;  // m, yaw torque = K * thrust
constexpr float MOTOR_SCALE[4] = {0.985f, 0.957f, 1.100f, 0.957f};  // M1 FL, M2 RL, M3 RR, M4 FR
// Drag per NED axis (N, E, Down)
constexpr float DRAG_LIN[3] = {0.20f, 0.20f, 0.50f};
constexpr float DRAG_QUAD[3] = {0.03f, 0.03f, 0.05f};
// Thrust in newtons for motor index 0..3 at command us.
float thrustN(int motor_idx, float us);
}  // namespace f450

class RigSim {
 public:
  void init(const Settings& s);
  void reset(const GeoRef& home);
  void step(float dt, const float motor_cmd_us[4], const Quat& q_body_to_ned);
  Vec3 pos() const { return pos_; }
  Vec3 vel() const { return vel_; }
  Vec3 accKinematic() const { return acc_; }  // NED m/s^2 actually applied this step
  bool onGround() const { return on_ground_; }
  bool gpsReady(uint32_t now_ms);  // 5 Hz; latches the (delayed, noisy) solution
  GpsSolution gps() const { return gps_; }
  float baroAltUp();  // metres, noisy

 private:
  static constexpr int RING = 256;
  float gauss();
  uint32_t rnd();
  struct Snap { float t; Vec3 p, v; };
  Snap at(float t) const;

  Vec3 wind_{0, 0, 0}, pos_{0, 0, 0}, vel_{0, 0, 0}, acc_{0, 0, 0};
  float thrust_[4] = {0, 0, 0, 0};
  bool on_ground_ = true;
  GeoRef home_{};
  uint32_t rng_ = 1;
  float t_ = 0, last_push_ = -1;
  Snap ring_[RING];
  int head_ = 0, count_ = 0;
  GpsSolution gps_{};
  uint32_t last_gps_ms_ = 0;
  bool gps_started_ = false;
};

}  // namespace qn
