// PC 6-DOF plant for closed-loop scenarios: the F450 model flying free, or bolted to a ball-joint rig.
#pragma once
#include <cstdint>
#include "fc_core.h"

namespace sim {

enum class PlantMode { Free, BallJointRig };

class Plant {
 public:
  static constexpr int32_t HOME_LAT = -62001234, HOME_LON = 1068166000;
  static constexpr float PIVOT_D = 0.075f;  // rig pivot below the CoM, m
  static constexpr float STOP_DEG = 60.f;   // rig mechanical stops

  qn::Vec3 wind{0, 0, 0};  // NED m/s (Free only)
  bool held = false;       // rig: a hand holds the frame level (boot calibration, before spin-up)
  bool hit_stop = false;   // rig: latched once a stop was touched

  void reset(PlantMode mode, int seed);
  void step(float dt, const uint16_t motor_us[4]);  // physical PWM
  qn::CoreInputs sensors(uint32_t now_us, const qn::RcInput& rc);
  qn::Vec3 truePos() const { return pos_; }
  qn::Quat trueAtt() const { return q_; }
  qn::GeoRef home() const { return home_; }
  float tiltDeg() const;  // max(|roll|, |pitch|)

 private:
  float gauss();
  void groundContact();

  PlantMode mode_ = PlantMode::Free;
  uint32_t rng_ = 1;
  qn::GeoRef home_{};
  double t_ = 0;  // s
  qn::Vec3 pos_{0, 0, 0}, vel_{0, 0, 0}, acc_{0, 0, 0}, w_{0, 0, 0};  // w: body rad/s
  qn::Quat q_ = qn::Quat::identity();
  float thrust_[4] = {0, 0, 0, 0};
  static constexpr int RING = 256;  // 1 ms truth history for the 100 ms GPS latency
  qn::Vec3 ring_p_[RING], ring_v_[RING];
  int ring_n_ = 0;
  long gps_epoch_ = -1, baro_tick_ = -1, mag_tick_ = -1;
};

}  // namespace sim
