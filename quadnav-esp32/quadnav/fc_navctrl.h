// Altitude (throttle) and horizontal position (roll/pitch) controllers.
#pragma once
#include "fc_math.h"
#include "fc_pid.h"
#include "fc_settings.h"

namespace qn {

class AltController {
 public:
  void init(const Settings& s);
  void reset(float alt_up, float vz_up, float current_throttle_us);
  void setTargetAlt(float alt_up) { target_alt_ = alt_up; rate_mode_ = false; }
  void setClimbRate(float vz_up) { target_vz_ = vz_up; rate_mode_ = true; }
  float update(float dt, float alt_up, float vz_up, float tilt_cos);
  float targetAlt() const { return target_alt_; }
  float targetVz() const { return target_vz_; }
 private:
  Settings s_{};
  NavPid pid_;
  float target_alt_ = 0, target_vz_ = 0;
  bool rate_mode_ = false;
  int sat_ = 0;
};

class PosController {
 public:
  void init(const Settings& s);
  void reset();
  void setTarget(float n, float e) { tn_ = n; te_ = e; }
  void setVelocityFeedForward(float vn, float ve, float speed_limit) { ffn_ = vn; ffe_ = ve; speed_limit_ = speed_limit; }
  void update(float dt, Vec3 pos, Vec3 vel, float heading_rad, float* roll_deg, float* pitch_deg);
 private:
  Settings s_{};
  NavPid pn_, pe_;
  float tn_ = 0, te_ = 0, ffn_ = 0, ffe_ = 0, speed_limit_ = 2;
};

}  // namespace qn
