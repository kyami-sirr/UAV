// Mahony quaternion AHRS following INAV imu.c. q rotates body (FRD) -> earth (NED).
#pragma once
#include "fc_math.h"
#include "fc_settings.h"

namespace qn {

class Ahrs {
 public:
  void init(const Settings& s);
  void reset(Vec3 acc_g, Vec3 mag /*may be zero*/);
  void update(float dt, Vec3 gyro_rad, Vec3 acc_g, bool mag_valid, Vec3 mag, bool armed);
  const Quat& q() const { return q_; }
  float rollDeg() const;
  float pitchDeg() const;
  float headingDeg() const;            // 0..360, includes mag_decl_deg
  Vec3 accEarthNed(Vec3 acc_g) const;  // kinematic acceleration, m/s^2 NED
  bool healthy() const { return healthy_; }

 private:
  const Settings* s_ = nullptr;
  Quat q_ = Quat::identity();
  Vec3 bias_{0, 0, 0};  // integral term, rad/s
  float since_reset_ = 0;
  bool healthy_ = true;
};

}  // namespace qn
