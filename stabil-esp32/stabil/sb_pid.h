// Rate PID (dps in, µs out) with Betaflight features, and the PX4 quaternion attitude error.
#pragma once
#include "sb_filter.h"
#include "sb_math.h"

namespace sb {

struct RatePid {
  float p = 0, i = 0, d = 0, ff = 0, iterm_limit = 0, relax_dps = 0, dt_nom = 0.001f;
  float p_term = 0, i_term = 0, d_term = 0, f_term = 0, last_out = 0;
  Pt1 dlpf, ff_lpf, relax_lpf;
  float prev_meas = 0, prev_sp = 0;
  bool primed = false;
  void init(float p, float i, float d, float ff, float dterm_lpf_hz, float sample_hz, float iterm_limit, float relax_dps);
  void setGains(float p, float i, float d, float ff);  // live: keeps the I-term
  float update(float sp_dps, float gyro_dps, float dt, bool saturated, bool iterm_enabled);
  void reset();
};

// Body-frame rotation vector (rad) that takes q_est to q_target, shortest path.
Vec3 attitudeErrorRad(const Quat& q_est, const Quat& q_target);
Quat levelTarget(float yaw_rad);

}  // namespace sb
