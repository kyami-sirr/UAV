// Rate PID (dps in, µs out), angle P controller, generic nav PID.
#pragma once
#include "fc_filter.h"

namespace qn {

struct AxisRatePid {
  float p = 0, i = 0, d = 0, iterm_limit = 0, sum_limit = 0;
  float p_term = 0, i_term = 0, d_term = 0;
  Biquad dlpf;
  float prev_gyro = 0, last_out = 0;
  bool primed = false;
  void init(float p, float i, float d, float dterm_lpf_hz, float sample_hz, float iterm_limit, float sum_limit);
  float update(float setpoint_dps, float gyro_dps, float dt, bool saturated, bool iterm_enabled);
  void reset();
};

float angleToRate(float target_deg, float measured_deg, float angle_p, float max_rate);

struct NavPid {
  float p = 0, i = 0, d = 0, d_lpf_hz = 0, out_limit = 0, i_limit = 0;
  float i_term = 0, d_term = 0, prev_meas = 0, last_out = 0;
  Pt1 dlpf;
  bool primed = false;
  void init(float p, float i, float d, float d_lpf_hz, float out_limit, float i_limit);
  float update(float setpoint, float measurement, float dt, bool freeze_i);
  void reset(float measurement);
};

}  // namespace qn
