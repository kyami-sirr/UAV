#include "fc_pid.h"
#include <cmath>
#include "fc_math.h"

namespace qn {

static float clampDt(float dt) { return constrainf(dt, 0.0002f, 0.02f); }

void AxisRatePid::init(float p_, float i_, float d_, float lpf_hz, float sample_hz, float il, float sl) {
  p = p_; i = i_; d = d_; iterm_limit = il; sum_limit = sl;
  dlpf.initLpf(lpf_hz, sample_hz);
  reset();
}

void AxisRatePid::reset() {
  p_term = i_term = d_term = last_out = 0;
  dlpf.reset();
  primed = false;
}

float AxisRatePid::update(float sp, float gyro, float dt, bool saturated, bool iterm_enabled) {
  if (!std::isfinite(dt) || !std::isfinite(sp) || !std::isfinite(gyro)) return last_out;
  dt = clampDt(dt);
  float err = sp - gyro;
  p_term = p * err;
  bool unwind = (err > 0 && i_term < 0) || (err < 0 && i_term > 0);
  if ((iterm_enabled && !saturated) || unwind)
    i_term = constrainf(i_term + err * dt * i, -iterm_limit, iterm_limit);
  float f = dlpf.apply(gyro);
  d_term = primed ? -d * (f - prev_gyro) / dt : 0.f;  // no D on the first sample
  prev_gyro = f;
  primed = true;
  last_out = constrainf(p_term + i_term + d_term, -sum_limit, sum_limit);
  return last_out;
}

float angleToRate(float target, float measured, float angle_p, float max_rate) {
  return constrainf((target - measured) * angle_p, -max_rate, max_rate);
}

void NavPid::init(float p_, float i_, float d_, float lpf, float ol, float il) {
  p = p_; i = i_; d = d_; d_lpf_hz = lpf; out_limit = ol; i_limit = il;
  reset(0.f);
  primed = false;
}

void NavPid::reset(float m) {
  i_term = d_term = last_out = 0;
  prev_meas = m;
  dlpf.reset(0.f);
  primed = true;
}

float NavPid::update(float sp, float m, float dt, bool freeze_i) {
  if (!std::isfinite(dt) || !std::isfinite(sp) || !std::isfinite(m)) return last_out;
  dt = clampDt(dt);
  if (!primed) { prev_meas = m; primed = true; }
  float err = sp - m;
  if (!freeze_i) i_term = constrainf(i_term + err * i * dt, -i_limit, i_limit);
  dlpf.setCutoff(d_lpf_hz, dt);
  d_term = -d * dlpf.apply((m - prev_meas) / dt);
  prev_meas = m;
  last_out = constrainf(p * err + i_term + d_term, -out_limit, out_limit);
  return last_out;
}

}  // namespace qn
