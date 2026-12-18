#include "sb_pid.h"
#include <cmath>

namespace sb {

static const float kOutLimit = 500;

void RatePid::init(float p_, float i_, float d_, float ff_, float dterm_hz, float fs, float il, float relax) {
  setGains(p_, i_, d_, ff_);
  iterm_limit = il; relax_dps = relax; dt_nom = 1.f / fs;
  dlpf.init(dterm_hz, dt_nom);
  ff_lpf.init(30, dt_nom);
  relax_lpf.init(10, dt_nom);
  reset();
}

void RatePid::setGains(float p_, float i_, float d_, float ff_) { p = p_; i = i_; d = d_; ff = ff_; }

void RatePid::reset() {
  p_term = i_term = d_term = f_term = last_out = 0;
  dlpf.reset(0); ff_lpf.reset(0); relax_lpf.reset(0);
  prev_meas = prev_sp = 0;
  primed = false;
}

float RatePid::update(float sp, float meas, float dt, bool saturated, bool iterm_enabled) {
  if (!std::isfinite(dt) || !std::isfinite(sp) || !std::isfinite(meas)) return last_out;
  dt = constrainf(dt, 0.0002f, 0.02f);
  if (!primed) { dlpf.reset(meas); prev_meas = meas; prev_sp = sp; }
  const float err = sp - meas;
  p_term = p * err;

  // I-term relax (Betaflight): while the setpoint moves fast, I would only wind up into overshoot.
  float ki = i;
  if (relax_dps > 0) ki *= std::fmax(0.f, 1.f - std::fabs(sp - relax_lpf.apply(sp)) / relax_dps);
  const bool unwind = (err > 0 && i_term < 0) || (err < 0 && i_term > 0);
  if ((iterm_enabled && !saturated) || unwind)
    i_term = constrainf(i_term + err * dt * ki, -iterm_limit, iterm_limit);

  const float m = dlpf.apply(meas);
  d_term = primed ? -d * (m - prev_meas) / dt : 0.f;  // D on measurement: setpoint steps do not kick
  prev_meas = m;
  f_term = ff * ff_lpf.apply(primed ? (sp - prev_sp) / dt : 0.f);
  prev_sp = sp;
  primed = true;
  last_out = constrainf(p_term + i_term + d_term + f_term, -kOutLimit, kOutLimit);
  return last_out;
}

Vec3 attitudeErrorRad(const Quat& est, const Quat& target) {
  Quat qe = Quat{est.w, -est.x, -est.y, -est.z} * target;
  if (qe.w < 0) qe = Quat{-qe.w, -qe.x, -qe.y, -qe.z};
  const float s = std::sqrt(qe.x * qe.x + qe.y * qe.y + qe.z * qe.z);
  if (s < 1e-6f) return {2 * qe.x, 2 * qe.y, 2 * qe.z};
  const float k = 2.f * std::atan2(s, qe.w) / s;  // exact rotation vector, not the small-angle 2*sin
  return {k * qe.x, k * qe.y, k * qe.z};
}

Quat levelTarget(float yaw_rad) { return Quat::fromEuler(0, 0, yaw_rad); }

}  // namespace sb
