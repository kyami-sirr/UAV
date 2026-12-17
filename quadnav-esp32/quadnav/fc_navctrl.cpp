#include "fc_navctrl.h"
#include <cmath>

namespace qn {

void AltController::init(const Settings& s) {
  s_ = s;
  pid_.init(s.vz_p, s.vz_i, s.vz_d, 5.f, 400.f, 250.f);
  target_alt_ = target_vz_ = 0; rate_mode_ = false;
}

void AltController::reset(float alt_up, float vz_up, float cur_thr) {
  target_alt_ = alt_up; target_vz_ = 0; rate_mode_ = false;
  pid_.reset(vz_up);
  sat_ = 0;
  // Back-compute I so the first output equals cur_thr (tilt assumed level, target vz 0).
  pid_.i_term = constrainf(cur_thr - s_.hover_thr_us + s_.vz_p * vz_up, -pid_.i_limit, pid_.i_limit);
}

float AltController::update(float dt, float alt, float vz, float tilt_cos) {
  if (!rate_mode_) target_vz_ = constrainf(s_.alt_p * (target_alt_ - alt), -s_.max_descent, s_.max_climb);
  float err = target_vz_ - vz;
  // Conditional integration: freeze I while last output was clamped in the direction the error pushes.
  float u = pid_.update(target_vz_, vz, dt, (sat_ > 0 && err > 0) || (sat_ < 0 && err < 0));
  float thr = (s_.hover_thr_us + u) / fmaxf(tilt_cos, 0.7f);
  float out = constrainf(thr, s_.motor_idle_us, s_.throttle_max_us);
  sat_ = thr > out ? 1 : (thr < out ? -1 : 0);
  return out;
}

void PosController::init(const Settings& s) {
  s_ = s;
  float amax = GRAVITY * tanf(s.nav_max_bank * DEG2RAD);
  pn_.init(s.vel_p, s.vel_i, s.vel_d, s.vel_d_lpf_hz, amax, amax * 0.5f);
  pe_.init(s.vel_p, s.vel_i, s.vel_d, s.vel_d_lpf_hz, amax, amax * 0.5f);
  tn_ = te_ = ffn_ = ffe_ = 0;
}

void PosController::reset() {
  pn_.reset(0.f); pe_.reset(0.f);
  pn_.primed = pe_.primed = false;  // first update seeds prev_meas: no D kick when moving
  ffn_ = ffe_ = 0;
}

void PosController::update(float dt, Vec3 pos, Vec3 vel, float hdg, float* roll_deg, float* pitch_deg) {
  float vn = s_.pos_p * (tn_ - pos.x) + ffn_, ve = s_.pos_p * (te_ - pos.y) + ffe_;
  float m = hypotf(vn, ve);
  if (m > speed_limit_ && m > 0) { vn *= speed_limit_ / m; ve *= speed_limit_ / m; }
  float an = pn_.update(vn, vel.x, dt, false), ae = pe_.update(ve, vel.y, dt, false);
  float amax = GRAVITY * tanf(s_.nav_max_bank * DEG2RAD);
  float am = hypotf(an, ae);
  if (am > amax) { an *= amax / am; ae *= amax / am; }
  float c = cosf(hdg), sn = sinf(hdg);
  float fwd = an * c + ae * sn, right = -an * sn + ae * c;
  *pitch_deg = constrainf(-atanf(fwd / GRAVITY) * RAD2DEG, -s_.nav_max_bank, s_.nav_max_bank);
  *roll_deg = constrainf(atanf(right / GRAVITY) * RAD2DEG, -s_.nav_max_bank, s_.nav_max_bank);
}

}  // namespace qn
