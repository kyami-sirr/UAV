#include "sb_autotune.h"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>

namespace sb {

static const float kDt = 0.001f, kWindow = 0.3f, kLevelDeg = 3, kLevelRate = 15, kAbortDeg = 15;
static const int kTwitches = 4, kMaxRounds = 12;
static const char* const kAxis[3] = {"ROLL", "PITCH", "YAW"};

void Autotune::say(const char* fmt, ...) {
  va_list ap; va_start(ap, fmt); std::vsnprintf(msg_, sizeof msg_, fmt, ap); va_end(ap);
}

float Autotune::stepDps() const { return axis_ == 2 ? 0.67f * saved_.at_step_dps : saved_.at_step_dps; }

static float median4(float v[4]) {
  float t[4] = {v[0], v[1], v[2], v[3]};
  std::sort(t, t + 4);
  return 0.5f * (t[1] + t[2]);
}

void Autotune::start(Core& c, Settings& s, uint8_t mask) {
  saved_ = s; mask_ = mask & 7; finished_ = false; done_rp_ = false; angle_rp_ = 0;
  for (auto& r : res_) r[0] = r[1] = r[2] = 0;
  axis_ = -1;
  // three axes take minutes, doubled by cooling rests; kill/any byte still stop it
  c.setSessionArmLimit(std::fmax(s.max_arm_s, s.at_off_s > 0 ? 1800.f : 600.f));
  on_s_ = 0;
  state_ = St::WaitLevel;
  for (axis_ = 0; axis_ < 3 && !(mask_ & (1 << axis_)); axis_++) {}
  if (axis_ >= 3) { state_ = St::Idle; say("tidak ada sumbu"); return; }
  beginAxis(c, s);
}

void Autotune::beginAxis(Core& c, Settings& s) {
  const bool yaw = axis_ == 2;
  p_ = yaw ? s.rate_y_p : s.rate_rp_p;
  d_ = yaw ? s.rate_y_d : s.rate_rp_d;
  if (d_ < 0.005f) d_ = yaw ? 0.005f : 0.01f;  // a zero D would never grow
  good_p_ = p_; good_d_ = d_;
  // Safety rail: one autotune may not take the gains far past what is known to fly (sim/noise can mislead it).
  p_cap_ = 3 * p_; d_cap_ = 4 * d_;
  phase_ = Ph::D; round_ = 0; twitch_ = 0;
  state_ = St::WaitLevel; wait_s_ = level_s_ = 0;
  apply(c, s);
  say("%s D mulai %.4f", kAxis[axis_], d_);
}

void Autotune::apply(Core& c, Settings& s) {
  if (axis_ == 2) { s.rate_y_p = p_; s.rate_y_d = d_; }
  else { s.rate_rp_p = p_; s.rate_rp_d = d_; }
  c.setGainsLive(s);
}

void Autotune::abort(Core& c, Settings& s, const char* why) {
  if (state_ == St::Idle) return;
  c.setRateOverride(axis_ < 3 ? axis_ : 0, 0, false);
  s = saved_;
  c.setGainsLive(s);
  state_ = St::Idle; finished_ = false;
  say("AUTOTUNE BATAL: %s (gain dikembalikan)", why);
}

void Autotune::step(Core& c, Settings& s) {
  if (state_ == St::Idle) return;
  const Telemetry& t = c.t();
  if (!t.armed) { abort(c, s, "DISARM"); return; }
  const float k5 = 1 - std::exp(-2 * 3.14159265f * 5 * kDt);
  for (int i = 0; i < 3; i++) calm_[i] += k5 * (t.gyro_f[i] - calm_[i]);
  const float k25 = 1 - std::exp(-2 * 3.14159265f * 25 * kDt);
  const int ax = axis_ >= 0 && axis_ < 3 ? axis_ : 0;
  meas1_ += k25 * (t.gyro_f[ax] - meas1_); meas_ += k25 * (meas1_ - meas_);

  if (state_ == St::Rest) {  // rest time counts once the motors have actually stopped
    if (t.thr <= 1000.5f) rest_s_ += kDt;
    if (rest_s_ >= saved_.at_off_s) {
      state_ = St::Warn; rest_s_ = 0;
      c.restAt(saved_.motor_idle_us - 1);  // just below idle: all motors equal, no control kick while leaning
      say("AWAS: motor akan menyala lagi (aba-aba putar pelan)");
    }
    return;
  }
  if (state_ == St::Warn) {  // slow spin at idle for 2 s, stop for 1.5 s, then back to hover
    rest_s_ += kDt;
    if (rest_s_ >= 3.5f) {
      c.setThrottleTarget(resume_thr_);
      state_ = St::WaitLevel; wait_s_ = level_s_ = 0; on_s_ = 0;
      say("%s lanjut (P %.3f D %.4f)", kAxis[axis_], p_, d_);
    } else if (rest_s_ >= 2.0f) {
      c.rest();
    }
    return;
  }

  // still spinning up after a rest: the drone may lean on the rig stop until control has thrust
  if (state_ == St::WaitLevel && t.thr < c.thrTarget() - 1) { wait_s_ = level_s_ = 0; return; }
  if (std::fmax(std::fabs(t.roll), std::fabs(t.pitch)) > kAbortDeg) { abort(c, s, "MIRING"); return; }
  on_s_ += kDt;

  if (state_ == St::WaitLevel) {
    if (saved_.at_off_s > 0 && on_s_ >= saved_.at_on_s) {  // only between twitches, measurements kept
      resume_thr_ = c.thrTarget(); rest_s_ = 0; state_ = St::Rest;
      c.rest();
      say("ISTIRAHAT %.0f s: motor berhenti pelan untuk mendinginkan, lalu menyala lagi dengan aba-aba", saved_.at_off_s);
      return;
    }
    wait_s_ += kDt;
    const bool level = std::fabs(t.roll) < kLevelDeg && std::fabs(t.pitch) < kLevelDeg &&
                       std::fabs(calm_[0]) < kLevelRate && std::fabs(calm_[1]) < kLevelRate &&
                       std::fabs(calm_[2]) < kLevelRate;
    level_s_ = level ? level_s_ + kDt : 0;
    if (wait_s_ > 10) { abort(c, s, "TIDAK STABIL"); return; }
    if (level_s_ >= 0.5f) {
      state_ = St::Twitch; tw_s_ = 0; peak_ = 0; min_after_ = 1e9f; rise_s_ = 0;
      c.setRateOverride(axis_, stepDps(), true);
    }
    return;
  }

  // Twitch: step held for at_step_ms, response recorded for kWindow
  tw_s_ += kDt;
  const float r = meas_, stp = stepDps();
  if (r > peak_) { peak_ = r; min_after_ = r; }
  else if (tw_s_ * 1000 < saved_.at_step_ms) min_after_ = std::fmin(min_after_, r);
  if (rise_s_ == 0 && r >= 0.63f * stp) rise_s_ = tw_s_;
  if (tw_s_ * 1000 >= saved_.at_step_ms) c.setRateOverride(axis_, 0, false);
  if (tw_s_ < kWindow) return;

  peaks_[twitch_] = peak_;
  bounces_[twitch_] = peak_ > 1 ? (peak_ - min_after_) / peak_ : 0;
  rises_[twitch_] = rise_s_ > 0 ? rise_s_ : saved_.at_step_ms / 1000.f;
  state_ = St::WaitLevel; wait_s_ = level_s_ = 0;
  if (++twitch_ < kTwitches) return;
  twitch_ = 0;

  const float peak = median4(peaks_), bounce = median4(bounces_), rise = median4(rises_);
  if (phase_ == Ph::D) {
    if (bounce < 0.10f && round_ < kMaxRounds && d_ * 1.25f <= d_cap_) { good_d_ = d_; d_ *= 1.25f; round_++; apply(c, s); say("%s D naik %.4f", kAxis[axis_], d_); }
    else {
      d_ = good_d_ * 0.75f; phase_ = Ph::P; round_ = 0; apply(c, s);
      say("%s P mulai %.3f (D %.4f)", kAxis[axis_], p_, d_);
    }
    return;
  }
  const float overshoot = (peak - stp) / stp;
  if (overshoot < 0.10f && round_ < kMaxRounds && p_ * 1.2f <= p_cap_) { good_p_ = p_; rise_good_ = rise; p_ *= 1.2f; round_++; apply(c, s); say("%s P naik %.3f", kAxis[axis_], p_); return; }
  p_ = good_p_ * 0.75f;
  endAxis(c, s);
}

void Autotune::endAxis(Core& c, Settings& s) {
  const bool yaw = axis_ == 2;
  const float i = p_ * (yaw ? 0.5f : 1.5f);
  res_[axis_][0] = p_; res_[axis_][1] = i; res_[axis_][2] = d_;
  if (yaw) { s.rate_y_p = p_; s.rate_y_i = i; s.rate_y_d = d_; }
  else {
    // roll and pitch share rate_rp_*: keep the more conservative of the two
    if (done_rp_) { p_ = std::fmin(p_, res_[0][0] > 0 ? res_[0][0] : p_); d_ = std::fmin(d_, res_[0][2] > 0 ? res_[0][2] : d_); }
    s.rate_rp_p = p_; s.rate_rp_i = p_ * 1.5f; s.rate_rp_d = d_;
    const float ap = constrainf(0.5f / std::fmax(rise_good_, 1e-3f), 2, std::fmin(8.f, 1.5f * saved_.angle_p));
    angle_rp_ = done_rp_ ? std::fmin(angle_rp_, ap) : ap;
    s.angle_p = angle_rp_;
    done_rp_ = true;
  }
  c.setGainsLive(s);
  for (axis_++; axis_ < 3 && !(mask_ & (1 << axis_)); axis_++) {}
  if (axis_ < 3) { beginAxis(c, s); return; }
  state_ = St::Idle; finished_ = true;
  c.cmdDisarm("AUTOTUNE SELESAI");
  say("AUTOTUNE SELESAI: rp P %.3f I %.3f D %.4f angle_p %.2f | yaw P %.3f I %.3f D %.4f (ketik save)",
      s.rate_rp_p, s.rate_rp_i, s.rate_rp_d, s.angle_p, s.rate_y_p, s.rate_y_i, s.rate_y_d);
}

}  // namespace sb
