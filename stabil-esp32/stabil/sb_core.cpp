#include "sb_core.h"
#include <cmath>
#include <cstdio>

namespace sb {

static const float kDt = 0.001f, kFs = 1000.f;

void Core::init(const Settings& s) {
  s_ = s;
  t_ = Telemetry{};
  t_.last_disarm = "";
  cal_.start(2000);
  ahrs_.init(s_);
  for (int i = 0; i < 3; i++) { glpf_[i].init(s_.gyro_lpf_hz, kDt); alpf_[i].init(s_.acc_lpf_hz, kDt); }
  notch_.init(s_, kFs);
  pid_[0].init(s_.rate_rp_p, s_.rate_rp_i, s_.rate_rp_d, s_.rate_rp_ff, s_.dterm_lpf_hz, kFs, s_.iterm_limit, s_.iterm_relax_dps);
  pid_[1] = pid_[0];
  pid_[2].init(s_.rate_y_p, s_.rate_y_i, s_.rate_y_d, 0, s_.dterm_lpf_hz, kFs, s_.iterm_limit, s_.iterm_relax_dps);
  armed_ = sat_ = imu_ok_ = have_t_ = false;
  thr_ = thr_target_ = 1000; armed_s_ = 0;
  for (int i = 0; i < 3; i++) { ovr_on_[i] = false; ovr_[i] = 0; }
  last_gyro_ = {0, 0, 0};
  alpf_[0].reset(0); alpf_[1].reset(0); alpf_[2].reset(-1);
}

void Core::reconfigure(const Settings& s) {
  if (armed_) return;
  const GyroCal cal = cal_;
  const Ahrs ahrs = ahrs_;
  const Telemetry t = t_;
  init(s);
  cal_ = cal; ahrs_ = ahrs;  // ahrs_ points at this->s_, which init() just refreshed
  t_ = t;
}

void Core::setGainsLive(const Settings& s) {
  s_.angle_p = s.angle_p; s_.max_rate_rp = s.max_rate_rp; s_.max_rate_y = s.max_rate_y;
  s_.rate_rp_p = s.rate_rp_p; s_.rate_rp_i = s.rate_rp_i; s_.rate_rp_d = s.rate_rp_d; s_.rate_rp_ff = s.rate_rp_ff;
  s_.rate_y_p = s.rate_y_p; s_.rate_y_i = s.rate_y_i; s_.rate_y_d = s.rate_y_d;
  s_.hover_thr_us = s.hover_thr_us; s_.thr_ramp_us_s = s.thr_ramp_us_s; s_.ahrs_kp = s.ahrs_kp; s_.ahrs_ki = s.ahrs_ki;
  s_.thrust_linear = s.thrust_linear; s_.iterm_limit = s.iterm_limit; s_.at_step_dps = s.at_step_dps; s_.at_step_ms = s.at_step_ms;
  for (int a = 0; a < 2; a++) { pid_[a].setGains(s_.rate_rp_p, s_.rate_rp_i, s_.rate_rp_d, s_.rate_rp_ff); pid_[a].iterm_limit = s_.iterm_limit; }
  pid_[2].setGains(s_.rate_y_p, s_.rate_y_i, s_.rate_y_d, 0); pid_[2].iterm_limit = s_.iterm_limit;
}

bool Core::cmdArm(char* why, int n) {
  auto no = [&](const char* m) { std::snprintf(why, n, "%s", m); return false; };
  if (armed_) return no("sudah armed");
  if (!imu_ok_) return no("IMU gagal / tidak terbaca");
  if (!cal_.done()) return no("kalibrasi gyro belum selesai, jangan sentuh drone");
  const float tilt = std::fmax(std::fabs(ahrs_.rollDeg()), std::fabs(ahrs_.pitchDeg()));
  if (tilt > s_.tilt_disarm_deg) return no("terlalu miring");
  armed_ = true; armed_s_ = 0; arm_limit_s_ = s_.max_arm_s;
  thr_ = 1000; thr_target_ = s_.motor_idle_us;  // spin up from stopped, never a jump to idle
  yaw_target_ = ahrs_.headingDeg() * DEG2RAD;
  for (RatePid& p : pid_) p.reset();
  for (int i = 0; i < 3; i++) ovr_on_[i] = false;
  sat_ = false;
  t_.last_disarm = "";
  return true;
}

void Core::cmdDisarm(const char* reason) {
  if (armed_ || reason[0] == 'K') t_.last_disarm = reason;
  armed_ = false; thr_ = thr_target_ = 1000;
  for (int i = 0; i < 3; i++) ovr_on_[i] = false;
}

void Core::setThrottleTarget(float us) { thr_target_ = constrainf(us, s_.motor_idle_us, s_.motor_max_us); }

void Core::setRateOverride(int axis, float dps, bool on) { ovr_[axis] = dps; ovr_on_[axis] = on; }

void Core::step(const CoreIn& in, CoreOut* out) {
  if (have_t_) {
    const uint32_t dt = in.t_us - last_t_us_;
    if (dt > t_.dt_max_us && dt < 1000000) t_.dt_max_us = dt;
  }
  last_t_us_ = in.t_us; have_t_ = true;
  t_.t_ms = in.t_us / 1000;
  for (auto& m : out->motor_us) m = 1000;

  imu_ok_ = in.imu_ok;
  if (!imu_ok_) {
    if (armed_) cmdDisarm("IMU GAGAL");
    t_.armed = false;
    for (int i = 0; i < 4; i++) t_.m[i] = 1000;
    return;
  }
  Vec3 g = mapGyroRaw(in.gyr_raw);
  if (inject_on_) { g.x = inject_; inject_on_ = false; }
  if (!std::isfinite(g.x) || !std::isfinite(g.y) || !std::isfinite(g.z)) { g = last_gyro_; t_.bad_samples++; }
  last_gyro_ = g;
  Settings acc_s = s_;
  acc_unoff_ = mapAccRaw(in.acc_raw, (acc_s.acc_off_x = acc_s.acc_off_y = acc_s.acc_off_z = 0, acc_s));
  const Vec3 a_raw = mapAccRaw(in.acc_raw, s_);
  const Vec3 a{alpf_[0].apply(a_raw.x), alpf_[1].apply(a_raw.y), alpf_[2].apply(a_raw.z)};

  if (!cal_.done()) {
    if (cal_.failed()) cal_.start(2000);  // moved too often: keep trying while disarmed (as QuadNav)
    cal_.feed(g, a_raw);
    if (cal_.done()) ahrs_.reset(a, {0, 0, 0});
    t_.armed = false;
    return;
  }
  const Vec3 b = cal_.bias();
  float gf[3] = {glpf_[0].apply(g.x - b.x), glpf_[1].apply(g.y - b.y), glpf_[2].apply(g.z - b.z)};
  gf[0] = notch_.apply(0, gf[0]);
  gf[1] = notch_.apply(1, gf[1]);
  notch_.update();
  ahrs_.update(kDt, Vec3{gf[0], gf[1], gf[2]} * DEG2RAD, a, false, {0, 0, 0}, armed_);

  t_.roll = ahrs_.rollDeg(); t_.pitch = ahrs_.pitchDeg(); t_.yaw_deg = ahrs_.headingDeg();
  t_.gyro_raw[0] = g.x - b.x; t_.gyro_raw[1] = g.y - b.y; t_.gyro_raw[2] = g.z - b.z;
  for (int i = 0; i < 3; i++) t_.gyro_f[i] = gf[i];
  for (int i = 0; i < 2; i++) t_.notch_hz[i] = notch_.active(i) ? notch_.centerHz(i) : 0;

  if (armed_) {
    armed_s_ += kDt;
    if (armed_s_ >= arm_limit_s_) cmdDisarm("WAKTU HABIS");
    else if (std::fmax(std::fabs(t_.roll), std::fabs(t_.pitch)) > s_.tilt_disarm_deg) cmdDisarm("MIRING");
  }
  t_.armed = armed_;
  if (!armed_) {
    for (int i = 0; i < 3; i++) t_.sp[i] = t_.pid[i] = 0;
    for (int i = 0; i < 4; i++) t_.m[i] = 1000;
    t_.thr = 1000;
    return;
  }

  const float ramp = s_.thr_ramp_us_s * kDt;
  thr_ += constrainf(thr_target_ - thr_, -ramp, ramp);
  if (thr_ < s_.motor_idle_us) {  // spin-up below idle: equal on all motors, no control yet
    const uint16_t u = (uint16_t)std::lround(thr_);
    for (int i = 0; i < 4; i++) { out->motor_us[i] = u; t_.m[i] = u; t_.sp[i % 3] = t_.pid[i % 3] = 0; }
    for (RatePid& p : pid_) p.reset();
    yaw_target_ = ahrs_.headingDeg() * DEG2RAD;  // no yaw jump when control resumes
    t_.thr = thr_;
    return;
  }
  const Vec3 e = attitudeErrorRad(ahrs_.q(), levelTarget(yaw_target_));
  const float lim[3] = {s_.max_rate_rp, s_.max_rate_rp, s_.max_rate_y};
  const float ev[3] = {e.x, e.y, e.z};
  float sp[3];
  for (int i = 0; i < 3; i++) {
    sp[i] = ovr_on_[i] ? ovr_[i] : constrainf(ev[i] * RAD2DEG * s_.angle_p, -lim[i], lim[i]);
    if (ovr_on_[i] && i == 2) yaw_target_ = ahrs_.headingDeg() * DEG2RAD;  // yaw twitch: hold the new heading
  }
  const bool iterm = thr_ >= s_.hover_thr_us - 50;  // on the rig stops the I-term would wind up during the ramp
  float u[3];
  for (int i = 0; i < 3; i++) { u[i] = pid_[i].update(sp[i], gf[i], kDt, sat_, iterm); t_.sp[i] = sp[i]; t_.pid[i] = u[i]; }
  const MixOut mo = mix(thr_, u[0], u[1], u[2], s_);
  sat_ = mo.saturated;
  for (int i = 0; i < 4; i++) { out->motor_us[i] = mo.us[i]; t_.m[i] = mo.us[i]; }
  t_.thr = thr_;
}

}  // namespace sb
