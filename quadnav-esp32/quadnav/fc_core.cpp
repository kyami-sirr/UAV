#include "fc_core.h"
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "fc_mixer.h"

namespace qn {

namespace {
constexpr int kStickDb = 20;       // µs centre deadband for roll/pitch/yaw sticks
constexpr int kTakeoverUs = 100;   // stick travel from the reference that counts as a takeover
constexpr uint32_t kNavPeriodUs = 20000;

void say(char* why, int len, const char* m) {
  if (why && len > 0) std::snprintf(why, len, "%s", m);
}
// Highest motor command: in rig mode the physical cap (rig_pwm_max) maps back to command rig_pwm_max + offset,
// so the mixer desaturates and flags saturation against the limit the ESCs really get.
float motorCap(const Settings& s) {
  return s.rig_mode ? std::fmin(s.motor_max_us, s.rig_pwm_max + s.rig_pwm_offset) : s.motor_max_us;
}
float throttleCap(const Settings& s) { return std::fmin(s.throttle_max_us, motorCap(s)); }
bool centred(uint16_t v) { return std::abs((int)v - 1500) <= kStickDb; }
// -1..1 with the centre deadband removed
float stick(uint16_t v) {
  int d = (int)v - 1500;
  if (std::abs(d) <= kStickDb) return 0;
  return constrainf((d > 0 ? d - kStickDb : d + kStickDb) / (500.f - kStickDb), -1, 1);
}
const char* reasonText(DisarmReason r) {
  switch (r) {
    case DisarmReason::Stick: return "STIK";
    case DisarmReason::Command: return "PERINTAH";
    case DisarmReason::Kill: return "KILL";
    case DisarmReason::Tilt: return "MIRING";
    case DisarmReason::RigTilt: return "RIG MIRING";
    case DisarmReason::Landed: return "MENDARAT";
    case DisarmReason::RcLostGround: return "RC HILANG DI DARAT";
    case DisarmReason::CalibFail: return "KALIBRASI GAGAL";
    case DisarmReason::ImuFail: return "IMU HILANG";
    default: return "-";
  }
}
}  // namespace

bool FlightCore::hereLatLon(int32_t* lat_e7, int32_t* lon_e7) const {
  if (!est_.xyValid() || !est_.homeSet()) return false;
  geoFromNE(est_.home(), est_.pos().x, est_.pos().y, lat_e7, lon_e7);
  return true;
}

uint16_t rigPwm(float cmd, const Settings& s) {
  if (!std::isfinite(cmd)) return 1000;
  float p = std::fmin(cmd - s.rig_pwm_offset, s.rig_pwm_max);
  return (uint16_t)std::lround(std::fmax(p, 1000.f));
}

void FlightCore::event(const char* fmt, ...) {
  char* e = tm_.events[tm_.event_seq % Telemetry::EVENTS];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(e, Telemetry::EVENT_LEN, fmt, ap);
  va_end(ap);
  tm_.event_seq++;
}

void FlightCore::applySettings() {
  const float fs = 1e6f / (float)s_.looptime_us, dt = 1.f / fs;
  for (int i = 0; i < 3; i++) {
    gyro_lpf_[i].setCutoff(s_.gyro_lpf_hz, dt);
    acc_lpf_[i].setCutoff(s_.acc_lpf_hz, dt);
    gyro_notch_[i].initNotch(s_.gyro_notch_hz, s_.gyro_notch_q, fs);
  }
  for (int i = 0; i < 2; i++)
    pid_[i].init(s_.rate_rp_p, s_.rate_rp_i, s_.rate_rp_d, s_.dterm_lpf_hz, fs, s_.iterm_limit, s_.pid_sum_limit);
  pid_[2].init(s_.rate_y_p, s_.rate_y_i, s_.rate_y_d, s_.dterm_lpf_hz, fs, s_.iterm_limit, s_.pid_sum_limit);
  Settings a = s_;
  a.throttle_max_us = throttleCap(s_);  // alt controller clamps and anti-winds-up at the real cap
  alt_.init(a);
  posc_.init(s_);
  rig_.init(s_);
  nav_.init(&s_);
}

// Boot-time init; settings changes are picked up again at every arm (applySettings), rate gains live in control().
void FlightCore::init(const Settings& s) {
  s_ = s;
  applySettings();
  ahrs_.init(s_);
  est_.init(s_);
  GeoRef h;
  geoSet(&h, s_.rig_home_lat_e7, s_.rig_home_lon_e7);
  rig_.reset(h);
  gcal_.start();
  calib_ = CalibState::Gyro;
  armed_ = flying_ = airborne_ = started_ = primed_ = false;
  auto_ = Auto::None;
  event("KALIBRASI GYRO, JANGAN DIGERAKKAN");
}

void FlightCore::step(const CoreInputs& in, CoreOutputs* out) {
  uint32_t dt_us = started_ ? in.now_us - last_us_ : (uint32_t)s_.looptime_us;
  if (!started_) { started_ = true; win_start_us_ = nav_us_ = in.now_us; }
  last_us_ = in.now_us;
  clock_us_ += dt_us;
  win_sum_ += (float)dt_us; win_n_++;
  if ((float)dt_us > win_max_) win_max_ = (float)dt_us;
  if ((float)dt_us > 1.5f * (float)s_.looptime_us) overruns_++;
  if (in.now_us - win_start_us_ >= 1000000u) {
    tm_.loop_dt_mean_us = win_sum_ / (float)win_n_;
    tm_.loop_dt_max_us = win_max_;
    win_sum_ = win_max_ = 0; win_n_ = 0; win_start_us_ = in.now_us;
  }
  const float dt = (float)dt_us * 1e-6f;  // every consumer clamps dt itself

  virt_rc_ = !s_.rx_enable && s_.rig_mode;
  if (virt_rc_) {
    // No receiver, rig only (v36 "R3 tanpa remot"): a still virtual RC -- throttle low, Angle, laptop
    // permission on -- so the laptop owns the drone. There is no RC failsafe: stop it with kill.
    // Throttle: low to arm and in Angle; centred once armed in a hold mode, where centre means "hold"
    // (low would be a descent command that lands the drone).
    for (int i = 0; i < 8; i++) ch_[i] = 1500;
    ch_[2] = (armed_ && mode_ != FlightMode::Angle) ? 1500 : 1000;
    ch_[4] = 1000; ch_[5] = 2000;
    rc_ok_ = true;
  } else {
    for (int i = 0; i < 8; i++) ch_[i] = in.rc.ch[i];
    rc_ok_ = s_.rx_enable && in.rc.frame_age_ms <= (uint32_t)s_.rc_timeout_ms && in.rc.ch[2] >= s_.rx_failsafe_us;
  }

  sensors(in, dt);
  if (in.now_us - nav_us_ >= kNavPeriodUs) {
    modeTick(in, std::fmin((float)(in.now_us - nav_us_) * 1e-6f, 0.1f));
    nav_us_ = in.now_us;
  }

  // tilt safety: on the rig the accelerometer sees gravity only, so its tilt is trusted too
  if (armed_) {
    float tilt = std::fmax(std::fabs(ahrs_.rollDeg()), std::fabs(ahrs_.pitchDeg()));
    const bool rig = s_.rig_mode;
    float an = acc_g_.norm();
    if (rig && an > 0.7f && an < 1.3f) {
      float ar = std::atan2(-acc_g_.y, -acc_g_.z) * RAD2DEG;
      float ap = std::atan2(acc_g_.x, std::hypot(acc_g_.y, acc_g_.z)) * RAD2DEG;
      tilt = std::fmax(tilt, std::fmax(std::fabs(ar), std::fabs(ap)));
    }
    tilt_s_ = tilt > (rig ? s_.rig_tilt_max : s_.max_tilt_disarm) ? tilt_s_ + dt : 0;
    if (tilt_s_ > 0.1f) disarm(rig ? DisarmReason::RigTilt : DisarmReason::Tilt);
  }

  // IMU loss: read errors, or a reset chip reading all zeros; the attitude would freeze
  if (armed_ && imu_bad_s_ > 0.05f) disarm(DisarmReason::ImuFail);

  control(dt, out);
  fillTelem(in, *out);
}

void FlightCore::sensors(const CoreInputs& in, float dt) {
  const uint32_t now_ms = (uint32_t)(clock_us_ / 1000);
  const bool rig = s_.rig_mode;
  bool zero = true;
  for (int i = 0; i < 3; i++) zero &= in.acc_raw[i] == 0 && in.gyr_raw[i] == 0;
  imu_bad_s_ = (!in.imu_ok || zero) ? imu_bad_s_ + dt : 0;
  imu_ok_ = in.imu_ok;
  if (in.imu_ok) {
    Vec3 g = mapGyroRaw(in.gyr_raw), a = mapAccRaw(in.acc_raw, s_);
    if (calib_ == CalibState::Gyro) {
      if (gcal_.feed(g, a)) {
        Vec3 b = gcal_.bias();
        s_.gyro_off_x = b.x; s_.gyro_off_y = b.y; s_.gyro_off_z = b.z;
        calib_ = CalibState::None;
        ahrs_.reset(acc_g_, mag_seen_ ? mag_ : Vec3{0, 0, 0});
        event("KALIBRASI GYRO SELESAI");
      } else if (gcal_.failed()) {
        event("KALIBRASI GYRO GAGAL, ULANG");
        gcal_.start();
      }
    } else if (calib_ == CalibState::Level &&
               lcal_.feed(a + Vec3{s_.acc_off_x, s_.acc_off_y, s_.acc_off_z})) {
      Vec3 o = lcal_.offset();
      s_.acc_off_x = o.x; s_.acc_off_y = o.y; s_.acc_off_z = o.z;
      calib_ = CalibState::None;
      event("KALIBRASI LEVEL SELESAI");
    }
    g = g - Vec3{s_.gyro_off_x, s_.gyro_off_y, s_.gyro_off_z};
    if (!primed_) for (int i = 0; i < 3; i++) acc_lpf_[i].reset((&a.x)[i]);
    for (int i = 0; i < 3; i++) {
      (&gyro_dps_.x)[i] = gyro_notch_[i].apply(gyro_lpf_[i].apply((&g.x)[i]));
      (&acc_g_.x)[i] = acc_lpf_[i].apply((&a.x)[i]);
    }
  }
  bool mag_valid = false;
  if (in.mag_new) {
    if (calib_ == CalibState::Mag) mcal_.feed(in.mag_raw);
    mag_ = mapMagRaw(in.mag_raw, s_);
    mag_seen_ = mag_valid = true;
    mag_ms_ = now_ms;
  }
  if (in.imu_ok) {
    if (!primed_) { ahrs_.reset(acc_g_, mag_seen_ ? mag_ : Vec3{0, 0, 0}); primed_ = true; }
    ahrs_.update(dt, gyro_dps_ * DEG2RAD, acc_g_, mag_valid, mag_, armed_);
  }

  // estimator: predict, then corrections from real or (rig) virtual sensors
  Vec3 a_ned = ahrs_.accEarthNed(acc_g_);
  if (rig) {
    rig_.step(dt, motor_cmd_, ahrs_.q());
    if (s_.rig_acc_inject) a_ned = a_ned + rig_.accKinematic();
  }
  est_.predict(dt, a_ned);
  if (in.baro_new && std::isfinite(in.baro_pa) && in.baro_pa > 1000.f) {
    if (baro_p0_ <= 0) baro_p0_ = in.baro_pa;
    real_baro_alt_ = 44330.f * (1.f - std::pow(in.baro_pa / baro_p0_, 0.1903f));
    if (!rig) { baro_alt_ = real_baro_alt_; est_.correctBaro(baro_alt_, now_ms); }
  }
  if (in.gps_new) {
    gps_ = in.gps;
    if (gps_.valid_fix && gps_.fix_type >= 3 && gps_.num_sv >= s_.gps_min_sats && gps_.hacc_m <= s_.max_eph) {
      gps_good_ms_ = now_ms; gps_good_seen_ = true;
      gps_good_lat_ = gps_.lat_e7; gps_good_lon_ = gps_.lon_e7;
      // only on the ground: a home set mid-air would send RTH/failsafe to wherever the fix came in
      if (!rig && armed_ && !airborne_ && !est_.homeSet()) { est_.setHomeXY(gps_good_lat_, gps_good_lon_); event("HOME DISET"); }
    }
    if (!rig) est_.correctGps(gps_, now_ms);
  }
  if (rig) {
    if (rig_.gpsReady(now_ms)) est_.correctGps(rig_.gps(), now_ms);
    if (now_ms - rig_baro_ms_ >= 20) {
      rig_baro_ms_ = now_ms;
      baro_alt_ = rig_.baroAltUp();
      est_.correctBaro(baro_alt_, now_ms);
    }
  }
  est_.update(now_ms);
}

bool FlightCore::laptopOk(char* why, int len) const {
  if (!rc_ok_) { say(why, len, "RC tidak valid"); return false; }
  if (ch_[5] <= 1500) { say(why, len, "saklar izin laptop CH6 OFF"); return false; }
  return true;
}

bool FlightCore::magFresh() const {
  return mag_seen_ && (uint32_t)(clock_us_ / 1000) - mag_ms_ < 1000;
}
bool FlightCore::navXyOk() const { return est_.xyValid() && (s_.rig_mode || magFresh()); }

bool FlightCore::armCheck(char* why, int len) const {
  const char* r = nullptr;
  if (!rc_ok_) r = "RC tidak valid";
  else if (ch_[2] >= 1050) r = "stik throttle belum di bawah";
  else if (calib_ != CalibState::None) r = "kalibrasi belum selesai";
  else if (mt_left_s_ > 0) r = "motor test sedang berjalan";
  else if (!imu_ok_ || imu_bad_s_ > 0 || !ahrs_.healthy()) r = "sensor IMU error";
  else if (std::fabs(ahrs_.rollDeg()) >= 25 || std::fabs(ahrs_.pitchDeg()) >= 25) r = "drone miring > 25 derajat";
  else if (vbat_ >= 3.f && vbat_ <= s_.bat_crit_v) r = "baterai kritis";
  if (r) { say(why, len, r); return false; }
  return true;
}

void FlightCore::doArm() {
  applySettings();
  const bool rig = s_.rig_mode;
  const uint32_t now_ms = (uint32_t)(clock_us_ / 1000);
  const bool fix = gps_good_seen_ && now_ms - gps_good_ms_ < 1500;  // fresh, not a stale valid_fix
  int32_t lat = s_.rig_home_lat_e7, lon = s_.rig_home_lon_e7;
  if (fix) { lat = gps_good_lat_; lon = gps_good_lon_; }  // cached: a later degraded epoch may hold 0/0
  est_.init(s_);
  if (rig) {
    GeoRef h;
    geoSet(&h, lat, lon);
    rig_.reset(h);
    baro_alt_ = 0;
  }
  // rig_home is for the virtual rig only; free flight waits for a real fix (sensors(): "HOME DISET")
  if (rig || fix) est_.setHome(lat, lon, baro_alt_);
  else { est_.setBaroZero(baro_alt_); event("HOME MENUNGGU FIX GPS"); }
  est_.correctBaro(baro_alt_, now_ms);  // re-seed z so takeoff is accepted right after arm
  est_.update(now_ms);
  armed_ = true;
  flying_ = airborne_ = laptop_mode_ = false;
  auto_ = Auto::None;
  failsafe_ = takeover_hold_ = false;
  alt_on_ = pos_on_ = alt_rate_ = z_lost_ = false;
  nav_.abort();
  thr_hi_s_ = landed_s_ = tilt_s_ = bat_crit_s_ = 0;
  bat_crit_done_ = false;
  fs_flags_ &= (uint8_t)~FS_BAT_CRIT;
  mt_left_s_ = 0;
  hdg_hold_ = ahrs_.headingDeg();
  event(rig ? "ARM (RIG MODE)" : "ARM");
}

void FlightCore::disarm(DisarmReason r) {
  if (!armed_) return;
  armed_ = flying_ = airborne_ = laptop_mode_ = false;
  last_disarm_ = r;
  auto_ = Auto::None;
  nav_.abort();
  failsafe_ = takeover_hold_ = false;
  event("DISARM: %s", reasonText(r));
}

void FlightCore::beginLaptop(Auto a) {
  auto_ = a;
  takeover_hold_ = laptop_mode_ = false;
  if (rc_ok_) {  // with RC lost, the failsafe keeps owning recovery
    failsafe_ = false;
    for (int i = 0; i < 4; i++) ref_[i] = ch_[i];
    ref_valid_ = true;
  }
}

void FlightCore::endLaptop(const char* ev) {
  event("%s", ev);
  nav_.abort();
  auto_ = Auto::None;
  failsafe_ = laptop_mode_ = false;
  takeover_hold_ = flying_;
  alt_.setTargetAlt(est_.altUp());
  alt_rate_ = false;
}

void FlightCore::startFailsafe(const char* ev) {
  event("%s", ev);
  failsafe_ = true;
  laptop_mode_ = takeover_hold_ = false;
  auto_ = Auto::Nav;
  ref_valid_ = false;  // recaptured from the sticks on the next valid frame
  if (navXyOk() && est_.homeSet()) { nav_.startRth(est_.pos()); event("RTH"); }
  else { nav_.startLand(est_.pos()); event("MENDARAT"); }
}

void FlightCore::modeTick(const CoreInputs& in, float dt) {
  const Vec3 pos = est_.pos(), vel = est_.vel();
  const float alt = est_.altUp(), vz = -vel.z;
  const float hover = s_.hover_thr_us, idle = s_.motor_idle_us;

  // "flying"
  thr_hi_s_ = (armed_ && thr_ > hover * 0.8f) ? thr_hi_s_ + dt : 0;
  // latched: only disarm or the landing detector clears it, so a throttle dip low down never drops to ground idle
  if (armed_ && (thr_hi_s_ > 0.5f || alt > 0.5f)) airborne_ = true;
  if (!armed_) airborne_ = false;
  flying_ = airborne_ || (armed_ && auto_ != Auto::None);

  // landing detector: a commanded descent that no longer moves, throttle below hover
  const bool auto_landing = auto_ == Auto::Nav && (nav_.state() == NavState::Landing || nav_.state() == NavState::Landed);
  // pilot-commanded descent only: a target-alt hold slightly above target is not a landing
  const bool descend_cmd = auto_landing || (alt_on_ && alt_rate_ && !takeover_hold_ && alt_.targetVz() < -0.2f) ||
                           (mode_ == FlightMode::Angle && rc_ok_ && ch_[2] < 1050);
  landed_s_ = (flying_ && descend_cmd && std::fabs(vz) < 0.25f && thr_ < hover) ? landed_s_ + dt : 0;
  if (auto_landing && landed_s_ >= 3.f) { disarm(DisarmReason::Landed); return; }
  if (auto_ == Auto::None && airborne_ && landed_s_ >= 1.f) {
    airborne_ = flying_ = false; thr_hi_s_ = landed_s_ = 0;
    event("MENDARAT");
  }

  // RC loss
  if (!rc_ok_) {
    ref_valid_ = false;
    arm_gesture_s_ = disarm_gesture_s_ = 0;
    if (!(fs_flags_ & FS_RC)) {
      fs_flags_ |= FS_RC;
      if (armed_ && flying_ && !failsafe_) startFailsafe("RC HILANG");
      else {
        event("RC HILANG");
        if (armed_ && !flying_) disarm(DisarmReason::RcLostGround);
      }
    }
  } else {
    if (fs_flags_ & FS_RC) { fs_flags_ &= (uint8_t)~FS_RC; event("RC KEMBALI"); }
    if (ch_[4] < 1300) base_mode_ = FlightMode::Angle;
    else if (ch_[4] <= 1700) base_mode_ = FlightMode::AltHold;
    else base_mode_ = FlightMode::PosHold;
    if (!ref_valid_ || virt_rc_) { for (int i = 0; i < 4; i++) ref_[i] = ch_[i]; ref_valid_ = true; }  // virtual RC: no pilot to take over

    // takeover
    const bool ch6_off = ch_[5] <= 1500;
    if (armed_ && auto_ != Auto::None) {
      bool moved = false;
      for (int i = 0; i < 4; i++) moved |= std::abs((int)ch_[i] - (int)ref_[i]) > kTakeoverUs;
      if (moved || (ch6_off && !failsafe_)) endLaptop("AMBIL ALIH PILOT");
    } else if (laptop_mode_ && ch6_off) {
      if (armed_) endLaptop("AMBIL ALIH PILOT");
      laptop_mode_ = false;
    }
    if (takeover_hold_ && ch_[2] >= 1450 && ch_[2] <= 1550) { takeover_hold_ = false; event("MODE PILOT (CH5)"); }

    // stick gestures
    const bool thr_low = ch_[2] < 1050;
    float prev = arm_gesture_s_;
    arm_gesture_s_ = (!armed_ && thr_low && ch_[3] > 1900) ? arm_gesture_s_ + dt : 0;
    if (prev < 1.f && arm_gesture_s_ >= 1.f) {
      char why[Telemetry::EVENT_LEN - 12];
      if (armCheck(why, sizeof why)) doArm(); else event("ARM DITOLAK: %s", why);
    }
    // in flight only in Angle (manual throttle): a resting throttle stick must not kill a hold/auto flight
    bool may = !flying_ || (mode_ == FlightMode::Angle && auto_ == Auto::None && !takeover_hold_);
    disarm_gesture_s_ = (armed_ && thr_low && ch_[3] < 1100 && may) ? disarm_gesture_s_ + dt : 0;
    if (disarm_gesture_s_ >= 1.f) { disarm_gesture_s_ = 0; disarm(DisarmReason::Stick); }
  }

  // battery (ignored on USB power)
  vbat_ = in.vbat;
  if (vbat_ >= 3.f) {
    if (vbat_ < s_.bat_warn_v && !(fs_flags_ & FS_BAT_WARN)) { fs_flags_ |= FS_BAT_WARN; event("BATERAI LEMAH %.1fV", vbat_); }
    else if (vbat_ > s_.bat_warn_v + 0.3f) fs_flags_ &= (uint8_t)~FS_BAT_WARN;
    bat_crit_s_ = vbat_ < s_.bat_crit_v ? bat_crit_s_ + dt : 0;
    if (bat_crit_s_ >= 5.f && armed_ && flying_ && !bat_crit_done_) {
      bat_crit_done_ = true;
      fs_flags_ |= FS_BAT_CRIT;
      if (!failsafe_) startFailsafe("BATERAI KRITIS");
    }
  }

  // mode selection
  FlightMode m = laptop_mode_ ? laptop_mode_val_ : base_mode_;
  if (auto_ != Auto::None) m = FlightMode::Auto;
  else if (takeover_hold_) m = (centred(ch_[0]) && centred(ch_[1])) ? FlightMode::PosHold : FlightMode::AltHold;
  // free flight without a fresh compass: heading is unknown, so no position control (rig: virtual, unaffected)
  const bool xy_ok = navXyOk();
  const bool mag_lost = armed_ && !s_.rig_mode && est_.xyValid() && !magFresh();
  if (mag_lost && !mag_lost_ev_) event("KOMPAS HILANG");
  mag_lost_ev_ = mag_lost;
  if (m == FlightMode::PosHold && !xy_ok) m = FlightMode::AltHold;
  mode_ = m;

  ground_idle_ = !armed_ || (!flying_ && ch_[2] < 1050);
  if (!armed_) return;
  if (ground_idle_) { alt_on_ = pos_on_ = false; thr_ = idle; sp_roll_ = sp_pitch_ = sp_yaw_rate_ = 0; hdg_hold_ = ahrs_.headingDeg(); return; }

  const bool sticks = rc_ok_ && m != FlightMode::Auto;
  float roll = sticks ? stick(ch_[0]) * s_.max_angle : 0;
  float pitch = sticks ? -stick(ch_[1]) * s_.max_angle : 0;  // stick forward = nose down
  bool use_pos = false;
  float tn = latch_n_, te = latch_e_, ffn = 0, ffe = 0, spd = s_.nav_speed;
  bool hdg_cmd = false;
  float hdg_target = 0;

  if (m == FlightMode::Auto && auto_ == Auto::Nav) {
    navcmd_ = nav_.update(dt, pos, alt, xy_ok, landed_s_ >= 1.f);
    if (navcmd_.hold_xy && xy_ok) {
      use_pos = true; tn = navcmd_.target_n; te = navcmd_.target_e;
      ffn = navcmd_.ff_vn; ffe = navcmd_.ff_ve;
      if (navcmd_.speed_limit > 0) spd = navcmd_.speed_limit;
    }
    hdg_cmd = navcmd_.heading_valid; hdg_target = navcmd_.heading_deg;
  } else if ((m == FlightMode::Auto || m == FlightMode::PosHold) && xy_ok &&
             (m == FlightMode::Auto || (centred(ch_[0]) && centred(ch_[1])))) {
    if (!pos_on_) { latch_n_ = pos.x; latch_e_ = pos.y; }  // latch where the sticks centred
    use_pos = true; tn = latch_n_; te = latch_e_;
  }
  if (use_pos) {
    if (!pos_on_) posc_.reset();
    posc_.setTarget(tn, te);
    posc_.setVelocityFeedForward(ffn, ffe, spd);
    posc_.update(dt, pos, vel, ahrs_.headingDeg() * DEG2RAD, &roll, &pitch);
  }
  pos_on_ = use_pos;
  sp_roll_ = roll; sp_pitch_ = pitch;

  // heading: rate stick, nav heading, or hold the heading captured when the stick centred
  const float hdg = ahrs_.headingDeg();
  if (sticks && !centred(ch_[3])) { sp_yaw_rate_ = stick(ch_[3]) * s_.max_yaw_rate; hdg_hold_ = hdg; }
  else {
    if (hdg_cmd && s_.nav_face_wp) hdg_hold_ = hdg_target;  // 0: keep the heading (rig: yaw steals mixer authority)
    sp_yaw_rate_ = constrainf(wrap180(hdg_hold_ - hdg) * s_.angle_p, -s_.max_yaw_rate, s_.max_yaw_rate);
  }

  // altitude / throttle
  if (m == FlightMode::Angle) {
    thr_ = idle + constrainf((ch_[2] - 1000.f) / 1000.f, 0, 1) * (throttleCap(s_) - idle);
    alt_on_ = z_lost_ = false;
    return;
  }
  if (!s_.rig_mode && !est_.zValid()) {  // free flight, baro lost: no altitude to hold, descend open loop
    if (!z_lost_) event("BARO HILANG, TURUN");
    z_lost_ = true;
    alt_on_ = false;
    // shortcut: fixed 10% of the idle..hover span below hover, not a measured rate; tune if real descents are off
    thr_ = hover - 0.1f * (hover - idle);
    return;
  }
  z_lost_ = false;
  if (!alt_on_) { alt_.reset(alt, vz, airborne_ ? thr_ : hover); alt_rate_ = false; }
  alt_on_ = true;
  if (auto_ == Auto::Takeoff) alt_.setTargetAlt(takeoff_alt_);
  else if (auto_ == Auto::Nav) {
    if (navcmd_.descend || nav_.state() == NavState::Landed) alt_.setClimbRate(-s_.land_speed);
    else alt_.setTargetAlt(navcmd_.target_alt_up);
  } else if (!takeover_hold_ && rc_ok_) {  // pilot AltHold/PosHold: centre band holds, outside sets a climb rate
    const int t = ch_[2];
    if (t >= 1450 && t <= 1550) {
      if (alt_rate_) { alt_.setTargetAlt(alt); alt_rate_ = false; }
    } else {
      alt_.setClimbRate(t > 1550 ? (t - 1550) / 450.f * s_.max_climb : -(1450 - t) / 450.f * s_.max_descent);
      alt_rate_ = true;
    }
  }
  Vec3 up = ahrs_.q().rotate({0, 0, 1});
  thr_ = alt_.update(dt, alt, vz, up.z);
}

void FlightCore::control(float dt, CoreOutputs* out) {
  float cmd[4];
  if (!armed_) {
    if (!rc_ok_) mt_left_s_ = 0;
    for (int i = 0; i < 4; i++)
      cmd[i] = (mt_left_s_ > 0 && (mt_motor_ == 0 || mt_motor_ == i + 1)) ? (float)mt_us_ : 1000.f;
    if (mt_left_s_ > 0) mt_left_s_ -= dt;
    for (auto& p : pid_) p.reset();
  } else if (ground_idle_) {  // no airmode on the ground: idle and I-terms reset
    for (float& c : cmd) c = s_.motor_idle_us;
    for (auto& p : pid_) p.reset();
    mix_sat_ = false;
  } else {
    // rate gains are live (tuning on the rig with set); filters and limits stay as applied at arm
    for (int i = 0; i < 2; i++) { pid_[i].p = s_.rate_rp_p; pid_[i].i = s_.rate_rp_i; pid_[i].d = s_.rate_rp_d; }
    pid_[2].p = s_.rate_y_p; pid_[2].i = s_.rate_y_i; pid_[2].d = s_.rate_y_d;
    const float rr = angleToRate(sp_roll_, ahrs_.rollDeg(), s_.angle_p, s_.max_rate_rp);
    const float pr = angleToRate(sp_pitch_, ahrs_.pitchDeg(), s_.angle_p, s_.max_rate_rp);
    const float r = pid_[0].update(rr, gyro_dps_.x, dt, mix_sat_, flying_);
    const float p = pid_[1].update(pr, gyro_dps_.y, dt, mix_sat_, flying_);
    const float y = pid_[2].update(sp_yaw_rate_, gyro_dps_.z, dt, mix_sat_, flying_);
    // mix_pitch_flip: for a frame whose IMU forward axis faces M2/M3 (this F450: 0, checked per motor)
    MixOut mo = mixQuadX(thr_, r, s_.mix_pitch_flip ? -p : p, y, s_.motor_idle_us, motorCap(s_));
    mix_sat_ = mo.saturated;
    for (int i = 0; i < 4; i++) cmd[i] = mo.motor_us[i];
  }
  const bool map = armed_ && s_.rig_mode;  // motor test is already bounded at 1300, no offset
  for (int i = 0; i < 4; i++) {
    motor_cmd_[i] = cmd[i];
    out->motor_cmd_us[i] = std::isfinite(cmd[i]) ? (uint16_t)std::lround(constrainf(cmd[i], 1000, 2000)) : 1000;
    out->motor_us[i] = map ? rigPwm(cmd[i], s_) : out->motor_cmd_us[i];
  }
  const uint32_t ms = (uint32_t)(clock_us_ / 1000);
  out->led = calib_ != CalibState::None || armed_ ? true
           : (fs_flags_ & FS_RC) ? ((ms / 100) & 1) != 0
                                  : ((ms / 500) & 1) != 0;
}

void FlightCore::fillTelem(const CoreInputs& in, const CoreOutputs& out) {
  Telemetry& t = tm_;
  t.t_ms = (uint32_t)(clock_us_ / 1000);
  t.armed = armed_; t.flying = flying_; t.mode = mode_;
  t.nav_state = nav_.state(); t.wp_index = nav_.wpIndex();
  t.wp_dist = nav_.distToWp(); t.hold_left = nav_.holdRemaining();
  t.roll = ahrs_.rollDeg(); t.pitch = ahrs_.pitchDeg(); t.heading = ahrs_.headingDeg();
  t.rate[0] = gyro_dps_.x; t.rate[1] = gyro_dps_.y; t.rate[2] = gyro_dps_.z;
  t.pos = est_.pos(); t.vel = est_.vel(); t.alt_up = est_.altUp();
  t.target_alt = alt_on_ ? alt_.targetAlt() : t.alt_up;
  t.eph = est_.eph();
  t.xy_valid = est_.xyValid(); t.z_valid = est_.zValid(); t.home_set = est_.homeSet();
  for (int i = 0; i < 4; i++) { t.motor_cmd[i] = out.motor_cmd_us[i]; t.motor_phys[i] = out.motor_us[i]; }
  t.throttle = thr_;
  t.mix_sat = armed_ && mix_sat_;
  t.rc_ok = rc_ok_; t.ch5 = in.rc.ch[4]; t.ch6 = in.rc.ch[5];
  t.gps_sats = gps_.num_sv; t.gps_fix = gps_.fix_type; t.gps_hacc = gps_.hacc_m;
  t.vbat = in.vbat;
  t.overruns = overruns_;
  t.rig_mode = s_.rig_mode;
  t.failsafe = fs_flags_;
  t.last_disarm = last_disarm_;
  t.calib = calib_;
}

// ---- commands ----

bool FlightCore::cmdArm(char* why, int len) {
  if (armed_) { say(why, len, "sudah armed"); return false; }
  if (!laptopOk(why, len) || !armCheck(why, len)) return false;
  doArm();
  return true;
}

bool FlightCore::cmdDisarm(char* why, int len) {
  if (!armed_) return true;
  if (flying_ && landed_s_ < 1.f && thr_ >= 1100) { say(why, len, "masih terbang: pakai land atau kill"); return false; }
  disarm(DisarmReason::Command);
  return true;
}

bool FlightCore::cmdKill() {
  mt_left_s_ = 0;
  disarm(DisarmReason::Kill);
  return true;
}

bool FlightCore::cmdTakeoff(float alt_m, char* why, int len) {
  if (!laptopOk(why, len)) return false;
  if (!armed_) { say(why, len, "belum armed"); return false; }
  if (!(alt_m >= 0.5f && alt_m <= 100.f)) { say(why, len, "ketinggian harus 0.5..100 m"); return false; }
  if (!est_.zValid()) { say(why, len, "ketinggian (baro) belum valid"); return false; }
  if (!s_.rig_mode && est_.xyValid() && !magFresh()) { say(why, len, "kompas tidak ada data"); return false; }
  nav_.abort();
  takeoff_alt_ = est_.altUp() + alt_m;
  pos_on_ = false;  // latch the current position
  beginLaptop(Auto::Takeoff);
  event("TAKEOFF %.1f m", alt_m);
  return true;
}

bool FlightCore::cmdMode(FlightMode m, char* why, int len) {
  if (!laptopOk(why, len)) return false;
  if (m == FlightMode::Auto) { say(why, len, "pakai takeoff/mission/rth/land"); return false; }
  if (m == FlightMode::Angle && flying_ && ch_[2] < 1300) { say(why, len, "stik throttle terlalu rendah untuk ANGLE"); return false; }
  if (m != FlightMode::Angle && !s_.rig_mode) {
    if (!est_.zValid()) { say(why, len, "ketinggian (baro) belum valid"); return false; }
    if (m == FlightMode::PosHold && !magFresh()) { say(why, len, "kompas tidak ada data"); return false; }
  }
  if (auto_ != Auto::None) { nav_.abort(); auto_ = Auto::None; failsafe_ = false; }
  takeover_hold_ = false;
  laptop_mode_ = true;
  laptop_mode_val_ = m;
  event("MODE %s", m == FlightMode::Angle ? "ANGLE" : m == FlightMode::AltHold ? "ALTHOLD" : "POSHOLD");
  return true;
}

bool FlightCore::cmdMissionStart(char* why, int len) {
  if (!laptopOk(why, len)) return false;
  if (!armed_ || !flying_) { say(why, len, "harus armed dan terbang"); return false; }
  if (!est_.homeSet()) { say(why, len, "home belum ada"); return false; }
  if (est_.eph() > s_.max_eph) { say(why, len, "GPS belum akurat (EPH)"); return false; }
  if (!s_.rig_mode && !magFresh()) { say(why, len, "kompas tidak ada data"); return false; }
  if (!nav_.start(mission_, est_.home(), est_.pos(), est_.xyValid(), why, len)) return false;
  beginLaptop(Auto::Nav);
  event("MISI MULAI");
  return true;
}

bool FlightCore::cmdMissionPause() {
  if (auto_ != Auto::Nav || failsafe_) return false;
  nav_.pause(est_.pos());
  return nav_.paused();
}

bool FlightCore::cmdMissionResume(char* why, int len) {
  if (!laptopOk(why, len)) return false;
  if (auto_ != Auto::Nav || failsafe_) { say(why, len, "misi tidak aktif"); return false; }
  if (!nav_.resume()) { say(why, len, "misi tidak dijeda"); return false; }
  return true;
}

bool FlightCore::cmdMissionGoto(int idx, char* why, int len) {
  if (!laptopOk(why, len)) return false;
  if (auto_ != Auto::Nav || failsafe_) { say(why, len, "misi tidak aktif"); return false; }
  if (!nav_.gotoWp(idx)) { say(why, len, "nomor WP salah"); return false; }
  return true;
}

bool FlightCore::cmdMissionAbort() {
  if (auto_ != Auto::Nav || failsafe_) return false;
  endLaptop("MISI DIBATALKAN");
  return true;
}

bool FlightCore::cmdRth(char* why, int len) {
  if (rc_ok_ && !laptopOk(why, len)) return false;
  if (!armed_ || !flying_) { say(why, len, "harus armed dan terbang"); return false; }
  if (!est_.xyValid() || !est_.homeSet()) { say(why, len, "posisi/home belum valid"); return false; }
  if (!navXyOk()) { say(why, len, "kompas tidak ada data"); return false; }
  nav_.startRth(est_.pos());
  beginLaptop(Auto::Nav);
  event("RTH");
  return true;
}

bool FlightCore::cmdLand(char* why, int len) {
  if (rc_ok_ && !laptopOk(why, len)) return false;
  if (!armed_ || !flying_) { say(why, len, "harus armed dan terbang"); return false; }
  nav_.startLand(est_.pos());
  beginLaptop(Auto::Nav);
  event("MENDARAT");
  return true;
}

bool FlightCore::cmdMotorTest(int motor, int us, float seconds, char* why, int len) {
  if (armed_) { say(why, len, "tidak boleh saat armed"); return false; }
  if (!rc_ok_) { say(why, len, "RC tidak valid"); return false; }
  if (calib_ != CalibState::None) { say(why, len, "kalibrasi sedang berjalan"); return false; }
  if (motor < 0 || motor > 4) { say(why, len, "motor harus 1-4 atau all"); return false; }
  if (!(seconds > 0)) { say(why, len, "durasi harus > 0"); return false; }
  mt_motor_ = motor;
  mt_us_ = us < 1000 ? 1000 : (us > 1300 ? 1300 : us);
  mt_left_s_ = std::fmin(seconds, 5.f);
  event("MOTOR TEST M%d %d us", motor, mt_us_);
  return true;
}

bool FlightCore::cmdCalib(const char* what, char* why, int len) {
  if (armed_) { say(why, len, "tidak boleh saat armed"); return false; }
  if (calib_ == CalibState::Gyro) { say(why, len, "kalibrasi gyro sedang berjalan"); return false; }
  if (std::strcmp(what, "level") == 0) {
    lcal_.start(); calib_ = CalibState::Level;
    event("KALIBRASI LEVEL MULAI");
    return true;
  }
  if (std::strcmp(what, "mag") == 0) {
    mcal_.start(); calib_ = CalibState::Mag;
    event("KALIBRASI MAG: PUTAR SEMUA SUMBU");
    return true;
  }
  if (std::strcmp(what, "magstop") == 0) {
    if (calib_ != CalibState::Mag) { say(why, len, "kalibrasi mag belum dimulai"); return false; }
    calib_ = CalibState::None;
    bool ok = mcal_.finish(&s_, why, len);  // report (or failure reason) goes to why
    event(ok ? "KALIBRASI MAG SELESAI" : "KALIBRASI MAG GAGAL");
    return ok;
  }
  say(why, len, "pilihan: level, mag, magstop");
  return false;
}

}  // namespace qn
