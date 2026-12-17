#include "plant.h"
#include <cmath>

using namespace qn;

namespace sim {

namespace {
// Body-frame lever arms (FRD) for M1 FL, M2 RL, M3 RR, M4 FR, and the yaw-torque sign from spin (CCW +).
const float kL = f450::ARM * 0.70710678f;
const float kPos[4][2] = {{kL, -kL}, {-kL, -kL}, {-kL, kL}, {kL, kL}};
const float kSpin[4] = {1, -1, 1, -1};
const Vec3 kGyroBiasDps{0.5f, -0.3f, 0.2f};
const float kMagLsb = 1300.f;  // |(0.38, 0, -0.25)| * 1300 ~ 590 LSB
const Vec3 kEarthMag{0.38f, 0, -0.25f};

int16_t sat16(float v) { return (int16_t)std::lround(constrainf(v, -32768.f, 32767.f)); }
}  // namespace

void Plant::reset(PlantMode mode, int seed) {
  mode_ = mode;
  rng_ = 0x9E3779B9u ^ (uint32_t)seed * 2654435761u;
  if (!rng_) rng_ = 1;
  geoSet(&home_, HOME_LAT, HOME_LON);
  t_ = 0;
  pos_ = vel_ = acc_ = w_ = {0, 0, 0};
  q_ = Quat::identity();
  for (float& f : thrust_) f = 0;
  ring_n_ = 0;
  gps_epoch_ = baro_tick_ = mag_tick_ = -1;
  wind = {0, 0, 0};
  held = mode == PlantMode::BallJointRig;
  hit_stop = false;
}

float Plant::gauss() {  // xorshift32 + Box-Muller
  auto rnd = [this] { rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5; return rng_; };
  float u1 = (rnd() + 1.f) * (1.f / 4294967297.f), u2 = rnd() * (1.f / 4294967296.f);
  return std::sqrt(-2.f * std::log(u1)) * std::cos(6.2831853f * u2);
}

float Plant::tiltDeg() const {
  float r, p, y;
  q_.toEuler(&r, &p, &y);
  return std::fmax(std::fabs(r), std::fabs(p)) * RAD2DEG;
}

void Plant::groundContact() {  // resting on flat ground: no motion, level, yaw kept
  float r, p, y;
  q_.toEuler(&r, &p, &y);
  q_ = Quat::fromEuler(0, 0, y);
  pos_.z = 0;
  vel_ = acc_ = w_ = {0, 0, 0};
}

void Plant::step(float dt, const uint16_t us[4]) {
  float total = 0;
  Vec3 tau{0, 0, 0};
  for (int i = 0; i < 4; i++) {
    thrust_[i] += (f450::thrustN(i, us[i]) - thrust_[i]) * (dt / (f450::MOTOR_TAU + dt));
    total += thrust_[i];
    // r x (0, 0, -T) = (-ry*T, rx*T, 0)
    tau = tau + Vec3{-kPos[i][1] * thrust_[i], kPos[i][0] * thrust_[i], kSpin[i] * f450::YAW_TORQUE_K * thrust_[i]};
  }
  const bool rig = mode_ == PlantMode::BallJointRig;
  const float md2 = rig ? f450::MASS * PIVOT_D * PIVOT_D : 0.f;  // parallel axis about the pivot
  const Vec3 I{f450::IXX + md2, f450::IYY + md2, f450::IZZ};
  t_ += dt;

  if (rig) {
    // CoM sits PIVOT_D above the pivot: torque (0,0,-d) x m*g_body, destabilizing
    Vec3 gb = q_.rotateInv({0, 0, f450::MASS * GRAVITY});
    tau = tau + Vec3{0, 0, -PIVOT_D}.cross(gb);
  }
  if (rig && held) {
    w_ = {0, 0, 0};
  } else {
    Vec3 Iw{I.x * w_.x, I.y * w_.y, I.z * w_.z};
    Vec3 dw = tau - w_.cross(Iw);
    w_ = w_ + Vec3{dw.x / I.x, dw.y / I.y, dw.z / I.z} * dt;
    Vec3 th = w_ * (0.5f * dt);
    float n = th.norm();
    if (n > 1e-12f) {
      float k = std::sin(n) / n;
      q_ = q_ * Quat{std::cos(n), th.x * k, th.y * k, th.z * k};
      q_.normalize();
    }
  }

  if (rig) {
    float r, p, y;
    q_.toEuler(&r, &p, &y);
    const float lim = STOP_DEG * DEG2RAD;
    bool hit = false;
    if (std::fabs(r) > lim) { r = std::copysign(lim, r); if (w_.x * r > 0) w_.x = 0; hit = true; }
    if (std::fabs(p) > lim) { p = std::copysign(lim, p); if (w_.y * p > 0) w_.y = 0; hit = true; }
    if (hit) { q_ = Quat::fromEuler(r, p, y); hit_stop = true; }
    pos_ = vel_ = acc_ = {0, 0, 0};
  } else {
    Vec3 F = q_.rotate({0, 0, -total});
    F.z += f450::MASS * GRAVITY;
    Vec3 va = vel_ - wind;
    const float v[3] = {va.x, va.y, va.z};
    float d[3];
    for (int k = 0; k < 3; k++) d[k] = -f450::DRAG_LIN[k] * v[k] - f450::DRAG_QUAD[k] * v[k] * std::fabs(v[k]);
    F = F + Vec3{d[0], d[1], d[2]};
    if (pos_.z >= 0 && F.z >= 0) {
      groundContact();
    } else {
      acc_ = F * (1.f / f450::MASS);
      vel_ = vel_ + acc_ * dt;
      pos_ = pos_ + vel_ * dt;
      if (pos_.z > 0) groundContact();  // touchdown
    }
  }
  ring_p_[ring_n_ % RING] = pos_;
  ring_v_[ring_n_ % RING] = vel_;
  ring_n_++;
}

CoreInputs Plant::sensors(uint32_t now_us, const RcInput& rc) {
  CoreInputs in{};
  in.now_us = now_us;
  in.imu_ok = true;
  in.rc = rc;
  in.vbat = 0;  // battery checks off

  // IMU: specific force and rates in FRD, mapped back to chip axes (x = -cy, y = -cx, z = -cz)
  Vec3 f = q_.rotateInv(acc_ - Vec3{0, 0, GRAVITY}) * (1.f / GRAVITY);
  f = f + Vec3{gauss(), gauss(), gauss()} * 0.01f;
  Vec3 g = w_ * RAD2DEG + kGyroBiasDps + Vec3{gauss(), gauss(), gauss()} * 0.1f;
  in.acc_raw[0] = sat16(-f.y * 4096.f); in.acc_raw[1] = sat16(-f.x * 4096.f); in.acc_raw[2] = sat16(-f.z * 4096.f);
  in.gyr_raw[0] = sat16(-g.y * 65.5f); in.gyr_raw[1] = sat16(-g.x * 65.5f); in.gyr_raw[2] = sat16(-g.z * 65.5f);

  // Mag at 100 Hz: invert FRD = (vx, -vy, -uz), (vx, vy) = K (ux, uy) with K = S^-1, then the v36 bias/scale
  static const Settings d = [] { Settings x; settingsDefaults(&x); return x; }();
  long mt = (long)(t_ * 100.f);
  if (mt != mag_tick_) {
    mag_tick_ = mt;
    Vec3 m = q_.rotateInv(kEarthMag * kMagLsb);
    float vx = m.x, vy = -m.y, uz = -m.z;
    float a = -d.mag_dev_sin2 * DEG2RAD, b = d.mag_dev_cos2 * DEG2RAD;
    float ux = (1 + a) * vx + b * vy, uy = b * vx + (1 - a) * vy;
    in.mag_new = true;
    in.mag_raw[0] = sat16(-(ux / d.mag_scale_x + d.mag_bias_x));
    in.mag_raw[1] = sat16(uy / d.mag_scale_y + d.mag_bias_y);
    in.mag_raw[2] = sat16(-(uz / d.mag_scale_z + d.mag_bias_z));
  }

  // Baro at 50 Hz (rig: constant ground pressure)
  long bt = (long)(t_ * 50.f);
  if (bt != baro_tick_) {
    baro_tick_ = bt;
    float h = -pos_.z + 0.1f * gauss();
    in.baro_new = true;
    in.baro_pa = 101325.f * std::pow(1.f - h / 44330.f, 1.f / 0.1903f);
  }

  // GPS at 5 Hz from the truth 100 ms ago (rig: truth is home)
  long ge = (long)(t_ * 5.f);
  if (ge != gps_epoch_) {
    gps_epoch_ = ge;
    int back = ring_n_ > 100 ? 100 : ring_n_ - 1;
    int k = ((ring_n_ - 1 - back) % RING + RING) % RING;
    Vec3 p = ring_n_ ? ring_p_[k] : pos_, v = ring_n_ ? ring_v_[k] : vel_;
    GpsSolution s{};
    geoFromNE(home_, p.x + 0.3f * gauss(), p.y + 0.3f * gauss(), &s.lat_e7, &s.lon_e7);
    s.alt_msl_m = 10.f - p.z + 0.3f * gauss();
    s.vel_ned[0] = v.x + 0.1f * gauss(); s.vel_ned[1] = v.y + 0.1f * gauss(); s.vel_ned[2] = v.z + 0.1f * gauss();
    s.hacc_m = 1.5f; s.vacc_m = 2.f; s.sacc_mps = 0.3f;
    s.num_sv = 12; s.fix_type = 3; s.valid_fix = true;
    s.itow_ms = (uint32_t)(t_ * 1000.f);
    in.gps_new = true;
    in.gps = s;
  }
  return in;
}

}  // namespace sim
