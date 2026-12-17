#include "fc_rigsim.h"
#include <cmath>

namespace qn {

namespace f450 {
float thrustN(int i, float us) {
  float u = constrainf((us - 1000.f) / 1000.f, 0.f, 1.f);
  return (169.8f * u + 475.5f * u * u) * 9.80665e-3f * MOTOR_SCALE[i & 3];
}
}  // namespace f450

void RigSim::init(const Settings& s) { wind_ = {s.rig_wind_n, s.rig_wind_e, 0}; }

void RigSim::reset(const GeoRef& home) {
  home_ = home;
  pos_ = vel_ = acc_ = {0, 0, 0};
  for (float& t : thrust_) t = 0;
  on_ground_ = true;
  rng_ = 0x2545F491u;
  t_ = 0; last_push_ = -1; head_ = count_ = 0;
  gps_ = GpsSolution{};
  gps_started_ = false;
  ring_[head_] = {0, pos_, vel_}; head_ = 1; count_ = 1; last_push_ = 0;
}

uint32_t RigSim::rnd() {
  rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5;
  return rng_;
}

float RigSim::gauss() {  // Box-Muller
  float u1 = (rnd() + 1.f) * (1.f / 4294967297.f), u2 = rnd() * (1.f / 4294967296.f);
  return std::sqrt(-2.f * std::log(u1)) * std::cos(6.2831853f * u2);
}

void RigSim::step(float dt, const float cmd[4], const Quat& q) {
  if (!std::isfinite(dt)) return;
  dt = constrainf(dt, 0.0002f, 0.02f);
  float total = 0;
  for (int i = 0; i < 4; i++) {
    float us = std::isfinite(cmd[i]) ? cmd[i] : 1000.f;
    thrust_[i] += (f450::thrustN(i, us) - thrust_[i]) * (dt / (f450::MOTOR_TAU + dt));
    total += thrust_[i];
  }
  Vec3 F = q.rotate({0, 0, -total});
  F.z += f450::MASS * GRAVITY;
  Vec3 va = vel_ - wind_;
  const float v[3] = {va.x, va.y, va.z};
  float d[3];
  for (int k = 0; k < 3; k++)
    d[k] = -f450::DRAG_LIN[k] * v[k] - f450::DRAG_QUAD[k] * v[k] * std::fabs(v[k]);
  F = F + Vec3{d[0], d[1], d[2]};

  if (pos_.z >= 0 && F.z >= 0) {
    on_ground_ = true;
    pos_.z = 0; vel_.z = 0;
    float k = std::exp(-dt / 0.2f);
    vel_.x *= k; vel_.y *= k;
    acc_ = {0, 0, 0};
  } else {
    on_ground_ = false;
    acc_ = F * (1.f / f450::MASS);
    vel_ = vel_ + acc_ * dt;
    pos_ = pos_ + vel_ * dt;
    if (pos_.z > 0) { pos_.z = 0; if (vel_.z > 0) vel_.z = 0; }
  }
  t_ += dt;
  if (t_ - last_push_ >= 0.005f) {
    ring_[head_] = {t_, pos_, vel_};
    head_ = (head_ + 1) % RING;
    if (count_ < RING) count_++;
    last_push_ = t_;
  }
}

RigSim::Snap RigSim::at(float t) const {
  // newest -> oldest; return the first snapshot at or before t (oldest if none)
  Snap s = ring_[(head_ - 1 + RING) % RING];
  for (int i = 0; i < count_; i++) {
    s = ring_[(head_ - 1 - i + 2 * RING) % RING];
    if (s.t <= t) break;
  }
  return s;
}

bool RigSim::gpsReady(uint32_t now_ms) {
  if (gps_started_ && (uint32_t)(now_ms - last_gps_ms_) < 200) return false;
  gps_started_ = true;
  last_gps_ms_ = now_ms;
  Snap s = at(t_ - 0.1f);
  float n = s.p.x + 0.3f * gauss(), e = s.p.y + 0.3f * gauss();
  GpsSolution g{};
  geoFromNE(home_, n, e, &g.lat_e7, &g.lon_e7);
  g.alt_msl_m = -s.p.z + 0.3f * gauss();
  g.vel_ned[0] = s.v.x + 0.1f * gauss();
  g.vel_ned[1] = s.v.y + 0.1f * gauss();
  g.vel_ned[2] = s.v.z + 0.1f * gauss();
  g.hacc_m = 1.5f; g.vacc_m = 2.f; g.sacc_mps = 0.3f;
  g.num_sv = 12; g.fix_type = 3; g.valid_fix = true; g.itow_ms = now_ms;
  gps_ = g;
  return true;
}

float RigSim::baroAltUp() { return -pos_.z + 0.1f * gauss(); }

}  // namespace qn
