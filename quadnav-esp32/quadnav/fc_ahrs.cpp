#include "fc_ahrs.h"

namespace qn {

static constexpr float ACC_SIGMA = 0.2f;                   // INAV MAX_ACC_NEARNESS
static constexpr float RATE_FULL = 20.f * DEG2RAD;         // acc weight 1 below
static constexpr float RATE_ZERO = 60.f * DEG2RAD;         // acc weight 0 above
static constexpr float SPIN_RATE_LIMIT = 20.f * DEG2RAD;   // no I integration above
static constexpr float I_LIMIT = 0.4f * DEG2RAD;           // gyro bias clamp, rad/s
static constexpr float FAST_GAIN_S = 10.f;

void Ahrs::init(const Settings& s) {
  s_ = &s;
  q_ = Quat::identity();
  bias_ = {0, 0, 0};
  since_reset_ = 0;
  healthy_ = true;
}

void Ahrs::reset(Vec3 a, Vec3 mag) {
  // acc is specific force ("up"): level reads (0,0,-1)
  float roll = std::atan2(-a.y, -a.z);
  float pitch = std::atan2(a.x, std::sqrt(a.y * a.y + a.z * a.z));
  float yaw = 0;
  if (mag.norm() > 0) {
    Vec3 m = Quat::fromEuler(roll, pitch, 0).rotate(mag);
    yaw = std::atan2(-m.y, m.x);
  }
  q_ = Quat::fromEuler(roll, pitch, yaw);
  bias_ = {0, 0, 0};
  since_reset_ = 0;
  healthy_ = true;
}

void Ahrs::update(float dt, Vec3 gyro, Vec3 acc, bool mag_valid, Vec3 mag, bool armed) {
  auto finite = [](Vec3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); };
  // bad sample: flag and keep q/bias; healthy recovers on the next finite sample
  healthy_ = std::isfinite(dt) && finite(gyro) && finite(acc) && (!mag_valid || finite(mag));
  if (!healthy_) return;
  dt = constrainf(dt, 0.0002f, 0.02f);
  since_reset_ += dt;
  const float gain = (!armed && since_reset_ < FAST_GAIN_S) ? 10.f : 1.f;
  const float spin = gyro.norm();
  const bool integrate = spin < SPIN_RATE_LIMIT;
  Vec3 w = gyro;

  if (mag_valid && mag.norm() > 0) {
    Vec3 m = q_.rotate(mag);  // body -> earth
    m.z = 0;                  // ignore inclination: yaw-only correction
    if (m.norm() > 1e-3f) {
      Vec3 e = q_.rotateInv(m.normalized().cross({1, 0, 0}));
      if (integrate) bias_ = bias_ + e * (s_->ahrs_ki * gain * dt);
      w = w + e * (s_->ahrs_kp_mag * gain);
    }
  }

  float an = acc.norm() - 1.f;
  float wacc = gain * std::exp(-an * an / (2.f * ACC_SIGMA * ACC_SIGMA));
  // rate factor is armed-only, matching INAV ARMING_FLAG(ARMED)
  if (armed) wacc *= constrainf((RATE_ZERO - spin) / (RATE_ZERO - RATE_FULL), 0.f, 1.f);
  if (wacc > 0.001f) {
    Vec3 e = acc.normalized().cross(q_.rotateInv({0, 0, -1}));
    if (integrate) bias_ = bias_ + e * (s_->ahrs_ki * wacc * dt);
    w = w + e * (s_->ahrs_kp * wacc);
  }

  bias_ = {constrainf(bias_.x, -I_LIMIT, I_LIMIT), constrainf(bias_.y, -I_LIMIT, I_LIMIT),
           constrainf(bias_.z, -I_LIMIT, I_LIMIT)};
  w = w + bias_;

  // exact quaternion exponential of the body rotation w*dt
  Vec3 th = w * (0.5f * dt);
  float n = th.norm();
  if (n > 1e-10f) {
    float k = std::sin(n) / n;
    q_ = q_ * Quat{std::cos(n), th.x * k, th.y * k, th.z * k};
    q_.normalize();
  }
}

float Ahrs::rollDeg() const { float r, p, y; q_.toEuler(&r, &p, &y); return r * RAD2DEG; }
float Ahrs::pitchDeg() const { float r, p, y; q_.toEuler(&r, &p, &y); return p * RAD2DEG; }
float Ahrs::headingDeg() const {
  float r, p, y;
  q_.toEuler(&r, &p, &y);
  float h = wrap360(y * RAD2DEG + s_->mag_decl_deg);
  return h >= 360.f ? 0.f : h;  // wrap360 of a tiny negative rounds to 360
}

Vec3 Ahrs::accEarthNed(Vec3 acc_g) const { return q_.rotate(acc_g * GRAVITY) + Vec3{0, 0, GRAVITY}; }

}  // namespace qn
