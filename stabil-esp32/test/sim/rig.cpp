#include "rig.h"
#include <cmath>
#include "sb_math.h"

using namespace sb;

static const float kIxx = 0.012f + 0.945f * 0.03f * 0.03f, kIzz = 0.02f;
static const float kL = 0.159f;            // roll/pitch moment arm (0.225 m arm, X frame)
static const float kGravTorque = 0.945f * 9.81f * 0.03f;  // N*m per rad of tilt (pivot below CG)
static const float kK = 2.4f / (300.f * 300.f);           // 1300 us -> 2.4 N
static const float kYaw = 0.016f, kFric = 0.002f, kStop = 20.f;

void RigSim::reset(float r, float p) {
  a_[0] = r; a_[1] = p; a_[2] = 0;
  for (float& w : w_) w = 0;
  for (float& f : thrust_) f = 0;
  t_ = 0;
}

void RigSim::step(float dt, const uint16_t us[4]) {
  for (int i = 0; i < 4; i++) {
    const float u = std::fmax(0.f, us[i] - 1000.f), target = kK * u * u;
    thrust_[i] += (target - thrust_[i]) * (dt / (motor_tau + dt));
  }
  const float* F = thrust_;
  const float tq[3] = {
      kL * (F[0] + F[1] - F[2] - F[3]) + kGravTorque * std::sin(a_[0] * DEG2RAD),
      kL * (F[0] + F[3] - F[1] - F[2]) + kGravTorque * std::sin(a_[1] * DEG2RAD),
      kYaw * (F[0] + F[2] - F[1] - F[3])};
  const float I[3] = {kIxx, kIxx, kIzz};
  for (int ax = 0; ax < 3; ax++) {
    w_[ax] += (tq[ax] / I[ax] * RAD2DEG - kFric / I[ax] * w_[ax]) * dt;
    a_[ax] += w_[ax] * dt;
    if (ax < 2 && std::fabs(a_[ax]) > kStop) {  // inelastic stop
      a_[ax] = std::copysign(kStop, a_[ax]);
      if (w_[ax] * a_[ax] > 0) w_[ax] = 0;
    }
  }
  t_ += dt;
}

void RigSim::imuRaw(int16_t acc[3], int16_t gyr[3]) {
  std::normal_distribution<float> gn(0, noise), an(0, 0.01f);
  const float load = (thrust_[0] + thrust_[1] + thrust_[2] + thrust_[3]) / (4 * 2.4f);  // props shake only when spinning
  const float vib = vib_amp * load * std::sin(2 * 3.14159265f * vib_hz * t_);
  const float g[3] = {w_[0] + 1.f + vib + gn(rng_), w_[1] + 1.f + 0.7f * vib + gn(rng_), w_[2] + 1.f + gn(rng_)};
  const Vec3 a = Quat::fromEuler(a_[0] * DEG2RAD, a_[1] * DEG2RAD, a_[2] * DEG2RAD).rotateInv({0, 0, -1});
  const float af[3] = {a.x + an(rng_), a.y + an(rng_), a.z + an(rng_)};
  // inverse of mapGyroRaw / mapAccRaw: frd = (-raw1, -raw0, -raw2) / scale
  auto s16 = [](float v) { return (int16_t)std::lround(std::fmax(-32768.f, std::fmin(32767.f, v))); };
  gyr[1] = s16(-g[0] * 65.5f); gyr[0] = s16(-g[1] * 65.5f); gyr[2] = s16(-g[2] * 65.5f);
  acc[1] = s16(-af[0] * 4096.f); acc[0] = s16(-af[1] * 4096.f); acc[2] = s16(-af[2] * 4096.f);
}

float RigSim::rollDeg() const { return a_[0]; }
float RigSim::pitchDeg() const { return a_[1]; }
float RigSim::yawDeg() const { return a_[2]; }
