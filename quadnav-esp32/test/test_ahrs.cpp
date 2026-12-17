#include <cmath>
#include "check.h"
#include "fc_ahrs.h"
using namespace qn;

static const Vec3 kEarthMag{1, 0, 0.8f};  // NED field: north and down

static Vec3 accFor(float roll_deg, float pitch_deg) {
  return Quat::fromEuler(roll_deg * DEG2RAD, pitch_deg * DEG2RAD, 0).rotateInv({0, 0, -1});
}
static Vec3 magFor(float roll_deg, float pitch_deg, float yaw_deg) {
  return Quat::fromEuler(roll_deg * DEG2RAD, pitch_deg * DEG2RAD, yaw_deg * DEG2RAD).rotateInv(kEarthMag);
}

TEST(converges_from_wrong_attitude) {
  Settings s; settingsDefaults(&s);
  Ahrs a; a.init(s);  // identity
  Vec3 acc = accFor(20, 0), mag = magFor(20, 0, 90);
  for (int i = 0; i < 3000; i++) a.update(0.001f, {0, 0, 0}, acc, true, mag, false);
  CHECK_NEAR(a.rollDeg(), 20, 0.5);
  CHECK_NEAR(a.headingDeg(), 90, 1);
  CHECK(a.healthy());
}

TEST(gyro_integration_exact) {
  Settings s; settingsDefaults(&s);
  s.ahrs_kp = 0; s.ahrs_ki = 0; s.ahrs_kp_mag = 0;
  Ahrs a; a.init(s);
  for (int i = 0; i < 1000; i++)
    a.update(0.001f, {90 * DEG2RAD, 0, 0}, {0, 0, -1}, false, {0, 0, 0}, false);
  CHECK_NEAR(a.rollDeg(), 90, 0.2);
}

TEST(rejects_high_g) {
  Settings s; settingsDefaults(&s);
  Ahrs a; a.init(s);
  a.reset({0, 0, -1}, {0, 0, 0});
  for (int i = 0; i < 1000; i++) a.update(0.001f, {0, 0, 0}, {0, 0, -1}, false, {0, 0, 0}, true);
  for (int i = 0; i < 1000; i++) a.update(0.001f, {0, 0, 0}, {0.5f, 0, -2.0f}, false, {0, 0, 0}, true);
  CHECK_NEAR(a.rollDeg(), 0, 0.5);
  CHECK_NEAR(a.pitchDeg(), 0, 0.5);
}

TEST(rate_factor_ignores_acc_when_spinning) {
  Settings s; settingsDefaults(&s);
  Ahrs a; a.init(s);
  a.reset({0, 0, -1}, {0, 0, 0});
  Vec3 acc = accFor(20, 0);
  for (int i = 0; i < 1000; i++) a.update(0.001f, {0, 0, 90 * DEG2RAD}, acc, false, {0, 0, 0}, true);
  CHECK_NEAR(a.rollDeg(), 0, 1);
}

TEST(heading_wrap) {
  Settings s; settingsDefaults(&s);
  Ahrs a; a.init(s);
  a.reset({0, 0, -1}, magFor(0, 0, 350));
  CHECK_NEAR(a.headingDeg(), 350, 0.5);
  float prev = a.headingDeg(), yaw = 350;
  for (int i = 0; i < 1000; i++) {  // 20 dps for 1 s: 350 -> 10
    yaw += 0.02f;
    a.update(0.001f, {0, 0, 20 * DEG2RAD}, {0, 0, -1}, true, magFor(0, 0, yaw), true);
    float h = a.headingDeg();
    CHECK(h >= 0 && h < 360);
    CHECK(std::fabs(wrap180(h - prev)) < 2);
    prev = h;
  }
  CHECK_NEAR(wrap180(a.headingDeg() - 10), 0, 1);
}

TEST(acc_earth_ned_at_rest_is_zero) {
  Settings s; settingsDefaults(&s);
  const float att[][2] = {{0, 0}, {30, 0}, {0, -25}, {-40, 15}, {10, 60}};
  for (auto& t : att) {
    Ahrs a; a.init(s);
    Vec3 acc = accFor(t[0], t[1]);
    a.reset(acc, {0, 0, 0});
    Vec3 e = a.accEarthNed(acc);
    CHECK_NEAR(e.x, 0, 0.05); CHECK_NEAR(e.y, 0, 0.05); CHECK_NEAR(e.z, 0, 0.05);
  }
}
