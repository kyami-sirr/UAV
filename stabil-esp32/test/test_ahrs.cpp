#include <cmath>
#include "check.h"
#include "sb_ahrs.h"
using namespace sb;

static const Vec3 kEarthMag{1, 0, 0.8f};  // NED field: north and down

static Vec3 accFor(float roll_deg, float pitch_deg) {
  return Quat::fromEuler(roll_deg * DEG2RAD, pitch_deg * DEG2RAD, 0).rotateInv({0, 0, -1});
}
static Vec3 magFor(float roll_deg, float pitch_deg, float yaw_deg) {
  return Quat::fromEuler(roll_deg * DEG2RAD, pitch_deg * DEG2RAD, yaw_deg * DEG2RAD).rotateInv(kEarthMag);
}

TEST(converges_from_wrong_attitude) {
  Settings s; settingsDefaults(&s);
  s.ahrs_kp_mag = 0.2f;  // compass unused on the rig (default 0); still exercise the ported path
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

TEST(nan_input_flags_unhealthy_and_preserves_state) {
  Settings s; settingsDefaults(&s);
  Ahrs a; a.init(s);
  a.reset(accFor(10, 5), {0, 0, 0});
  Quat q0 = a.q();
  a.update(0.001f, {NAN, 0, 0}, accFor(10, 5), false, {0, 0, 0}, true);
  CHECK(!a.healthy());
  CHECK(a.q().w == q0.w && a.q().x == q0.x && a.q().y == q0.y && a.q().z == q0.z);
  a.update(0.001f, {0, 0, 0}, {0, NAN, -1}, false, {0, 0, 0}, true);
  CHECK(!a.healthy());
  a.update(0.001f, {0, 0, 0}, accFor(10, 5), true, {INFINITY, 0, 0}, true);
  CHECK(!a.healthy());
  a.update(NAN, {0, 0, 0}, accFor(10, 5), false, {0, 0, 0}, true);
  CHECK(!a.healthy());
  // recovers on the first finite sample and keeps integrating
  for (int i = 0; i < 100; i++) a.update(0.001f, {90 * DEG2RAD, 0, 0}, accFor(10, 5), false, {0, 0, 0}, true);
  CHECK(a.healthy());
  CHECK(std::isfinite(a.rollDeg()));
  CHECK(a.rollDeg() > 15);  // 10 deg + ~9 deg of gyro
}

TEST(body_frame_multiplication_order) {
  Settings s; settingsDefaults(&s);
  s.ahrs_kp = 0; s.ahrs_ki = 0; s.ahrs_kp_mag = 0;
  Ahrs a; a.init(s);
  a.reset(accFor(30, 0), {0, 0, 0});
  Quat q0 = a.q();
  for (int i = 0; i < 1000; i++)
    a.update(0.001f, {0, 0, 90 * DEG2RAD}, accFor(30, 0), false, {0, 0, 0}, true);
  const float h = 45 * DEG2RAD;  // half of 90 deg about body z
  Quat e = q0 * Quat{std::cos(h), 0, 0, std::sin(h)};
  float sgn = (e.w * a.q().w + e.x * a.q().x + e.y * a.q().y + e.z * a.q().z) < 0 ? -1.f : 1.f;
  CHECK_NEAR(a.q().w, sgn * e.w, 1e-3); CHECK_NEAR(a.q().x, sgn * e.x, 1e-3);
  CHECK_NEAR(a.q().y, sgn * e.y, 1e-3); CHECK_NEAR(a.q().z, sgn * e.z, 1e-3);
}
