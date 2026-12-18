#include <cmath>
#include "check.h"
#include "sb_pid.h"
using namespace sb;

static RatePid mk(float p, float i, float d, float ff, float relax = 15) {
  RatePid r; r.init(p, i, d, ff, 70, 1000, 150, relax); return r;
}

TEST(p_only) {
  RatePid r = mk(2, 0, 0, 0);
  CHECK_NEAR(r.update(10, 0, 0.001f, false, true), 20, 1e-4);
}

TEST(d_on_measurement_not_setpoint) {
  RatePid r = mk(0, 0, 0.05f, 0);
  r.update(0, 5, 0.001f, false, true);
  for (int i = 0; i < 10; i++) r.update(100, 5, 0.001f, false, true);
  CHECK_NEAR(r.d_term, 0, 1e-6);
}

TEST(ff_on_setpoint_ramp) {
  RatePid r = mk(0, 0, 0, 0.01f);
  float sp = 0;
  for (int i = 0; i < 300; i++) { sp += 1.f; r.update(sp, sp, 0.001f, false, true); }  // 1000 dps/s
  CHECK_NEAR(r.f_term, 10, 1);
}

static float iAfterStep(float relax) {
  RatePid r = mk(0, 3, 0, 0, relax);
  for (int i = 0; i < 50; i++) r.update(100, 0, 0.001f, false, true);
  return r.i_term;
}

TEST(iterm_relax_blocks_windup_on_step) {
  const float free = iAfterStep(0), relaxed = iAfterStep(15);
  CHECK(free > 0);
  CHECK(relaxed < 0.2f * free);
}

TEST(antiwindup_when_saturated) {
  RatePid r = mk(0, 3, 0, 0, 0);
  for (int i = 0; i < 100; i++) r.update(10, 0, 0.001f, false, true);
  const float i0 = r.i_term;
  for (int i = 0; i < 100; i++) r.update(10, 0, 0.001f, true, true);
  CHECK_NEAR(r.i_term, i0, 1e-6);
  for (int i = 0; i < 100; i++) r.update(-10, 0, 0.001f, true, true);  // unwinding is allowed
  CHECK(r.i_term < i0);
}

TEST(set_gains_keeps_iterm) {
  RatePid r = mk(1, 3, 0, 0, 0);
  for (int i = 0; i < 100; i++) r.update(10, 0, 0.001f, false, true);
  const float i0 = r.i_term;
  r.setGains(2, 4, 0.01f, 0);
  CHECK_NEAR(r.i_term, i0, 1e-6); CHECK_NEAR(r.p, 2, 1e-6);
}

TEST(attitude_error_small_roll) {
  Quat est = Quat::fromEuler(5 * DEG2RAD, 0, 0);
  Vec3 e = attitudeErrorRad(est, levelTarget(0));
  CHECK_NEAR(e.x, -5 * DEG2RAD, 1e-3); CHECK_NEAR(e.y, 0, 1e-3); CHECK_NEAR(e.z, 0, 1e-3);
  Vec3 ey = attitudeErrorRad(Quat::fromEuler(0, 0, 10 * DEG2RAD), levelTarget(30 * DEG2RAD));
  CHECK_NEAR(ey.z, 20 * DEG2RAD, 1e-3);
}

TEST(attitude_error_shortest_path) {
  Vec3 e = attitudeErrorRad(Quat::fromEuler(0, 0, 179 * DEG2RAD), levelTarget(-179 * DEG2RAD));
  CHECK_NEAR(std::fabs(e.z), 2 * DEG2RAD, 1e-3);
}
