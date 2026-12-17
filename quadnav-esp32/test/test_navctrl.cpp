#include <cmath>
#include "check.h"
#include "fc_navctrl.h"
using namespace qn;

static Settings defs() { Settings s; settingsDefaults(&s); return s; }

TEST(alt_hover_feedforward) {
  AltController a; a.init(defs()); a.setTargetAlt(5);
  CHECK_NEAR(a.update(0.02f, 5, 0, 1), 1540, 1);
}
TEST(alt_climb_limited) {
  Settings s = defs(); AltController a; a.init(s); a.setTargetAlt(100);
  a.update(0.02f, 0, 0, 1);
  CHECK_NEAR(a.targetVz(), s.max_climb, 1e-6);
}
TEST(tilt_compensation) {
  AltController a; a.init(defs()); a.setTargetAlt(5);
  CHECK_NEAR(a.update(0.02f, 5, 0, 0.866f), 1540 / 0.866f, 1);
}
TEST(alt_reset_is_bumpless) {
  AltController a; a.init(defs());
  a.reset(7, 0.3f, 1600);
  CHECK_NEAR(a.targetAlt(), 7, 1e-6);
  CHECK_NEAR(a.update(0.02f, 7, 0.3f, 1), 1600, 2);
}
TEST(pos_forward_needs_nose_down) {
  PosController p; p.init(defs()); p.setTarget(10, 0); p.setVelocityFeedForward(0, 0, 2);
  float r, pi; p.update(0.02f, {0, 0, 0}, {0, 0, 0}, 0, &r, &pi);
  CHECK(pi < 0); CHECK_NEAR(r, 0, 0.01);
}
TEST(pos_east_with_heading_east_is_forward) {
  PosController p; p.init(defs()); p.setTarget(0, 10); p.setVelocityFeedForward(0, 0, 2);
  float r, pi; p.update(0.02f, {0, 0, 0}, {0, 0, 0}, 1.5707963f, &r, &pi);
  CHECK(pi < 0); CHECK(fabsf(r) < 0.5f);
}
TEST(pos_bank_limited) {
  PosController p; p.init(defs()); p.setTarget(1000, 1000); p.setVelocityFeedForward(0, 0, 8);
  float r, pi; p.update(0.02f, {0, 0, 0}, {0, 0, 0}, 0.3f, &r, &pi);
  CHECK(fabsf(pi) <= 20.001f); CHECK(fabsf(r) <= 20.001f);
}
