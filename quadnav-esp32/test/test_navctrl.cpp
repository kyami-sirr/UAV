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
  PosController p; p.init(defs()); p.setTarget(1000, 0); p.setVelocityFeedForward(0, 0, 8);
  float r, pi; p.update(0.02f, {0, 0, 0}, {0, 0, 0}, 0, &r, &pi);
  CHECK_NEAR(pi, -20, 0.01); CHECK_NEAR(r, 0, 0.01);
}
TEST(pos_east_at_heading_north_rolls_right) {
  PosController p; p.init(defs()); p.setTarget(0, 10); p.setVelocityFeedForward(0, 0, 2);
  float r, pi; p.update(0.02f, {0, 0, 0}, {0, 0, 0}, 0, &r, &pi);
  CHECK(r > 0); CHECK(fabsf(pi) < 0.5f);
}
TEST(pos_south_with_heading_south_is_forward) {
  PosController p; p.init(defs()); p.setTarget(-10, 0); p.setVelocityFeedForward(0, 0, 2);
  float r, pi; p.update(0.02f, {0, 0, 0}, {0, 0, 0}, 3.1415927f, &r, &pi);
  CHECK(pi < 0); CHECK(fabsf(r) < 0.5f);
}
TEST(pos_speed_limit_caps_target_velocity) {
  PosController p; p.init(defs()); p.setTarget(1000, 0); p.setVelocityFeedForward(0, 0, 2);
  float r, pi; p.update(0.02f, {0, 0, 0}, {2, 0, 0}, 0, &r, &pi);  // already at the limit
  CHECK(fabsf(pi) < 0.5f);
}
TEST(pos_reset_while_moving_no_kick) {
  PosController p; p.init(defs()); p.setTarget(0, 0); p.reset();
  float r, p1, p2; p.update(0.02f, {0, 0, 0}, {1, 0, 0}, 0, &r, &p1);
  for (int k = 0; k < 50; k++) p.update(0.02f, {0, 0, 0}, {1, 0, 0}, 0, &r, &p2);
  CHECK(fabsf(p1 - p2) < 3.f);
}
TEST(alt_descent_clamped) {
  Settings s = defs(); AltController a; a.init(s); a.setTargetAlt(-100);
  a.update(0.02f, 0, 0, 1);
  CHECK_NEAR(a.targetVz(), -s.max_descent, 1e-6);
}
TEST(alt_throttle_clamped) {
  Settings s = defs(); s.hover_thr_us = 1200; s.motor_idle_us = 1300;
  AltController a; a.init(s); a.setTargetAlt(-100);
  CHECK_NEAR(a.update(0.02f, 0, 5, 1), 1300, 1e-3);
  AltController b; b.init(defs()); b.setTargetAlt(100);
  CHECK_NEAR(b.update(0.02f, 0, -5, 1), 1850, 1e-3);
}
TEST(alt_tilt_floor) {
  Settings s = defs(); s.hover_thr_us = 1200;
  AltController a; a.init(s); a.setTargetAlt(5);
  CHECK_NEAR(a.update(0.02f, 5, 0, 0.3f), 1200 / 0.7f, 1);
}
