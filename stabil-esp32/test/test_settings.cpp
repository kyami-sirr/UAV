#include <cstring>
#include "check.h"
#include "sb_settings.h"
using namespace sb;

TEST(settings_count) { CHECK(settingsCount() == 37); }

TEST(settings_defaults_are_rig_tuned) {
  Settings s; settingsDefaults(&s);
  CHECK_NEAR(s.angle_p, 3, 1e-6); CHECK_NEAR(s.rate_rp_p, 2, 1e-6);
  CHECK_NEAR(s.rate_rp_i, 3, 1e-6); CHECK_NEAR(s.rate_rp_d, 0.03, 1e-6);
  CHECK_NEAR(s.motor_max_us, 1600, 1e-6); CHECK_NEAR(s.hover_thr_us, 1300, 1e-6);
  CHECK_NEAR(s.esc_rate_hz, 490, 1e-6); CHECK(s.dyn_notch_on == 1);
}

TEST(settings_ranges) {
  Settings s; settingsDefaults(&s); char err[64];
  CHECK(!settingSet(&s, "motor_max_us", "1800", err, sizeof err));
  CHECK(!settingSet(&s, "nope", "1", err, sizeof err));
  CHECK(settingSet(&s, "rate_rp_p", "2.5", err, sizeof err)); CHECK_NEAR(s.rate_rp_p, 2.5, 1e-6);
}

TEST(armed_locked) {
  CHECK(settingIsArmedLocked("gyro_lpf_hz")); CHECK(settingIsArmedLocked("dyn_notch_q"));
  CHECK(settingIsArmedLocked("motor_max_us")); CHECK(settingIsArmedLocked("esc_rate_hz"));
  CHECK(settingIsArmedLocked("acc_off_x")); CHECK(settingIsArmedLocked("max_arm_s"));
  CHECK(settingIsArmedLocked("link_timeout_ms"));
  CHECK(!settingIsArmedLocked("rate_rp_p")); CHECK(!settingIsArmedLocked("angle_p"));
  CHECK(!settingIsArmedLocked("hover_thr_us"));
}

TEST(settings_roundtrip) {
  Settings a; settingsDefaults(&a); a.rate_rp_d = 0.041f; a.dyn_notch_on = 0;
  uint8_t buf[1024]; int n = settingsSerialize(a, buf, sizeof buf); CHECK(n > 0);
  Settings b; settingsDefaults(&b); CHECK(settingsDeserialize(&b, buf, n));
  CHECK(std::memcmp(&a, &b, sizeof a) == 0);
  buf[10] ^= 1; Settings c; settingsDefaults(&c); Settings c0 = c;
  CHECK(!settingsDeserialize(&c, buf, n)); CHECK(std::memcmp(&c, &c0, sizeof c) == 0);
}
