#include <cstring>
#include "check.h"
#include "fc_settings.h"
using namespace qn;

TEST(defaults_match_spec) {
  Settings s;
  settingsDefaults(&s);
  CHECK_NEAR(s.angle_p, 4.2, 1e-6);
  CHECK(s.rig_mode == 1);
  CHECK_NEAR(s.wp_radius, 2.0, 1e-6);
  CHECK_NEAR(s.rx_failsafe_us, 950, 1e-6);
  CHECK_NEAR(s.mag_bias_y, 442.25, 1e-4);
  CHECK(s.looptime_us == 1000);
  CHECK(settingsCount() == 83);
}

TEST(set_rejects_unknown_and_out_of_range) {
  Settings s;
  settingsDefaults(&s);
  char err[64] = "";
  CHECK(!settingSet(&s, "max_angle", "80", err, sizeof err));
  CHECK(std::strstr(err, "10") && std::strstr(err, "45"));
  CHECK_NEAR(s.max_angle, 30, 1e-6);
  CHECK(!settingSet(&s, "nosuch", "1", err, sizeof err));
  CHECK(!settingSet(&s, "max_angle", "12abc", err, sizeof err));
  CHECK(!settingSet(&s, "max_angle", "", err, sizeof err));
  CHECK(!settingSet(&s, "max_angle", "nan", err, sizeof err));
  CHECK(!settingSet(&s, "looptime_us", "1000.5", err, sizeof err));
}

TEST(set_accepts_valid) {
  Settings s;
  settingsDefaults(&s);
  char err[64];
  CHECK(settingSet(&s, "nav_speed", "3.5", err, sizeof err));
  CHECK_NEAR(s.nav_speed, 3.5, 1e-6);
  CHECK(settingSet(&s, "rig_home_lat_e7", "-62001234", err, sizeof err));
  CHECK(s.rig_home_lat_e7 == -62001234);
  CHECK(settingSet(&s, "rig_mode", "0", err, sizeof err));
  CHECK(s.rig_mode == 0);
  char out[32];
  CHECK(settingGet(s, "rig_home_lat_e7", out, sizeof out));
  CHECK(std::strcmp(out, "-62001234") == 0);
  CHECK(settingGet(s, "nav_speed", out, sizeof out));
  CHECK(std::strcmp(out, "3.5") == 0);
  CHECK(!settingGet(s, "nosuch", out, sizeof out));
}

TEST(armed_locked) {
  CHECK(settingIsArmedLocked("rig_mode"));
  CHECK(settingIsArmedLocked("looptime_us"));
  CHECK(settingIsArmedLocked("esc_rate_hz"));
  CHECK(settingIsArmedLocked("mag_bias_x"));
  CHECK(settingIsArmedLocked("acc_off_z"));
  CHECK(!settingIsArmedLocked("angle_p"));
  for (const char* n : {"rig_pwm_max", "rig_pwm_offset", "rig_tilt_max", "max_tilt_disarm"}) CHECK(settingIsArmedLocked(n));
}

TEST(applies_at_arm_list) {
  for (const char* n : {"gyro_lpf_hz", "dterm_lpf_hz", "vz_p", "vel_i", "pos_p", "w_z_baro_p", "hover_thr_us"})
    CHECK(settingAppliesAtArm(n));
  for (const char* n : {"rate_rp_p", "rate_rp_i", "rate_rp_d", "rate_y_p", "angle_p", "wp_radius", "nav_speed"})
    CHECK(!settingAppliesAtArm(n));
  for (int i = 0; i < settingsCount(); i++) CHECK(!(settingAppliesAtArm(settingName(i)) && settingIsArmedLocked(settingName(i))));
}

TEST(serialize_roundtrip) {
  Settings a;
  settingsDefaults(&a);
  char err[64];
  CHECK(settingSet(&a, "angle_p", "5.5", err, sizeof err));
  CHECK(settingSet(&a, "rth_land", "0", err, sizeof err));
  CHECK(settingSet(&a, "rig_home_lon_e7", "1067000000", err, sizeof err));
  CHECK(settingSet(&a, "mag_bias_x", "-100.25", err, sizeof err));
  CHECK(settingSet(&a, "looptime_us", "800", err, sizeof err));
  uint8_t buf[2048];
  int n = settingsSerialize(a, buf, sizeof buf);
  CHECK(n > 0);
  CHECK(settingsSerialize(a, buf, 10) == 0);
  Settings b;
  settingsDefaults(&b);
  CHECK(settingsDeserialize(&b, buf, n));
  CHECK_NEAR(b.angle_p, 5.5, 1e-6);
  CHECK(b.rth_land == 0);
  CHECK(b.rig_home_lon_e7 == 1067000000);
  CHECK_NEAR(b.mag_bias_x, -100.25, 1e-6);
  CHECK(b.looptime_us == 800);

  buf[n / 2] ^= 0x10;
  Settings c;
  settingsDefaults(&c);
  CHECK(!settingsDeserialize(&c, buf, n));
  CHECK_NEAR(c.angle_p, 4.2, 1e-6);
  CHECK(c.rth_land == 1);
  CHECK(!settingsDeserialize(&c, buf, 5));
}

TEST(deserialize_ignores_unknown_entries) {
  Settings a;
  settingsDefaults(&a);
  uint8_t buf[2048];
  int n = settingsSerialize(a, buf, sizeof buf);
  // Corrupt the first entry's hash (offset 7) to an unknown one and fix the CRC.
  buf[7] ^= 0xFF;
  uint16_t crc = crc16ccitt(buf, n - 2);
  buf[n - 2] = crc >> 8;
  buf[n - 1] = crc & 0xFF;
  Settings b;
  settingsDefaults(&b);
  b.looptime_us = 1500;  // first table entry; its hash is corrupted so it must survive
  CHECK(settingsDeserialize(&b, buf, n));
  CHECK(b.looptime_us == 1500);
  CHECK(crc16ccitt((const uint8_t*)"123456789", 9) == 0x29B1);
}

TEST(boundary_float_survives_roundtrip) {
  Settings a;
  settingsDefaults(&a);
  char err[64];
  CHECK(settingSet(&a, "ahrs_ki", "0.1", err, sizeof err));
  uint8_t buf[2048];
  int n = settingsSerialize(a, buf, sizeof buf);
  Settings b;
  settingsDefaults(&b);
  CHECK(settingsDeserialize(&b, buf, n));
  CHECK_NEAR(b.ahrs_ki, 0.1, 1e-7);
}

TEST(gyro_offsets_not_persisted_and_mag_decl_not_locked) {
  Settings a;
  settingsDefaults(&a);
  char err[64];
  CHECK(settingSet(&a, "gyro_off_x", "5", err, sizeof err));
  uint8_t buf[2048];
  int n = settingsSerialize(a, buf, sizeof buf);
  Settings b;
  settingsDefaults(&b);
  CHECK(settingsDeserialize(&b, buf, n));
  CHECK_NEAR(b.gyro_off_x, 0, 1e-9);
  CHECK(!settingIsArmedLocked("mag_decl_deg"));
  CHECK(settingIsArmedLocked("mag_dev_sin2"));
  CHECK(settingIsArmedLocked("mag_scale_z"));
}

TEST(hashes_unique) {
  for (int i = 0; i < settingsCount(); i++)
    for (int j = i + 1; j < settingsCount(); j++) {
      uint32_t h[2];
      const char* nm[2] = {settingName(i), settingName(j)};
      for (int k = 0; k < 2; k++) {
        h[k] = 2166136261u;
        for (const char* c = nm[k]; *c; ++c) h[k] = (h[k] ^ (uint8_t)*c) * 16777619u;
      }
      CHECK(h[0] != h[1]);
    }
}

TEST(out_of_range_entry_skipped_others_load) {
  Settings a;
  settingsDefaults(&a);
  char err[64];
  CHECK(settingSet(&a, "angle_p", "5.5", err, sizeof err));
  uint8_t buf[2048];
  int n = settingsSerialize(a, buf, sizeof buf);
  buf[11] = 0x9F; buf[12] = 0x86; buf[13] = 0x01; buf[14] = 0x00;  // entry 0 (looptime_us) = 99999
  uint16_t crc = crc16ccitt(buf, n - 2);
  buf[n - 2] = crc >> 8;
  buf[n - 1] = crc & 0xFF;
  Settings b;
  settingsDefaults(&b);
  CHECK(settingsDeserialize(&b, buf, n));
  CHECK(b.looptime_us == 1000);
  CHECK_NEAR(b.angle_p, 5.5, 1e-6);
}
