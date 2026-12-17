#include <cstring>
#include <string>
#include "check.h"
#include "core_helpers.h"
#include "fc_cli.h"

namespace {
struct Cap : qn::TextSink {
  std::string s;
  void write(const char* t) override { s += t; }
};
int lines(const std::string& s) { int n = 0; for (char c : s) n += c == '\n'; return n; }
int commas(const std::string& s) { int n = 0; for (char c : s) n += c == ','; return n; }
std::string run(qn::Cli& cli, qn::FlightCore& fc, const char* line) {
  Cap c;
  cli.execute(line, fc, c);
  return c.s;
}
bool has(const std::string& s, const char* t) { return s.find(t) != std::string::npos; }
bool ok(const std::string& s) { return s.rfind("OK", 0) == 0; }
bool err(const std::string& s) { return s.rfind("ERR", 0) == 0; }
}  // namespace

TEST(help_lists_core_commands) {
  th::CoreRig r; qn::Cli cli;
  std::string h = run(cli, r.core, "help");
  for (const char* k : {"arm", "takeoff", "wp add", "mission start", "kill"}) CHECK(has(h, k));
}

TEST(wp_add_list_clear) {
  th::CoreRig r; qn::Cli cli;
  CHECK(ok(run(cli, r.core, "wp add -6.2001 106.8166 10")));
  CHECK(ok(run(cli, r.core, "WP hold -6.2003 106.8170 10 30\r")));
  std::string l = run(cli, r.core, "wp list");
  CHECK(lines(l) == 3);  // header + 2
  CHECK(has(l, "lat_e7=-62001000"));
  CHECK(has(l, "HOLD") && has(l, "param=30"));
  CHECK(err(run(cli, r.core, "wp add -6.2001 106.8166")));
  CHECK(err(run(cli, r.core, "wp add -6.20010001 106.8166 10")));
  CHECK(ok(run(cli, r.core, "wp del 1")) && r.core.mission().count() == 1);
  CHECK(ok(run(cli, r.core, "wp clear")));
  CHECK(has(run(cli, r.core, "wp list"), "OK 0"));
  CHECK(lines(run(cli, r.core, "wp list")) == 1);
}

TEST(wp_here_needs_position) {
  {
    th::CoreRig r; qn::Cli cli;
    r.run(10);
    CHECK(err(run(cli, r.core, "wp here 5")) && r.core.mission().count() == 0);
  }
  th::CoreRig r(0); qn::Cli cli;
  r.calibrate();
  CHECK(r.arm());
  r.gpsFix(true);
  r.run(100);
  CHECK(r.t().xy_valid && r.t().home_set);
  CHECK(ok(run(cli, r.core, "wp here 5")));
  CHECK(r.core.mission().count() == 1);
  const qn::Wp& w = r.core.mission().at(0);
  CHECK(std::abs(w.lat_e7 - (-62001234)) < 200);  // ~2 m
  CHECK(std::abs(w.lon_e7 - 1068166000) < 200);
  CHECK(w.alt_m == 5.f);
}

TEST(parse_edges_and_armed_calibration_set) {
  th::CoreRig r; qn::Cli cli;
  CHECK(ok(run(cli, r.core, "wp add -0.5 .5 3")));
  CHECK(r.core.mission().at(0).lat_e7 == -5000000 && r.core.mission().at(0).lon_e7 == 5000000);
  CHECK(err(run(cli, r.core, "wp add 12345.0 1 3")));
  CHECK(err(run(cli, r.core, "wp add 90.0000001 1 3")));
  CHECK(err(run(cli, r.core, "wp add 91 1 3")));
  CHECK(ok(run(cli, r.core, "wp add 90 -180 3")));
  CHECK(err(run(cli, r.core, "wp add 1 181 3")));
  CHECK(err(run(cli, r.core, "wp add . 1 3")));
  r.calibrate();
  CHECK(r.arm());
  CHECK(err(run(cli, r.core, "set mag_bias_x 1")));
}

TEST(tele_extreme_values_fit) {
  qn::Cli cli;
  th::CoreRig r; r.run(10);
  qn::Telemetry t = r.t();
  t.t_ms = 4294967295u;
  t.pos = {99999.99f, -99999.99f, 0}; t.vel = {-999.9f, -999.9f, -999.9f};
  t.alt_up = -99999.99f; t.target_alt = 99999.99f; t.roll = t.pitch = -180.f; t.heading = 359.9f;
  for (int i = 0; i < 4; i++) t.motor_cmd[i] = 65535;
  t.throttle = 65535; t.ch5 = t.ch6 = 65535; t.vbat = 99.99f; t.wp_index = 29;
  t.loop_dt_mean_us = t.loop_dt_max_us = 99999.f; t.failsafe = 255; t.gps_sats = t.gps_fix = 255;
  Cap h, d;
  cli.formatTeleHeader(h);
  cli.formatTele(t, d);
  CHECK(commas(h.s) == commas(d.s));
  CHECK(lines(d.s) == 1 && d.s.size() > 100);
}

TEST(set_get_roundtrip_and_errors) {
  th::CoreRig r; qn::Cli cli;
  CHECK(ok(run(cli, r.core, "set nav_speed 3")));
  CHECK(has(run(cli, r.core, "get nav_speed"), "3"));
  CHECK(err(run(cli, r.core, "set nav_speed 99")));
  CHECK(err(run(cli, r.core, "get nope")));
  CHECK(err(run(cli, r.core, "set nav_speed")));
  std::string d = run(cli, r.core, "dump");
  CHECK(has(d, "set nav_speed 3"));
  CHECK(lines(d) == qn::settingsCount() + 1);
}

TEST(save_flags_and_defaults) {
  th::CoreRig r; qn::Cli cli;
  CHECK(ok(run(cli, r.core, "save")) && cli.wantsSave());
  CHECK(ok(run(cli, r.core, "mission save")) && cli.wantsMissionSave());
  CHECK(ok(run(cli, r.core, "mission load")) && cli.wantsMissionLoad());
  cli.clearSave();
  CHECK(!cli.wantsSave() && !cli.wantsMissionSave() && !cli.wantsMissionLoad());
  run(cli, r.core, "set nav_speed 3");
  CHECK(ok(run(cli, r.core, "defaults")));
  CHECK(r.core.settings().nav_speed == 2.0f);
}

TEST(defaults_keeps_boot_gyro_calibration) {
  th::CoreRig r; qn::Cli cli;
  r.calibrate();
  qn::Settings& s = r.core.settings();
  s.gyro_off_x = 1.5f; s.gyro_off_y = -2.f; s.gyro_off_z = 0.25f;  // measured at boot, never re-measured
  CHECK(ok(run(cli, r.core, "defaults")));
  CHECK(s.gyro_off_x == 1.5f && s.gyro_off_y == -2.f && s.gyro_off_z == 0.25f);
}

TEST(set_while_armed_says_when_it_applies) {
  th::CoreRig r; qn::Cli cli;
  CHECK(run(cli, r.core, "set vz_p 100") == "OK\n");  // disarmed: picked up at arm anyway
  r.calibrate();
  CHECK(r.arm());
  CHECK(run(cli, r.core, "set rate_rp_p 4") == "OK\n");  // live
  CHECK(run(cli, r.core, "set rate_y_d 0.01") == "OK\n");
  CHECK(run(cli, r.core, "set vz_p 90") == "OK (berlaku setelah arm ulang)\n");
  CHECK(run(cli, r.core, "set gyro_lpf_hz 80") == "OK (berlaku setelah arm ulang)\n");
  CHECK(err(run(cli, r.core, "set nav_speed 99")));
  CHECK(err(run(cli, r.core, "set rig_pwm_max 2000")));  // armed-locked
}

TEST(wp_alt_out_of_range_has_reason) {
  th::CoreRig r; qn::Cli cli;
  std::string o = run(cli, r.core, "wp add -6.2001 106.8166 0");
  CHECK(err(o) && has(o, "1..120"));
  CHECK(err(run(cli, r.core, "wp hold -6.2001 106.8166 150 5")));
  CHECK(ok(run(cli, r.core, "wp land -6.2001 106.8166")));
  CHECK(r.core.mission().count() == 1);
}

TEST(armed_refuses_unsafe_commands) {
  th::CoreRig r; qn::Cli cli;
  r.calibrate();
  CHECK(r.arm());
  CHECK(r.core.isArmed());
  for (const char* c : {"motor test 1 1100 1", "calib level", "calib acc", "calib mag", "calib mag stop",
                        "set rig_mode 0", "defaults", "mission save", "mission load", "save"}) {
    std::string o = run(cli, r.core, c);
    CHECK(err(o));
    if (!err(o)) std::printf("  not refused: %s\n", c);
  }
  CHECK(!cli.wantsSave() && !cli.wantsMissionSave() && !cli.wantsMissionLoad());
}

TEST(motor_calib_when_disarmed) {
  th::CoreRig r; qn::Cli cli;
  r.calibrate();
  CHECK(err(run(cli, r.core, "motor test 9 1100 1")));
  CHECK(err(run(cli, r.core, "motor test 1 1100")));
  CHECK(ok(run(cli, r.core, "motor test all 1100 1")));
  CHECK(err(run(cli, r.core, "motor test 1 1400 1")));  // core limit
}

TEST(status_and_tele) {
  th::CoreRig r; qn::Cli cli;
  r.run(10);
  CHECK(has(run(cli, r.core, "status"), "OK RIG MODE"));
  CHECK(has(run(cli, r.core, "status nav"), "nav:"));
  CHECK(err(run(cli, r.core, "status xyz")));
  CHECK(ok(run(cli, r.core, "tele 500")) && cli.teleHz() == 50);
  CHECK(ok(run(cli, r.core, "tele 0")) && cli.teleHz() == 1);
  CHECK(ok(run(cli, r.core, "tele off")) && cli.teleHz() == 0);
  CHECK(err(run(cli, r.core, "tele")));
}

TEST(tele_csv_columns_match_header) {
  th::CoreRig r; qn::Cli cli;
  r.run(10);
  Cap h, d;
  cli.formatTeleHeader(h);
  cli.formatTele(r.t(), d);
  CHECK(h.s.rfind("t_ms,armed,mode,nav,wp,roll,pitch,hdg", 0) == 0);
  CHECK(commas(h.s) == commas(d.s));
}

TEST(unknown_command_err) {
  th::CoreRig r; qn::Cli cli;
  CHECK(err(run(cli, r.core, "banana")));
  CHECK(run(cli, r.core, "").empty());
  CHECK(run(cli, r.core, "\r").empty());
  CHECK(err(run(cli, r.core, "takeoff")));
  CHECK(err(run(cli, r.core, "mode")));
  CHECK(err(run(cli, r.core, std::string(130, 'a').c_str())));
}
