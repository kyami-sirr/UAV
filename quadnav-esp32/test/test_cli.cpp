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
  th::CoreRig r; qn::Cli cli;
  r.calibrate();
  r.run(500);
  std::string h = run(cli, r.core, "wp here 5");
  if (r.t().xy_valid && r.t().home_set) CHECK(ok(h) && r.core.mission().count() == 1);
  else CHECK(err(h) && r.core.mission().count() == 0);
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
