#include <cstring>
#include <string>
#include "bench.h"
#include "sb_autotune.h"
#include "sb_cli.h"
#include "sb_log.h"
using namespace sb;

static bool g_saved = false;
static uint16_t g_esc = 0;
static bool saveHook(const Settings&) { g_saved = true; return true; }
static void escHook(uint16_t hz) { g_esc = hz; }

struct CliBench : Bench {
  Cli cli; Autotune at; BlackBox bb; LogRec buf[600]; std::string text;
  TextSink sink{[](void* ctx, const char* s) { static_cast<std::string*>(ctx)->append(s).append("\n"); }, &text};
  CliHooks hooks{saveHook, escHook};
  CliBench() {
    bb.init(buf, 600);
    after_step = [this] { cli.tick(c, s, at, bb, hooks, sink, &out); };
  }
  std::string cmd(const char* line) { text.clear(); cli.handle(line, c, s, at, bb, hooks, sink); return text; }
  void runUntilIdle(int max_ms) { for (int i = 0; i < max_ms && cli.busy(); i++) tick(); }
};

static bool starts(const std::string& s, const char* p) { return s.rfind(p, 0) == 0; }

TEST(armed_locked_settings_refused) {
  CliBench b; b.calibrate(); CHECK(starts(b.cmd("arm"), "OK"));
  CHECK(starts(b.cmd("set gyro_lpf_hz 80"), "ERR"));
  CHECK(starts(b.cmd("set rate_rp_p 2.5"), "OK"));
  CHECK_NEAR(b.c.pid(0).p, 2.5, 1e-6); CHECK_NEAR(b.s.rate_rp_p, 2.5, 1e-6);
}

TEST(set_disarmed_applies_filters) {
  CliBench b; b.calibrate();
  CHECK(starts(b.cmd("set esc_rate_hz 400"), "OK")); CHECK(g_esc == 400);
  CHECK(starts(b.cmd("set gyro_lpf_hz 80"), "OK")); CHECK(b.c.calibDone());  // no re-calibration
}

TEST(hold_reports_result) {
  CliBench b; b.calibrate();
  CHECK(starts(b.cmd("hold 8"), "OK"));
  b.text.clear(); b.runUntilIdle(12000);
  CHECK(b.text.find("HASIL hold: roll rms") != std::string::npos);
  CHECK(!b.c.armed());
}

TEST(thr_requires_arm) {
  CliBench b; b.calibrate();
  CHECK(starts(b.cmd("thr 1300"), "ERR"));
}

TEST(motor_test_limits) {
  CliBench b; b.calibrate();
  CHECK(starts(b.cmd("motor test 1 1400 2"), "ERR"));
  CHECK(starts(b.cmd("motor test 1 1150 6"), "ERR"));
  CHECK(starts(b.cmd("motor test 2 1150 1"), "OK"));
  b.run(600); CHECK(b.out.motor_us[1] > 1000 && b.out.motor_us[1] <= 1150 && b.out.motor_us[0] == 1000);
  b.run(500); CHECK(b.out.motor_us[1] == 1000);
}

TEST(line_aborts_autotune) {
  CliBench b; b.calibrate(); b.cmd("arm"); b.cmd("thr 1300"); b.run(3000);
  const float d0 = b.s.rate_rp_d;
  CHECK(starts(b.cmd("autotune roll"), "OK")); b.run(3000); CHECK(b.at.running());
  b.cmd("status");
  CHECK(!b.at.running()); CHECK_NEAR(b.s.rate_rp_d, d0, 1e-9);
}

TEST(kill_always_works) {
  CliBench b; b.calibrate(); b.cmd("arm"); b.cmd("thr 1300"); b.run(500);
  CHECK(starts(b.cmd("kill"), "OK")); b.tick();
  for (int i = 0; i < 4; i++) CHECK(b.out.motor_us[i] == 1000);
}

TEST(save_and_dump) {
  CliBench b; g_saved = false;
  CHECK(starts(b.cmd("save"), "OK")); CHECK(g_saved);
  std::string d = b.cmd("dump"); CHECK(d.find("rate_rp_p 2") != std::string::npos);
  CHECK(starts(b.cmd("get angle_p"), "angle_p 3"));
  CHECK(starts(b.cmd("bogus"), "ERR"));
}

TEST(log_start_dump) {
  CliBench b; b.calibrate(); b.cmd("arm"); b.cmd("thr 1300");
  CHECK(starts(b.cmd("log start"), "OK")); b.run(1300); b.cmd("disarm");
  std::string d = b.cmd("log dump");
  CHECK(d.find("BBX1 600 500") != std::string::npos); CHECK(d.find("BBX END") != std::string::npos);
}

TEST(calib_level_sets_offsets) {
  CliBench b; b.calibrate();
  CHECK(starts(b.cmd("calib level"), "OK")); b.runUntilIdle(2000);
  CHECK(b.text.find("calib level selesai") != std::string::npos);
  CHECK(std::fabs(b.s.acc_off_x) < 0.05f);
}

TEST(tele_streams_csv) {
  CliBench b; b.calibrate(); b.cmd("tele 10"); b.text.clear(); b.run(250);
  CHECK(b.text.find(',') != std::string::npos);
  b.cmd("tele off"); b.text.clear(); b.run(250); CHECK(b.text.empty());
}

TEST(save_and_log_dump_refused_when_armed) {
  CliBench b; b.calibrate(); b.cmd("arm"); g_saved = false;
  CHECK(starts(b.cmd("save"), "ERR")); CHECK(!g_saved);  // NVS write stalls the loop for tens of ms
  CHECK(starts(b.cmd("log dump"), "ERR"));
}

TEST(motor_test_ramps_up) {
  CliBench b; b.calibrate();
  CHECK(starts(b.cmd("motor test 1 1200 5"), "OK"));
  b.tick(); CHECK(b.out.motor_us[0] <= 1002);
  b.run(999); CHECK(b.out.motor_us[0] >= 1095 && b.out.motor_us[0] <= 1105);
  b.run(1500); CHECK(b.out.motor_us[0] == 1200);
}
