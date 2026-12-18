#include <cstring>
#include <string>
#include <vector>
#include "check.h"
#include "sb_log.h"
using namespace sb;

static std::vector<std::string> g_lines;
static void sink(const char* s) { g_lines.push_back(s); }

static Telemetry tele(int i) {
  Telemetry t{};
  for (int a = 0; a < 3; a++) { t.gyro_f[a] = i * 0.1f + a; t.sp[a] = -i * 0.2f; t.pid[a] = a * 7.f - i; t.gyro_raw[a] = i * 0.3f; }
  for (int m = 0; m < 4; m++) t.m[m] = (uint16_t)(1100 + i + m);
  t.notch_hz[0] = 105; t.roll = i * 0.01f; t.pitch = -i * 0.01f;
  return t;
}

TEST(log_roundtrip) {
  static LogRec buf[5000]; BlackBox bb; bb.init(buf, 5000); bb.start();
  for (int i = 0; i < 600; i++) bb.push(tele(i));  // every 2nd kept -> 300
  CHECK(bb.count() == 300);
  g_lines.clear(); CHECK(bb.dump(sink) > 2);
  CHECK(g_lines.front().rfind("BBX1 300 500", 0) == 0);
  CHECK(g_lines.back().rfind("BBX END ", 0) == 0);
  std::vector<LogRec> out; CHECK(decodeDump(g_lines, &out));
  CHECK(out.size() == 300);
  CHECK(std::memcmp(out.data(), buf, 300 * sizeof(LogRec)) == 0);
  CHECK(out[10].m[0] == 1120); CHECK(out[10].gyro_f[1] == (int16_t)std::lround((20 * 0.1f + 1) * 10));
  g_lines[2][5] = g_lines[2][5] == 'A' ? 'B' : 'A';
  CHECK(!decodeDump(g_lines, &out));  // CRC catches corruption
}

TEST(log_stops_when_full) {
  static LogRec buf[5000]; BlackBox bb; bb.init(buf, 5000); bb.start();
  for (int i = 0; i < 10000; i++) bb.push(tele(i % 100));
  CHECK(bb.count() == 5000); CHECK(bb.full());
  bb.push(tele(1)); CHECK(bb.count() == 5000);
}

TEST(log_idle_until_started) {
  static LogRec buf[10]; BlackBox bb; bb.init(buf, 10);
  bb.push(tele(1)); bb.push(tele(2)); CHECK(bb.count() == 0);
}
