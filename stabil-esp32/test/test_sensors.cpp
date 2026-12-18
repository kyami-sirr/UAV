#include <cmath>
#include <cstring>
#include "check.h"
#include "sb_sensors.h"
using namespace sb;

TEST(acc_mapping_level) {
  Settings s; settingsDefaults(&s);
  int16_t r[3] = {0, 0, 4096};
  Vec3 a = mapAccRaw(r, s);
  CHECK_NEAR(a.x, 0, 1e-6); CHECK_NEAR(a.y, 0, 1e-6); CHECK_NEAR(a.z, -1, 1e-6);
}
TEST(acc_mapping_nose_down) {
  Settings s; settingsDefaults(&s);
  int16_t r[3] = {0, 4096, 0};
  Vec3 a = mapAccRaw(r, s);
  CHECK_NEAR(a.x, -1, 1e-6); CHECK_NEAR(a.y, 0, 1e-6); CHECK_NEAR(a.z, 0, 1e-6);
}
TEST(gyro_mapping) {
  int16_t r[3] = {0, -655, 0};
  CHECK_NEAR(mapGyroRaw(r).x, 10, 0.01);
  int16_t r2[3] = {0, 0, -655};
  CHECK_NEAR(mapGyroRaw(r2).z, 10, 0.01);
}
TEST(gyrocal_rejects_motion) {
  GyroCal g; g.start(2000);
  Vec3 acc{0, 0, -1}, bias{1.5f, -0.7f, 0.3f};
  for (int i = 0; i < 1999; i++) CHECK(!g.feed(bias, acc));
  CHECK(g.feed(bias, acc));
  CHECK(g.done() && !g.failed());
  CHECK_NEAR(g.bias().x, 1.5, 0.01); CHECK_NEAR(g.bias().y, -0.7, 0.01); CHECK_NEAR(g.bias().z, 0.3, 0.01);

  GyroCal m; m.start(2000);
  for (int i = 0; i < 500; i++) m.feed(bias, acc);
  m.feed(bias + Vec3{10, 0, 0}, acc);  // spike restarts
  for (int i = 0; i < 1999; i++) m.feed(bias, acc);
  CHECK(!m.done());  // restarted: only 1999 of 2000 since the spike
  m.feed(bias, acc);
  CHECK(m.done() && !m.failed());
  GyroCal f; f.start(2000);
  for (int k = 0; k < 5; k++) { f.feed(bias, acc); f.feed(bias + Vec3{10, 0, 0}, acc); }
  CHECK(f.failed() && !f.done());
  GyroCal t; t.start(100);  // |acc| off 1 g = motion
  t.feed(bias, acc); t.feed(bias, Vec3{0, 0, -1.3f});
  for (int i = 0; i < 99; i++) t.feed(bias, acc);
  CHECK(!t.done());
}
TEST(acclevel_offset) {
  AccLevelCal c; c.start(1000);
  Vec3 raw{0.02f, -0.01f, -1.03f};
  bool d = false;
  for (int i = 0; i < 1000; i++) d = c.feed(raw);
  CHECK(d && c.done());
  CHECK_NEAR(c.offset().x, 0.02, 1e-5); CHECK_NEAR(c.offset().y, -0.01, 1e-5); CHECK_NEAR(c.offset().z, -0.03, 1e-5);
}
