#include <cmath>
#include <cstring>
#include "check.h"
#include "fc_sensors.h"
using namespace qn;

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
TEST(mag_mapping_matches_v36) {
  Settings s; settingsDefaults(&s);
  const int16_t in[3][3] = {{100, 200, -300}, {-250, 40, 500}, {0, 0, 0}};
  float a = -s.mag_dev_sin2 * 0.01745329f, b = s.mag_dev_cos2 * 0.01745329f;
  float det = (1 + a) * (1 - a) - b * b;
  float K0 = (1 - a) / det, K1 = -b / det, K3 = (1 + a) / det;
  for (auto& h : in) {
    float ux = (-h[0] - s.mag_bias_x) * s.mag_scale_x;
    float uy = (h[1] - s.mag_bias_y) * s.mag_scale_y;
    float uz = (-h[2] - s.mag_bias_z) * s.mag_scale_z;
    float vx = K0 * ux + K1 * uy, vy = K1 * ux + K3 * uy;
    Vec3 m = mapMagRaw(h, s);
    CHECK_NEAR(m.x, vx, 1e-3); CHECK_NEAR(m.y, -vy, 1e-3); CHECK_NEAR(m.z, -uz, 1e-3);
  }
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
TEST(magcal_rejects_small_span) {
  Settings s; settingsDefaults(&s); Settings before = s;
  char rep[96];
  MagCal c; c.start();
  const int16_t a[3] = {100, 100, 100}, b[3] = {150, 400, 400};  // x span 50 < 200
  c.feed(a); c.feed(b);
  CHECK(!c.finish(&s, rep, sizeof rep));
  CHECK(std::strstr(rep, "X") != nullptr);
  CHECK(s.mag_bias_x == before.mag_bias_x);
}
TEST(magcal_computes_bias_scale) {
  Settings s; settingsDefaults(&s);
  char rep[96];
  MagCal c; c.start();
  // raw extremes; mount x=-hx, z=-hz. Mount ranges: x [-300,100] r200, y [0,600] r300, z [-400,-100] r150... use spans >=200
  const int16_t p[6][3] = {{-100, 0, 0}, {300, 0, 0}, {0, 0, 0}, {0, 600, 0}, {0, 300, 400}, {0, 300, -400}};
  for (auto& h : p) c.feed(h);
  CHECK(c.finish(&s, rep, sizeof rep));
  // mount: x in [-300,100] bias -100 r200; y [0,600] bias 300 r300; z [-400,400] bias 0 r400; avg 300
  CHECK_NEAR(s.mag_bias_x, -100, 1e-3); CHECK_NEAR(s.mag_bias_y, 300, 1e-3); CHECK_NEAR(s.mag_bias_z, 0, 1e-3);
  CHECK_NEAR(s.mag_scale_x, 1.5, 1e-4); CHECK_NEAR(s.mag_scale_y, 1.0, 1e-4); CHECK_NEAR(s.mag_scale_z, 0.75, 1e-4);
}
