#include <cmath>
#include <limits>
#include "check.h"
#include "fc_estimator.h"
using namespace qn;

static const int32_t kLat = -62001234, kLon = 1068166000;

static GpsSolution gpsAt(const GeoRef& home, float n, float e, float vn, float ve) {
  GpsSolution g;
  geoFromNE(home, n, e, &g.lat_e7, &g.lon_e7);
  g.vel_ned[0] = vn; g.vel_ned[1] = ve;
  g.hacc_m = 1.0f; g.num_sv = 10; g.fix_type = 3; g.valid_fix = true;
  return g;
}

static void setup(PosEstimator* est) {
  Settings s; settingsDefaults(&s);
  est->init(s);
  est->setHome(kLat, kLon, 0.f);
}

// Runs a 1 kHz loop for `secs`; GPS at 5 Hz, baro at 50 Hz. truthN(t) gives true north pos, vn the velocity.
template <class F>
static void run(PosEstimator* est, uint32_t* ms, float secs, Vec3 acc, F truthN, float vn, float baro, bool gps = true) {
  int steps = (int)(secs * 1000.f + 0.5f);
  for (int i = 0; i < steps; i++) {
    (*ms)++;
    est->predict(0.001f, acc);
    if (gps && *ms % 200 == 0) est->correctGps(gpsAt(est->home(), truthN(*ms * 1e-3f - 0.1f), 0, vn, 0), *ms);
    if (*ms % 20 == 0) est->correctBaro(baro, *ms);
    est->update(*ms);
  }
}

TEST(static_converges) {
  PosEstimator est; setup(&est); uint32_t ms = 0;
  auto zero = [](float) { return 0.f; };
  run(&est, &ms, 0.5f, Vec3{0.8f, -0.6f, 0}, zero, 0, 0);  // disturbance
  run(&est, &ms, 10.f, Vec3{0, 0, 0}, zero, 0, 0);
  CHECK(est.pos().norm() < 0.05f);
  CHECK(est.vel().norm() < 0.02f);
  CHECK(est.xyValid()); CHECK(est.zValid());
}

TEST(tracks_constant_velocity) {
  PosEstimator est; setup(&est); uint32_t ms = 0;
  // Static 1 s so the first fix snaps, then a velocity step to 2 m/s north (acc = 0) that the corrections must converge on.
  auto north = [](float t) { return t < 1.f ? 0.f : 2.f * (t - 1.f); };
  run(&est, &ms, 1.f, Vec3{0, 0, 0}, north, 0.f, 0);
  CHECK(est.xyValid());
  run(&est, &ms, 10.f, Vec3{0, 0, 0}, north, 2.f, 0);
  CHECK_NEAR(est.vel().x, 2.0, 0.1);
  CHECK_NEAR(est.pos().x, north(ms * 1e-3f), 0.5);
  CHECK_NEAR(est.pos().y, 0.0, 0.5);
}

TEST(learns_acc_bias) {
  PosEstimator est; setup(&est); uint32_t ms = 0;
  run(&est, &ms, 120.f, Vec3{0.1f, 0, 0}, [](float) { return 0.f; }, 0, 0);
  CHECK_NEAR(est.accBias().x, 0.1, 0.02);
  CHECK(est.pos().norm() < 0.3f);
}

TEST(invalid_after_gps_timeout) {
  PosEstimator est; setup(&est); uint32_t ms = 0;
  auto zero = [](float) { return 0.f; };
  run(&est, &ms, 2.f, Vec3{0, 0, 0}, zero, 0, 0);
  CHECK(est.xyValid());
  run(&est, &ms, 1.4f, Vec3{0, 0, 0}, zero, 0, 0, false);  // last GPS at 2.0 s
  CHECK(est.xyValid());
  run(&est, &ms, 0.11f, Vec3{0, 0, 0}, zero, 0, 0, false);
  CHECK(!est.xyValid());
  CHECK(est.zValid());
}

TEST(xy_invalid_after_gps_degrades) {
  PosEstimator est; setup(&est);
  uint32_t ms = 0;
  for (; ms <= 2000; ms += 200) { est.correctGps(gpsAt(est.home(), 0, 0, 0, 0), ms); est.update(ms); }
  const uint32_t last_good = ms - 200;
  CHECK(est.xyValid());
  GpsSolution bad = gpsAt(est.home(), 0, 0, 0, 0);
  bad.num_sv = 5;  // below gps_min_sats (6)
  for (; ms < last_good + 1500; ms += 100) { est.correctGps(bad, ms); est.update(ms); CHECK(est.xyValid()); }
  est.correctGps(bad, last_good + 1510); est.update(last_good + 1510);
  CHECK(!est.xyValid());
}

TEST(xy_invalid_with_poor_gps) {
  PosEstimator est; setup(&est);
  GpsSolution g = gpsAt(est.home(), 0, 0, 0, 0);
  g.num_sv = 4;
  est.correctGps(g, 200); est.update(200);
  CHECK(!est.xyValid());
  g = gpsAt(est.home(), 0, 0, 0, 0); g.hacc_m = 10.f;
  est.correctGps(g, 400); est.update(400);
  CHECK(!est.xyValid());
  g = gpsAt(est.home(), 0, 0, 0, 0);
  est.correctGps(g, 600); est.update(600);
  CHECK(est.xyValid());
}

TEST(estimator_survives_dt_extremes) {
  PosEstimator est; setup(&est); uint32_t ms = 0;
  auto zero = [](float) { return 0.f; };
  run(&est, &ms, 1.f, Vec3{0, 0, 0}, zero, 0, 0);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float dts[] = {0.f, -1.f, 0.5f, nan};
  for (float dt : dts) {
    est.predict(dt, Vec3{0.2f, 0.1f, -0.1f});
    CHECK(std::isfinite(est.pos().x) && std::isfinite(est.vel().z));
  }
  // dt 0.5 must be clamped to 0.02: |dv| <= 0.2*0.02 per call
  CHECK(std::fabs(est.vel().x) < 0.02f);
  uint32_t before = est.rejectedSamples();
  est.predict(0.001f, Vec3{nan, 0, 0});
  est.correctBaro(nan, ms + 20);
  GpsSolution g = gpsAt(est.home(), 0, 0, 0, 0); g.vel_ned[0] = nan;
  est.correctGps(g, ms + 200);
  g = gpsAt(est.home(), 0, 0, 0, 0); g.hacc_m = std::numeric_limits<float>::infinity();
  est.correctGps(g, ms + 400);
  CHECK(est.rejectedSamples() >= before + 4);
  // GPS/baro arriving with huge or zero gaps must stay finite (dt_gps clamped to [0.05, 1])
  est.correctGps(gpsAt(est.home(), 3.f, 0, 0, 0), ms + 401);
  est.correctGps(gpsAt(est.home(), 3.f, 0, 0, 0), ms + 401);
  est.correctBaro(1.f, ms + 21); est.correctBaro(1.f, ms + 21);
  est.update(ms + 401); est.update(ms);  // time going backwards
  Vec3 p = est.pos(), v = est.vel();
  CHECK(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
  CHECK(std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z));
  CHECK(std::isfinite(est.eph()) && std::isfinite(est.epv()));
  CHECK(std::fabs(p.x) < 3.f);  // one GPS step of 3 m with dt <= 1 s and w_p 1 cannot overshoot
}

TEST(baro_altitude_tracks) {
  PosEstimator est; setup(&est); uint32_t ms = 0;
  auto zero = [](float) { return 0.f; };
  run(&est, &ms, 1.f, Vec3{0, 0, 0}, zero, 0, 0);
  run(&est, &ms, 10.f, Vec3{0, 0, 0}, zero, 0, 5.f);
  CHECK_NEAR(est.altUp(), 5.0, 0.3);
  CHECK_NEAR(est.pos().z, -5.0, 0.3);  // NED: up is negative z
}

TEST(eph_grows_without_gps) {
  PosEstimator est; setup(&est); uint32_t ms = 0;
  auto zero = [](float) { return 0.f; };
  run(&est, &ms, 10.f, Vec3{0, 0, 0}, zero, 0, 0);
  CHECK(est.eph() < 1.2f);
  float e0 = est.eph();
  run(&est, &ms, 1.2f, Vec3{0, 0, 0}, zero, 0, 0, false);  // last GPS at 10.0 s, 1.0 s past the 200 ms grace
  CHECK_NEAR(est.eph() - e0, 1.0, 0.05);
}

TEST(home_xy_set_later_keeps_altitude) {
  Settings s;
  settingsDefaults(&s);
  PosEstimator est;
  est.init(s);
  est.setBaroZero(100.f);
  CHECK(!est.homeSet());
  uint32_t ms = 0;
  for (int i = 0; i < 400; i++, ms += 20) { est.predict(0.02f, {0, 0, 0}); est.correctBaro(103.f, ms); est.update(ms); }
  CHECK_NEAR(est.altUp(), 3.0, 0.2);
  CHECK(!est.xyValid());
  est.setHomeXY(kLat, kLon);
  CHECK(est.homeSet());
  CHECK_NEAR(est.altUp(), 3.0, 0.2);  // no altitude jump
  CHECK(est.home().lat0_e7 == kLat);
}
