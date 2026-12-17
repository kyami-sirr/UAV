#include <cmath>
#include "check.h"
#include "fc_rigsim.h"
using namespace qn;

static Settings defs() { Settings s; settingsDefaults(&s); return s; }
static GeoRef home() { GeoRef g; geoSet(&g, -70000000, 1100000000); return g; }

TEST(ground_stays_put_below_weight) {
  RigSim r; r.init(defs()); r.reset(home());
  float m[4] = {1400, 1400, 1400, 1400};
  for (int i = 0; i < 5000; i++) r.step(0.001f, m, Quat::identity());
  CHECK(r.onGround());
  CHECK_NEAR(r.pos().norm(), 0, 1e-4);
}

TEST(hover_near_measured_point) {
  RigSim r; r.init(defs()); r.reset(home());
  float m[4] = {1543, 1543, 1543, 1543};
  for (int i = 0; i < 2000; i++) r.step(0.001f, m, Quat::identity());
  CHECK(std::fabs(r.vel().z) < 0.3f);
}

// Per-motor command giving total vertical force = k * weight at tilt angle.
static float cmdFor(float total_n) {
  float g_each = total_n / 4.f / 9.80665e-3f;  // grams
  float u = (-169.8f + std::sqrt(169.8f * 169.8f + 4 * 475.5f * g_each)) / (2 * 475.5f);
  return 1000.f + 1000.f * u;
}

TEST(tilt_accelerates_horizontally) {
  RigSim r; r.init(defs()); r.reset(home());
  float tilt = 10 * DEG2RAD;
  float c = cmdFor(1.02f * f450::MASS * GRAVITY / std::cos(tilt));
  float m[4] = {c, c, c, c};
  Quat q = Quat::fromEuler(0, -tilt, 0);
  // 0.45 s: motors spun up and lifted off, still slow so drag is negligible
  for (int i = 0; i < 450; i++) r.step(0.001f, m, q);
  CHECK(!r.onGround());
  CHECK_NEAR(r.accKinematic().x, GRAVITY * std::tan(tilt), 0.2);
}

TEST(gps_has_latency_and_rate) {
  RigSim r; r.init(defs()); r.reset(home());
  float tilt = 15 * DEG2RAD;
  float c = cmdFor(1.02f * f450::MASS * GRAVITY / std::cos(tilt));
  float m[4] = {c, c, c, c};
  Quat q = Quat::fromEuler(0, -tilt, 0);
  int fixes = 0; double lag_sum = 0, v_sum = 0;
  for (uint32_t ms = 0; ms < 5000; ms++) {
    r.step(0.001f, m, q);
    if (r.gpsReady(ms)) {
      fixes++;
      if (ms > 1000) {
        float n, e; GpsSolution g = r.gps();
        geoToNE(home(), g.lat_e7, g.lon_e7, &n, &e);
        lag_sum += r.pos().x - n; v_sum += r.vel().x;
        CHECK(g.num_sv == 12 && g.fix_type == 3 && g.valid_fix);
      }
    }
  }
  CHECK(fixes >= 24 && fixes <= 26);
  CHECK_NEAR(lag_sum / v_sum, 0.1, 0.04);
}

TEST(nonfinite_inputs_are_safe) {
  RigSim r; r.init(defs()); r.reset(home());
  float m[4] = {NAN, 1500, INFINITY, 1500};
  r.step(NAN, m, Quat::identity());
  r.step(0.001f, m, Quat::identity());
  CHECK(std::isfinite(r.pos().x + r.vel().z + r.accKinematic().z));
}
