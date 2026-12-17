#include <cmath>
#include "check.h"
#include "fc_pid.h"
using namespace qn;

TEST(d_on_measurement_no_kick) {
  AxisRatePid pid;
  pid.init(3.8f, 0, 0.5f, 80, 1000, 100, 400);
  for (int k = 0; k < 200; k++) pid.update(0, 20, 0.001f, false, true);
  pid.update(100, 20, 0.001f, false, true);
  CHECK_NEAR(pid.d_term, 0.f, 0.01f);
}

TEST(iterm_frozen_when_saturated) {
  AxisRatePid a, b;
  a.init(0, 0.2f, 0, 0, 1000, 100, 400);
  b.init(0, 0.2f, 0, 0, 1000, 100, 400);
  for (int k = 0; k < 1000; k++) { a.update(10, 0, 0.001f, true, true); b.update(10, 0, 0.001f, false, true); }
  CHECK_NEAR(a.i_term, 0.f, 1e-6);
  CHECK_NEAR(b.i_term, 2.f, 0.01);
  for (int k = 0; k < 500; k++) b.update(-10, 0, 0.001f, true, true);  // saturated, opposite sign unwinds
  CHECK(b.i_term < 1.5f && b.i_term > 0.f);
}

TEST(output_clamped) {
  AxisRatePid pid;
  pid.init(3.8f, 0.2f, 0, 0, 1000, 100, 400);
  CHECK_NEAR(pid.update(500, 0, 0.001f, false, true), 400.f, 1e-4);
  CHECK_NEAR(pid.update(-500, 0, 0.001f, false, true), -400.f, 1e-4);
}

TEST(pid_survives_dt_extremes) {
  AxisRatePid pid;
  NavPid nav;
  pid.init(3.8f, 0.2f, 0.5f, 80, 1000, 100, 400);
  nav.init(1, 0.1f, 0.5f, 5, 50, 20);
  const float dts[] = {0.f, 1e-6f, 0.5f, -1.f, NAN, INFINITY};
  for (int r = 0; r < 20; r++)
    for (float dt : dts) {
      float g = 30.f * (r & 1);
      float y = pid.update(100, g, dt, false, true);
      CHECK(std::isfinite(y) && std::fabs(y) <= 400.f);
      float n = nav.update(10, g, dt, false);
      CHECK(std::isfinite(n) && std::fabs(n) <= 50.f);
    }
  CHECK(std::isfinite(pid.update(NAN, 0, 0.001f, false, true)));
  CHECK(std::isfinite(pid.update(10, 0, 0.001f, false, true)));
}

TEST(angle_to_rate) {
  CHECK_NEAR(angleToRate(10, 0, 4.2f, 200), 42.f, 1e-4);
  CHECK_NEAR(angleToRate(100, 0, 4.2f, 200), 200.f, 1e-4);
  CHECK_NEAR(angleToRate(-100, 0, 4.2f, 200), -200.f, 1e-4);
}

TEST(navpid_d_on_measurement) {
  NavPid nav;
  nav.init(1, 0, 2, 0, 100, 10);
  nav.reset(0);
  nav.update(0, 0, 0.02f, false);
  nav.update(50, 0, 0.02f, false);  // setpoint step: no D kick
  CHECK_NEAR(nav.d_term, 0.f, 1e-6);
  nav.update(50, 0.2f, 0.02f, false);  // measurement rises 10/s -> D = -2*10
  CHECK_NEAR(nav.d_term, -20.f, 1e-3);
}
