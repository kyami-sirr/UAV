#include "check.h"
#include "sb_math.h"
using namespace sb;

TEST(quat_euler_roundtrip) {
  for (float r : {-60.f, -10.f, 0.f, 25.f})
    for (float p : {-40.f, 0.f, 30.f})
      for (float y : {0.f, 90.f, 179.f, -135.f}) {
        Quat q = Quat::fromEuler(r * DEG2RAD, p * DEG2RAD, y * DEG2RAD);
        float rr, pp, yy;
        q.toEuler(&rr, &pp, &yy);
        CHECK_NEAR(rr, r * DEG2RAD, 1e-4);
        CHECK_NEAR(pp, p * DEG2RAD, 1e-4);
        CHECK_NEAR(yy, y * DEG2RAD, 1e-4);
      }
}

TEST(quat_rotate_frd) {
  Vec3 e = Quat::fromEuler(0, 0, 90 * DEG2RAD).rotate({1, 0, 0});
  CHECK_NEAR(e.x, 0, 1e-5);
  CHECK_NEAR(e.y, 1, 1e-5);
  CHECK_NEAR(e.z, 0, 1e-5);
  Vec3 b = Quat::fromEuler(30 * DEG2RAD, 0, 0).rotateInv({0, 0, 1});
  CHECK(b.y > 0);
  CHECK_NEAR(b.norm(), 1, 1e-5);
}

TEST(wrap_angles) {
  CHECK_NEAR(wrap180(190), -170, 1e-4);
  CHECK_NEAR(wrap180(-190), 170, 1e-4);
  CHECK_NEAR(wrap360(-10), 350, 1e-4);
  CHECK_NEAR(wrapPi(3.5f), 3.5f - 2 * 3.14159265f, 1e-5);
}
