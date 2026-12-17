#include <cmath>
#include <cstring>
#include "check.h"
#include "fc_mission.h"
using namespace qn;

static Settings defs() { Settings s; settingsDefaults(&s); return s; }
static GeoRef home() { GeoRef g; geoSet(&g, 100000000, 200000000); return g; }
static Wp mk(const GeoRef& g, float n, float e, float alt, WpAction a = WpAction::Waypoint, float p = 0) {
  Wp w{}; geoFromNE(g, n, e, &w.lat_e7, &w.lon_e7); w.alt_m = alt; w.action = a; w.param = p; return w;
}

TEST(serialize_roundtrip) {
  GeoRef g = home(); Mission m;
  CHECK(m.add(mk(g, 10, 0, 5))); CHECK(m.add(mk(g, 20, 5, 8, WpAction::Hold, 7)));
  Wp l = mk(g, 0, 9, 3, WpAction::Land); l.speed_mps = 1.5f; CHECK(m.add(l));
  uint8_t buf[700]; int n = m.serialize(buf, sizeof buf); CHECK(n > 0);
  CHECK(m.serialize(buf, n - 1) == 0);
  Mission r; CHECK(r.deserialize(buf, n)); CHECK(r.count() == 3);
  CHECK(r.at(1).action == WpAction::Hold); CHECK_NEAR(r.at(1).param, 7, 1e-6);
  CHECK(r.at(2).lat_e7 == l.lat_e7); CHECK_NEAR(r.at(2).speed_mps, 1.5, 1e-6);
  buf[8] ^= 1; Mission q; q.add(mk(g, 1, 1, 1));
  CHECK(!q.deserialize(buf, n)); CHECK(q.count() == 1);  // bad CRC leaves it untouched
  CHECK(!q.deserialize(buf, 3));
}
TEST(mission_add_validation) {
  GeoRef g = home(); Mission m;
  Wp bad = mk(g, 1, 1, 1); bad.lat_e7 = 950000000; CHECK(!m.add(bad));
  bad = mk(g, 1, 1, 1); bad.alt_m = NAN; CHECK(!m.add(bad));
  // Waypoint/Hold altitude 1..120 m relative to home; Land ignores alt
  CHECK(!m.add(mk(g, 1, 1, 0.9f))); CHECK(!m.add(mk(g, 1, 1, 120.5f))); CHECK(!m.add(mk(g, 1, 1, -5, WpAction::Hold, 3)));
  CHECK(m.add(mk(g, 1, 1, 120))); CHECK(m.add(mk(g, 1, 1, 1, WpAction::Hold, 3))); CHECK(m.add(mk(g, 1, 1, 0, WpAction::Land)));
  m.clear();
  for (int i = 0; i < Mission::MAX; i++) CHECK(m.add(mk(g, i, 0, 1)));
  CHECK(!m.add(mk(g, 1, 1, 1)));
  CHECK(m.remove(0)); CHECK(m.count() == Mission::MAX - 1); CHECK(!m.remove(99));
}
TEST(mission_rejects_bad_missions) {
  Settings s = defs(); GeoRef g = home(); NavFsm f; f.init(&s); char why[64];
  Mission m; why[0] = 0;
  CHECK(!f.start(m, g, {0, 0, 0}, true, why, sizeof why)); CHECK(why[0]);
  m.add(mk(g, 600, 0, 5)); why[0] = 0;
  CHECK(!f.start(m, g, {0, 0, 0}, true, why, sizeof why)); CHECK(why[0]);
  Mission ok; ok.add(mk(g, 10, 0, 5)); why[0] = 0;
  CHECK(!f.start(ok, g, {0, 0, 0}, false, why, sizeof why)); CHECK(why[0]);
  CHECK(f.state() == NavState::Idle);
  CHECK(f.start(ok, g, {0, 0, 0}, true, why, sizeof why)); CHECK(f.state() == NavState::ToWp);
}
// Moves pos straight toward the commanded target at 3 m/s.
static void fly(NavFsm& f, Vec3& pos, float& alt, NavCmd* c, bool landed = false) {
  *c = f.update(0.02f, pos, alt, true, landed);
  float dn = c->target_n - pos.x, de = c->target_e - pos.y, d = std::sqrt(dn * dn + de * de);
  float st = std::fmin(d, 3 * 0.02f);
  if (d > 1e-4f) { pos.x += dn / d * st; pos.y += de / d * st; }
  alt = c->target_alt_up;
}
TEST(fly_through_then_hold_forever) {
  Settings s = defs(); GeoRef g = home(); NavFsm f; f.init(&s); Mission m;
  m.add(mk(g, 20, 0, 5)); m.add(mk(g, 20, 20, 5));
  Vec3 pos{0, 0, 0}; float alt = 5; char why[64];
  CHECK(f.start(m, g, pos, true, why, sizeof why));
  NavCmd c{}; bool saw1 = false;
  for (int i = 0; i < 5000 && f.state() != NavState::HoldForever; i++) {
    fly(f, pos, alt, &c);
    if (f.state() == NavState::ToWp && f.wpIndex() == 1) saw1 = true;
  }
  CHECK(saw1); CHECK(f.state() == NavState::HoldForever);
  fly(f, pos, alt, &c);
  CHECK_NEAR(c.target_n, 20, 0.05); CHECK_NEAR(c.target_e, 20, 0.05); CHECK_NEAR(c.ff_vn, 0, 1e-6);
}
TEST(hold_time_counts_down) {
  Settings s = defs(); GeoRef g = home(); NavFsm f; f.init(&s); Mission m;
  m.add(mk(g, 0, 0, 1, WpAction::Hold, 10)); m.add(mk(g, 30, 0, 1));
  Vec3 pos{0, 0, 0}; char why[64];
  CHECK(f.start(m, g, pos, true, why, sizeof why));
  int n = 0; NavCmd c;
  for (int i = 0; i < 1000 && f.wpIndex() == 0; i++) { c = f.update(0.02f, pos, 0, true, false); if (f.state() == NavState::Holding) n++; }
  CHECK_NEAR(n * 0.02f, 10, 0.05); CHECK(f.wpIndex() == 1); CHECK(f.state() == NavState::ToWp);
}
TEST(rth_climbs_first) {
  Settings s = defs(); NavFsm f; f.init(&s);
  Vec3 pos{30, 40, -3};
  f.startRth(pos); CHECK(f.state() == NavState::Rth);
  NavCmd c = f.update(0.02f, pos, 3, true, false);
  CHECK_NEAR(c.target_n, 30, 1e-4); CHECK_NEAR(c.target_e, 40, 1e-4);
  CHECK(c.target_alt_up > 3 && c.target_alt_up <= s.rth_alt); CHECK_NEAR(c.ff_vn, 0, 1e-6);
  float alt = 3;
  for (int i = 0; i < 1000; i++) { c = f.update(0.02f, pos, alt, true, false); alt = c.target_alt_up; }
  CHECK_NEAR(c.target_alt_up, s.rth_alt, 1e-4);
  // now flying home
  CHECK(c.ff_vn < 0 && c.ff_ve < 0);
}
TEST(rth_no_land_holds_at_home) {
  Settings s = defs(); s.rth_land = 0; NavFsm f; f.init(&s);
  Vec3 pos{1, 0, -20}; f.startRth(pos);
  for (int i = 0; i < 2000 && f.state() == NavState::Rth; i++) f.update(0.02f, pos, 20, true, false);
  CHECK(f.state() == NavState::HoldForever);
}
TEST(land_reaches_landed) {
  Settings s = defs(); NavFsm f; f.init(&s);
  Vec3 pos{5, 6, -4}; f.startLand(pos);
  NavCmd c = f.update(0.02f, pos, 4, true, false);
  CHECK(f.state() == NavState::Landing); CHECK(c.descend); CHECK_NEAR(c.descend_rate, s.land_speed, 1e-6);
  CHECK(c.hold_xy); CHECK_NEAR(c.target_n, 5, 1e-6);
  c = f.update(0.02f, pos, 0, true, true);
  CHECK(f.state() == NavState::Landed); CHECK(!c.active);
}
TEST(pos_invalid_switches_to_land) {
  Settings s = defs(); GeoRef g = home(); NavFsm f; f.init(&s); Mission m; m.add(mk(g, 50, 0, 5));
  Vec3 pos{0, 0, 0}; char why[64]; f.start(m, g, pos, true, why, sizeof why);
  NavCmd c = f.update(0.02f, pos, 5, false, false);
  CHECK(f.state() == NavState::Landing); CHECK(c.descend); CHECK(!c.hold_xy);
  c = f.update(0.02f, pos, 5, true, false);  // stays landing even if position returns
  CHECK(f.state() == NavState::Landing); CHECK(!c.hold_xy);
}
TEST(pause_resume_goto) {
  Settings s = defs(); GeoRef g = home(); NavFsm f; f.init(&s); Mission m;
  m.add(mk(g, 50, 0, 5)); m.add(mk(g, 50, 50, 5));
  Vec3 pos{10, 2, 0}; char why[64]; f.start(m, g, pos, true, why, sizeof why);
  CHECK(!f.resume());
  f.pause(pos); NavCmd c = f.update(0.02f, pos, 5, true, false);
  CHECK_NEAR(c.target_n, 10, 1e-6); CHECK_NEAR(c.ff_vn, 0, 1e-6); CHECK(f.state() == NavState::ToWp);
  CHECK(f.resume()); c = f.update(0.02f, pos, 5, true, false); CHECK(c.target_n > 49);
  CHECK(f.gotoWp(1)); CHECK(f.wpIndex() == 1); CHECK(!f.gotoWp(2));
  f.abort(); CHECK(!f.gotoWp(0));
}

TEST(pause_keeps_rth_and_hold_targets) {
  Settings s = defs(); s.rth_alt = 30; NavFsm f; f.init(&s);
  Vec3 pos{3, 4, -3}; f.startRth(pos);
  f.update(0.02f, pos, 3, true, false);
  pos.z = -10; f.pause(pos);
  NavCmd c = f.update(0.02f, pos, 10, true, false);
  CHECK_NEAR(c.target_alt_up, 10, 1e-6);
  CHECK(f.resume());
  float alt = 10;
  for (int i = 0; i < 300; i++) { c = f.update(0.02f, pos, alt, true, false); alt = c.target_alt_up; }
  CHECK(alt > 10.5f); CHECK_NEAR(c.target_n, 3, 1e-4); CHECK_NEAR(c.ff_vn, 0, 1e-6);  // still climbing in place
  // Holding keeps the WP point across pause
  GeoRef g = home(); NavFsm h; h.init(&s); Mission m; m.add(mk(g, 0, 0, 1, WpAction::Hold, 10)); m.add(mk(g, 30, 0, 1));
  Vec3 p0{0, 0, 0}; char why[64]; h.start(m, g, p0, true, why, sizeof why);
  h.update(0.02f, p0, 0, true, false); CHECK(h.state() == NavState::Holding);
  Vec3 p1{1.5f, 0, 0}; h.pause(p1);
  c = h.update(0.02f, p1, 0, true, false); CHECK_NEAR(c.target_n, 1.5, 1e-6);
  CHECK(h.resume()); c = h.update(0.02f, p1, 0, true, false); CHECK_NEAR(c.target_n, 0, 1e-3);
}
TEST(pos_loss_in_rth_and_holding) {
  Settings s = defs(); GeoRef g = home(); NavFsm f; f.init(&s); Vec3 pos{3, 0, -5};
  f.startRth(pos); NavCmd c = f.update(0.02f, pos, 5, false, false);
  CHECK(f.state() == NavState::Landing); CHECK(!c.hold_xy); CHECK(c.descend);
  NavFsm h; h.init(&s); Mission m; m.add(mk(g, 0, 0, 1, WpAction::Hold, 10)); m.add(mk(g, 30, 0, 1));
  Vec3 p0{0, 0, 0}; char why[64]; h.start(m, g, p0, true, why, sizeof why);
  h.update(0.02f, p0, 0, true, false); CHECK(h.state() == NavState::Holding);
  c = h.update(0.02f, p0, 0, false, false); CHECK(h.state() == NavState::Landing); CHECK(!c.hold_xy);
}
TEST(rth_above_rth_alt_keeps_alt) {
  Settings s = defs(); NavFsm f; f.init(&s); Vec3 pos{3, 0, -25};
  f.startRth(pos); NavCmd c = f.update(0.02f, pos, 25, true, false);
  CHECK_NEAR(c.target_alt_up, 25, 1e-4);
}
TEST(deserialize_rejects_bad_lengths) {
  GeoRef g = home(); Mission m; m.add(mk(g, 1, 1, 1));
  uint8_t b[700]; int n = m.serialize(b, sizeof b);
  Mission r; CHECK(!r.deserialize(b, n + 1)); CHECK(!r.deserialize(b, n - 1));
  uint8_t big[700]; memset(big, 0, sizeof big); memcpy(big, "QNM1", 4); big[4] = 31;
  uint16_t c = crc16ccitt(big, 5 + 31 * 21); big[5 + 31 * 21] = c >> 8; big[5 + 31 * 21 + 1] = c & 0xFF;
  CHECK(!r.deserialize(big, 5 + 31 * 21 + 2)); CHECK(r.count() == 0);
}

TEST(land_wp_cruises_at_altitude_then_descends) {
  Settings s = defs(); GeoRef g = home(); NavFsm f; f.init(&s); Mission m;
  m.add(mk(g, 0, 0, 6)); m.add(mk(g, 30, 0, 0, WpAction::Land));  // 'wp land' stores alt 0
  Vec3 pos{0, 0, -6}; float alt = 6; char why[64];
  CHECK(f.start(m, g, pos, true, why, sizeof why));
  NavCmd c{}; float lowest_far = 99;
  for (int i = 0; i < 20000 && f.state() != NavState::Landing; i++) {
    fly(f, pos, alt, &c);
    if (f.wpIndex() == 1 && f.state() == NavState::ToWp && std::hypot(30 - pos.x, pos.y) > s.wp_radius)
      lowest_far = std::fmin(lowest_far, c.target_alt_up);
  }
  CHECK(f.state() == NavState::Landing);  // arrives without first having to reach alt 0
  CHECK(lowest_far > 5.5f);               // no descent on the way: the leg may cross obstacles
}
