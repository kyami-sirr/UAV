#include "fc_mission.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace qn {

static bool wpValid(const Wp& w) {
  return w.lat_e7 >= -900000000 && w.lat_e7 <= 900000000 && w.lon_e7 >= -1800000000 &&
         w.lon_e7 <= 1800000000 && std::isfinite(w.alt_m) && std::isfinite(w.param) &&
         std::isfinite(w.speed_mps) && (uint8_t)w.action <= (uint8_t)WpAction::Rth &&
         // flown-to altitude, relative to home: never into the ground, never above the legal ceiling
         ((w.action != WpAction::Waypoint && w.action != WpAction::Hold) || (w.alt_m >= 1.f && w.alt_m <= 120.f));
}

bool Mission::add(const Wp& w) {
  if (n_ >= MAX || !wpValid(w)) return false;
  wp_[n_++] = w;
  return true;
}
bool Mission::remove(int idx) {
  if (idx < 0 || idx >= n_) return false;
  for (int i = idx; i < n_ - 1; i++) wp_[i] = wp_[i + 1];
  n_--;
  return true;
}

static const int WP_BYTES = 21;
static void put32(uint8_t* p, const void* v) { memcpy(p, v, 4); }  // little endian host (ESP32, PC)

int Mission::serialize(uint8_t* b, int cap) const {
  int len = 5 + n_ * WP_BYTES + 2;
  if (cap < len) return 0;
  memcpy(b, "QNM1", 4);
  b[4] = (uint8_t)n_;
  uint8_t* p = b + 5;
  for (int i = 0; i < n_; i++, p += WP_BYTES) {
    put32(p, &wp_[i].lat_e7); put32(p + 4, &wp_[i].lon_e7); put32(p + 8, &wp_[i].alt_m);
    p[12] = (uint8_t)wp_[i].action;
    put32(p + 13, &wp_[i].param); put32(p + 17, &wp_[i].speed_mps);
  }
  uint16_t c = crc16ccitt(b, len - 2);
  b[len - 2] = c >> 8; b[len - 1] = c & 0xFF;
  return len;
}

bool Mission::deserialize(const uint8_t* b, int len) {
  if (len < 7 || memcmp(b, "QNM1", 4) != 0) return false;
  int n = b[4];
  if (n > MAX || len != 5 + n * WP_BYTES + 2) return false;
  if (crc16ccitt(b, len - 2) != (uint16_t)((b[len - 2] << 8) | b[len - 1])) return false;
  Mission t;
  const uint8_t* p = b + 5;
  for (int i = 0; i < n; i++, p += WP_BYTES) {
    Wp w;
    memcpy(&w.lat_e7, p, 4); memcpy(&w.lon_e7, p + 4, 4); memcpy(&w.alt_m, p + 8, 4);
    w.action = (WpAction)p[12];
    memcpy(&w.param, p + 13, 4); memcpy(&w.speed_mps, p + 17, 4);
    if (!t.add(w)) return false;
  }
  *this = t;
  return true;
}

void NavFsm::wpNE(const Wp& w, float* n, float* e) const { geoToNE(home_, w.lat_e7, w.lon_e7, n, e); }

bool NavFsm::start(const Mission& m, const GeoRef& home, Vec3 pos, bool pos_valid, char* why, int len) {
  const char* r = nullptr;
  if (m.count() == 0) r = "mission kosong";
  else if (!pos_valid) r = "posisi GPS belum valid";
  else {
    for (int i = 0; i < m.count() && !r; i++) {
      float n, e; geoToNE(home, m.at(i).lat_e7, m.at(i).lon_e7, &n, &e);
      if (std::sqrt(n * n + e * e) > s_->wp_max_dist) r = "WP terlalu jauh dari home";
    }
  }
  if (r) { if (why && len > 0) snprintf(why, len, "%s", r); return false; }
  m_ = m; home_ = home; paused_ = false; xy_ok_ = true;
  alt_t_ = last_alt_ = -pos.z;
  enterWp(0);
  return true;
}

void NavFsm::enterWp(int idx) {
  idx_ = idx; state_ = NavState::ToWp;
}
void NavFsm::holdAt(float n, float e, float alt) {
  tn_ = n; te_ = e; talt_ = alt;
}

void NavFsm::startRth(Vec3 pos) {
  state_ = NavState::Rth; rth_phase_ = 0; paused_ = false; xy_ok_ = true;
  holdAt(pos.x, pos.y, std::fmax(-pos.z, s_->rth_alt));
  alt_t_ = -pos.z;
}
void NavFsm::startLand(Vec3 pos) {
  state_ = NavState::Landing; paused_ = false; xy_ok_ = true;
  tn_ = pos.x; te_ = pos.y; alt_t_ = -pos.z;
}
void NavFsm::pause(Vec3 pos) {
  if (state_ == NavState::Idle || state_ == NavState::Landing || state_ == NavState::Landed || paused_) return;
  paused_ = true;
  pn_ = pos.x; pe_ = pos.y; palt_ = -pos.z;  // hold at the current position and altitude
}
bool NavFsm::resume() {
  if (!paused_) return false;
  paused_ = false; alt_t_ = last_alt_;
  return true;
}
bool NavFsm::gotoWp(int idx) {
  bool active = paused_ || state_ == NavState::ToWp || state_ == NavState::Holding || state_ == NavState::HoldForever;
  if (!active || idx < 0 || idx >= m_.count()) return false;
  paused_ = false; alt_t_ = last_alt_; enterWp(idx);
  return true;
}

NavCmd NavFsm::update(float dt, Vec3 pos, float alt_up, bool pos_valid, bool landed) {
  NavCmd c{};
  c.hold_xy = true; c.target_n = pos.x; c.target_e = pos.y; c.target_alt_up = alt_up;
  last_alt_ = alt_up;
  if (state_ == NavState::Idle || state_ == NavState::Landed) return c;

  if (!pos_valid && state_ != NavState::Landing) {  // lose position mid-mission: land blind
    state_ = NavState::Landing; paused_ = false; xy_ok_ = false;
  }
  if (!pos_valid) xy_ok_ = false;
  c.active = true;
  const Settings& s = *s_;
  float climb = s.nav_climb * dt;
  auto ramp = [&](float goal) {
    alt_t_ += constrainf(goal - alt_t_, -climb, climb);
    return alt_t_;
  };
  // Feedforward toward (tn,te); slow = scale to 0 inside 2*wp_radius.
  auto ff = [&](float tn, float te, float speed, bool slow) {
    float dn = tn - pos.x, de = te - pos.y, d = std::sqrt(dn * dn + de * de);
    dist_ = d; c.speed_limit = speed;
    if (d > 1e-3f) {
      float k = speed * (slow ? std::fmin(1.f, d / (2 * s.wp_radius)) : 1.f);
      c.ff_vn = dn / d * k; c.ff_ve = de / d * k;
    }
  };

  if (paused_) {
    c.target_n = pn_; c.target_e = pe_; c.target_alt_up = palt_;
    dist_ = std::hypot(pn_ - pos.x, pe_ - pos.y);
    return c;
  }

  switch (state_) {
    case NavState::ToWp: {
      const Wp& w = m_.at(idx_);
      float n, e; wpNE(w, &n, &e);
      bool last = idx_ == m_.count() - 1;
      bool stop = last || w.action == WpAction::Hold || w.action == WpAction::Land;
      float spd = w.speed_mps > 0 ? w.speed_mps : s.nav_speed;
      ff(n, e, spd, stop);
      // Land: cruise at the altitude already held and descend only once over the point (the leg may
      // cross obstacles); 'wp land' has no altitude of its own.
      const bool land = w.action == WpAction::Land;
      const float goal = land ? alt_t_ : w.alt_m;
      c.target_n = n; c.target_e = e; c.target_alt_up = ramp(goal);
      if (dist_ > 3.f) { c.heading_deg = wrap360(std::atan2(e - pos.y, n - pos.x) * RAD2DEG); c.heading_valid = true; }
      bool strict = w.action == WpAction::Hold;
      if (dist_ < s.wp_radius && (!strict || std::fabs(w.alt_m - alt_up) < 1.5f)) {
        holdAt(n, e, goal);
        if (w.action == WpAction::Land) { state_ = NavState::Landing; xy_ok_ = true; }
        else if (w.action == WpAction::Rth) startRth(pos);
        else if (w.action == WpAction::Hold) { state_ = NavState::Holding; hold_left_ = w.param; }
        else if (last) state_ = NavState::HoldForever;
        else enterWp(idx_ + 1);
      }
      break;
    }
    case NavState::Holding: {
      dist_ = std::hypot(tn_ - pos.x, te_ - pos.y);
      c.target_n = tn_; c.target_e = te_; c.target_alt_up = ramp(talt_);
      hold_left_ -= dt;
      if (hold_left_ <= 0) {
        hold_left_ = 0;
        if (idx_ == m_.count() - 1) state_ = NavState::HoldForever; else enterWp(idx_ + 1);
      }
      break;
    }
    case NavState::HoldForever:
      dist_ = std::hypot(tn_ - pos.x, te_ - pos.y);
      c.target_n = tn_; c.target_e = te_; c.target_alt_up = ramp(talt_);
      break;
    case NavState::Rth: {
      if (rth_phase_ == 0) {  // climb in place
        dist_ = std::hypot(tn_ - pos.x, te_ - pos.y);
        c.target_n = tn_; c.target_e = te_; c.target_alt_up = ramp(talt_);
        if (std::fabs(talt_ - alt_up) < 1.5f) rth_phase_ = 1;
      } else {
        ff(0, 0, s.nav_speed, true);
        c.target_n = 0; c.target_e = 0; c.target_alt_up = ramp(talt_);
        if (dist_ > 3.f) { c.heading_deg = wrap360(std::atan2(-pos.y, -pos.x) * RAD2DEG); c.heading_valid = true; }
        if (dist_ < s.wp_radius) {
          tn_ = 0; te_ = 0;
          if (s.rth_land) { state_ = NavState::Landing; xy_ok_ = true; } else state_ = NavState::HoldForever;
        }
      }
      break;
    }
    case NavState::Landing:
      dist_ = std::hypot(tn_ - pos.x, te_ - pos.y);
      if (landed) { state_ = NavState::Landed; c.active = false; break; }
      if (xy_ok_) { c.target_n = tn_; c.target_e = te_; }
      c.hold_xy = xy_ok_;
      c.descend = true; c.descend_rate = s.land_speed;
      alt_t_ = alt_up;
      break;
    default: break;
  }
  return c;
}

}  // namespace qn
