// Waypoint mission list and navigation state machine (INAV-style behaviour).
#pragma once
#include <cstdint>
#include "fc_math.h"
#include "fc_settings.h"

namespace qn {

enum class WpAction : uint8_t { Waypoint, Hold, Land, Rth };

struct Wp {
  int32_t lat_e7, lon_e7;
  float alt_m;      // relative to home, up
  WpAction action;
  float param;      // hold seconds
  float speed_mps;  // 0 = nav_speed
};

class Mission {
 public:
  static const int MAX = 30;
  bool add(const Wp& w);  // false when full or invalid (Waypoint/Hold alt outside 1..120 m)
  bool remove(int idx);
  void clear() { n_ = 0; }
  int count() const { return n_; }
  const Wp& at(int i) const { return wp_[i]; }
  // 'QNM1', u8 count, count*21 bytes, u16 CRC (big endian). Returns 0 if cap too small.
  int serialize(uint8_t* buf, int cap) const;
  bool deserialize(const uint8_t* buf, int len);  // all-or-nothing
 private:
  Wp wp_[MAX];
  int n_ = 0;
};

enum class NavState : uint8_t { Idle, ToWp, Holding, HoldForever, Rth, Landing, Landed };

struct NavCmd {
  bool active;
  float target_n, target_e, target_alt_up;
  float ff_vn, ff_ve, speed_limit;
  float heading_deg;
  bool heading_valid;
  bool descend;
  float descend_rate;
  bool hold_xy;  // false: position invalid, hold attitude level and only descend
};

class NavFsm {
 public:
  void init(const Settings* s) { s_ = s; }
  bool start(const Mission& m, const GeoRef& home, Vec3 pos, bool pos_valid, char* why, int len);
  void startRth(Vec3 pos);
  void startLand(Vec3 pos);
  void pause(Vec3 pos);
  bool resume();
  bool gotoWp(int idx);
  void abort() { state_ = NavState::Idle; paused_ = false; }
  NavCmd update(float dt, Vec3 pos, float alt_up, bool pos_valid, bool landed);
  NavState state() const { return state_; }
  int wpIndex() const { return idx_; }
  float distToWp() const { return dist_; }
  float holdRemaining() const { return hold_left_; }
  bool paused() const { return paused_; }

 private:
  void enterWp(int idx);
  void holdAt(float n, float e, float alt);
  void wpNE(const Wp& w, float* n, float* e) const;
  const Settings* s_ = nullptr;
  Mission m_;
  GeoRef home_{};
  NavState state_ = NavState::Idle;
  bool paused_ = false, xy_ok_ = true;
  int idx_ = 0, rth_phase_ = 0;
  float dist_ = 0, hold_left_ = 0;
  float tn_ = 0, te_ = 0, talt_ = 0;  // fixed hold / land / rth target
  float pn_ = 0, pe_ = 0, palt_ = 0;  // pause point, used only while paused
  float alt_t_ = 0;                   // ramped altitude target
  float last_alt_ = 0;
};

}  // namespace qn
