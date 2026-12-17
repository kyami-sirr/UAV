// INAV-style NED position/velocity estimator (navigation_pos_estimator.c structure):
// accelerometer prediction + per-sample residual*weight*dt corrections from GPS (XY) and baro (Z).
#pragma once
#include <cstdint>
#include "fc_math.h"
#include "fc_settings.h"
#include "fc_ubx.h"

namespace qn {

class PosEstimator {
 public:
  void init(const Settings& s);
  void setHome(int32_t lat_e7, int32_t lon_e7, float baro_alt_m);
  void setBaroZero(float baro_alt_m);              // altitude zero only; home stays unset
  void setHomeXY(int32_t lat_e7, int32_t lon_e7);  // NE home only; altitude untouched
  // acc_ned_mps2: earth-frame kinematic acceleration with gravity already removed (~0 at rest), from Ahrs::accEarthNed.
  void predict(float dt, Vec3 acc_ned_mps2);
  void correctGps(const GpsSolution& g, uint32_t now_ms);
  void correctBaro(float baro_alt_m, uint32_t now_ms);
  void update(uint32_t now_ms);

  Vec3 pos() const { return pos_; }
  Vec3 vel() const { return vel_; }
  Vec3 accBias() const { return bias_; }
  float altUp() const { return -pos_.z; }
  bool xyValid() const { return xy_valid_; }
  bool zValid() const { return z_valid_; }
  float eph() const { return eph_; }
  float epv() const { return epv_; }
  const GeoRef& home() const { return home_; }
  bool homeSet() const { return home_set_; }
  uint32_t rejectedSamples() const { return rejected_; }

 private:
  float w_xy_p_ = 1, w_xy_v_ = 2, w_z_p_ = 0.35f, w_bias_ = 0.01f, min_sats_ = 6, max_eph_ = 3;
  Vec3 pos_{0, 0, 0}, vel_{0, 0, 0}, bias_{0, 0, 0};
  float eph_ = 100, epv_ = 100, baro_zero_ = 0, baro_prev_z_ = 0;
  GeoRef home_{0, 0, 1.0};
  bool home_set_ = false, gps_seen_ = false, baro_seen_ = false, xy_valid_ = false, z_valid_ = false;
  bool upd_seen_ = false;
  uint32_t gps_ms_ = 0, baro_ms_ = 0, upd_ms_ = 0;
  uint32_t rejected_ = 0;
};

}  // namespace qn
