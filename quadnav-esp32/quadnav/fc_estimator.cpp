#include "fc_estimator.h"
#include <cmath>

namespace qn {

namespace {
constexpr uint32_t kTimeoutMs = 1500;       // INAV_GPS_TIMEOUT_MS
constexpr uint32_t kEpeGraceMs = 200;       // EPE starts degrading after this without a correction
constexpr float kEpeGrowth = 1.0f;          // m/s (INAV 100 cm/s)
constexpr float kEpeMax = 1000.f;
constexpr float kCorrLimit = 40.f;          // m/s * sensor dt (INAV_EST_CORR_LIMIT_VALUE)
constexpr float kBiasLimit = 0.25f * GRAVITY;
constexpr float kBaroEpv = 1.0f;            // inav_baro_epv 100 cm

bool finite3(Vec3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
// Signed elapsed time so a clock going backwards reads as <= 0, not ~49 days.
float elapsedS(uint32_t now, uint32_t then) { return (int32_t)(now - then) * 1e-3f; }
// w*dt is capped at 1 so a large weight with a long sensor gap cannot overshoot past the measurement.
float gain(float w, float dt) { return std::fmin(w * dt, 1.f); }
float limitCorr(float c, float dt) { return constrainf(c, -kCorrLimit * dt, kCorrLimit * dt); }
}  // namespace

void PosEstimator::init(const Settings& s) {
  *this = PosEstimator();
  w_xy_p_ = s.w_xy_gps_p; w_xy_v_ = s.w_xy_gps_v; w_z_p_ = s.w_z_baro_p; w_bias_ = s.w_acc_bias;
  min_sats_ = s.gps_min_sats; max_eph_ = s.max_eph;
}

void PosEstimator::setHome(int32_t lat_e7, int32_t lon_e7, float baro_alt_m) {
  if (!std::isfinite(baro_alt_m)) { rejected_++; return; }
  setBaroZero(baro_alt_m);
  setHomeXY(lat_e7, lon_e7);
}

void PosEstimator::setBaroZero(float baro_alt_m) {
  if (!std::isfinite(baro_alt_m)) { rejected_++; return; }
  baro_prev_z_ += baro_alt_m - baro_zero_;  // keep the baro-rate history in the new zero frame
  baro_zero_ = baro_alt_m;
  pos_.z = 0;
}

void PosEstimator::setHomeXY(int32_t lat_e7, int32_t lon_e7) {
  geoSet(&home_, lat_e7, lon_e7);
  pos_.x = pos_.y = 0;
  home_set_ = true;
}

void PosEstimator::predict(float dt, Vec3 acc) {
  if (!std::isfinite(dt) || !finite3(acc)) { rejected_++; return; }
  dt = constrainf(dt, 0.0002f, 0.02f);
  const Vec3 a = acc - bias_;
  pos_ = pos_ + vel_ * dt + a * (0.5f * dt * dt);
  vel_ = vel_ + a * dt;
}

void PosEstimator::correctGps(const GpsSolution& g, uint32_t now_ms) {
  if (!std::isfinite(g.vel_ned[0]) || !std::isfinite(g.vel_ned[1]) || !std::isfinite(g.hacc_m)) {
    rejected_++;
    return;
  }
  if (!home_set_ || !g.valid_fix || g.num_sv < min_sats_ || g.hacc_m > max_eph_) return;
  float n, e;
  geoToNE(home_, g.lat_e7, g.lon_e7, &n, &e);
  const bool fresh = gps_seen_ && elapsedS(now_ms, gps_ms_) < kTimeoutMs * 1e-3f;
  gps_seen_ = true;
  const float dt = constrainf(elapsedS(now_ms, gps_ms_), 0.05f, 1.f);
  gps_ms_ = now_ms;
  if (!fresh) {  // first fix or after timeout: snap to GPS (INAV 693-699)
    pos_.x = n; pos_.y = e; vel_.x = g.vel_ned[0]; vel_.y = g.vel_ned[1];
    eph_ = g.hacc_m;
    return;
  }
  const float rp[2] = {n - pos_.x, e - pos_.y};
  const float rv[2] = {g.vel_ned[0] - vel_.x, g.vel_ned[1] - vel_.y};
  float* p[2] = {&pos_.x, &pos_.y};
  float* v[2] = {&vel_.x, &vel_.y};
  float* b[2] = {&bias_.x, &bias_.y};
  for (int i = 0; i < 2; i++) {
    *p[i] += limitCorr(rp[i] * gain(w_xy_p_, dt), dt);
    *v[i] += limitCorr(rv[i] * gain(w_xy_v_, dt), dt);
    // INAV adds its bias to acc; ours is subtracted, hence the minus.
    *b[i] -= w_bias_ * dt * (rp[i] * w_xy_p_ * w_xy_p_ + rv[i] * w_xy_v_ * w_xy_v_);
    *b[i] = constrainf(*b[i], -kBiasLimit, kBiasLimit);
  }
  const float target = std::fmax(g.hacc_m, std::hypot(rp[0], rp[1]));
  eph_ += (target - eph_) * gain(w_xy_p_, dt);
}

void PosEstimator::correctBaro(float baro_alt_m, uint32_t now_ms) {
  if (!std::isfinite(baro_alt_m)) { rejected_++; return; }
  const float z_meas = -(baro_alt_m - baro_zero_);  // NED down
  const bool fresh = baro_seen_ && elapsedS(now_ms, baro_ms_) < kTimeoutMs * 1e-3f;
  baro_seen_ = true;
  const float dt = constrainf(elapsedS(now_ms, baro_ms_), 0.005f, 1.f);
  baro_ms_ = now_ms;
  if (!fresh) { pos_.z = baro_prev_z_ = z_meas; vel_.z = 0; epv_ = kBaroEpv; return; }
  const float r = z_meas - pos_.z;
  // INAV 9 (pos_estimator.c:322, 629-640): velocity residual against the differenced baro rate.
  // No separate w_z_baro_v setting: INAV defaults it equal to w_z_baro_p, so that weight is reused.
  const float rv = (z_meas - baro_prev_z_) / dt - vel_.z;
  baro_prev_z_ = z_meas;
  pos_.z += limitCorr(r * gain(w_z_p_, dt), dt);
  vel_.z += limitCorr(rv * gain(w_z_p_, dt), dt);
  bias_.z -= w_bias_ * dt * (r + rv) * w_z_p_ * w_z_p_;
  bias_.z = constrainf(bias_.z, -kBiasLimit, kBiasLimit);
  epv_ += (std::fmax(kBaroEpv, std::fabs(r)) - epv_) * gain(w_z_p_, dt);
}

void PosEstimator::update(uint32_t now_ms) {
  const float dt = upd_seen_ ? constrainf(elapsedS(now_ms, upd_ms_), 0.f, 1.f) : 0.f;
  upd_seen_ = true;
  upd_ms_ = now_ms;
  const float since_gps = elapsedS(now_ms, gps_ms_), since_baro = elapsedS(now_ms, baro_ms_);
  xy_valid_ = home_set_ && gps_seen_ && since_gps < kTimeoutMs * 1e-3f;
  z_valid_ = baro_seen_ && since_baro < kTimeoutMs * 1e-3f;
  if (!gps_seen_ || since_gps > kEpeGraceMs * 1e-3f) eph_ = std::fmin(eph_ + kEpeGrowth * dt, kEpeMax);
  if (!baro_seen_ || since_baro > kEpeGraceMs * 1e-3f) epv_ = std::fmin(epv_ + kEpeGrowth * dt, kEpeMax);
}

}  // namespace qn
