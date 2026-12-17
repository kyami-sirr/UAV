#include "fc_math.h"

namespace qn {

static constexpr double M_PER_E7 = 0.0111319;  // metres per 1e-7 degree

Quat Quat::fromEuler(float roll, float pitch, float yaw) {
  float cr = std::cos(roll * 0.5f), sr = std::sin(roll * 0.5f);
  float cp = std::cos(pitch * 0.5f), sp = std::sin(pitch * 0.5f);
  float cy = std::cos(yaw * 0.5f), sy = std::sin(yaw * 0.5f);
  return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
          cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
}

void Quat::toEuler(float* r, float* p, float* yw) const {
  *r = std::atan2(2.f * (w * x + y * z), 1.f - 2.f * (x * x + y * y));
  *p = std::asin(constrainf(2.f * (w * y - z * x), -1.f, 1.f));
  *yw = std::atan2(2.f * (w * z + x * y), 1.f - 2.f * (y * y + z * z));
}

Vec3 Quat::rotate(const Vec3& v) const {
  // v' = v + 2w(u x v) + 2u x (u x v), u = (x,y,z)
  Vec3 u{x, y, z};
  Vec3 t = u.cross(v) * 2.f;
  return v + t * w + u.cross(t);
}

Vec3 Quat::rotateInv(const Vec3& v) const { return Quat{w, -x, -y, -z}.rotate(v); }

void Quat::normalize() {
  float n = std::sqrt(w * w + x * x + y * y + z * z);
  if (n < 1e-12f) { *this = identity(); return; }
  float k = 1.f / n;
  w *= k; x *= k; y *= k; z *= k;
}

Quat Quat::operator*(const Quat& o) const {
  return {w * o.w - x * o.x - y * o.y - z * o.z, w * o.x + x * o.w + y * o.z - z * o.y,
          w * o.y - x * o.z + y * o.w + z * o.x, w * o.z + x * o.y - y * o.x + z * o.w};
}

float wrap180(float d) {
  d = std::fmod(d + 180.f, 360.f);
  if (d < 0) d += 360.f;
  return d - 180.f;
}
float wrap360(float d) {
  d = std::fmod(d, 360.f);
  return d < 0 ? d + 360.f : d;
}
float wrapPi(float r) {
  const float pi = 3.14159265358979f;
  r = std::fmod(r + pi, 2.f * pi);
  if (r < 0) r += 2.f * pi;
  return r - pi;
}

void geoSet(GeoRef* g, int32_t lat_e7, int32_t lon_e7) {
  g->lat0_e7 = lat_e7;
  g->lon0_e7 = lon_e7;
  g->cos_lat0 = std::cos(lat_e7 * 1e-7 * (3.14159265358979323846 / 180.0));
}

void geoToNE(const GeoRef& g, int32_t lat_e7, int32_t lon_e7, float* n_m, float* e_m) {
  *n_m = (float)((double)(lat_e7 - g.lat0_e7) * M_PER_E7);
  *e_m = (float)((double)(lon_e7 - g.lon0_e7) * M_PER_E7 * g.cos_lat0);
}

void geoFromNE(const GeoRef& g, float n, float e, int32_t* lat_e7, int32_t* lon_e7) {
  *lat_e7 = g.lat0_e7 + (int32_t)std::llround((double)n / M_PER_E7);
  *lon_e7 = g.lon0_e7 + (int32_t)std::llround((double)e / (M_PER_E7 * g.cos_lat0));
}

}  // namespace qn
