// Vectors, quaternions, angle helpers and local-tangent geo conversion.
// Body frame FRD, earth frame NED.
#pragma once
#include <cmath>
#include <cstdint>

namespace qn {

constexpr float DEG2RAD = 0.017453292519943295f;
constexpr float RAD2DEG = 57.29577951308232f;
constexpr float GRAVITY = 9.80665f;

struct Vec3 {
  float x, y, z;
  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
  float dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 cross(const Vec3& o) const {
    return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
  }
  float norm() const { return std::sqrt(dot(*this)); }
  Vec3 normalized() const {
    float n = norm();
    return n > 1e-12f ? *this * (1.f / n) : Vec3{0, 0, 0};
  }
};

struct Quat {
  float w, x, y, z;
  static Quat identity() { return {1, 0, 0, 0}; }
  static Quat fromEuler(float roll, float pitch, float yaw);  // rad, ZYX
  void toEuler(float* r, float* p, float* y) const;
  Vec3 rotate(const Vec3& v) const;     // body -> earth
  Vec3 rotateInv(const Vec3& v) const;  // earth -> body
  void normalize();
  Quat operator*(const Quat& o) const;
};

inline float constrainf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float wrap180(float deg);
float wrap360(float deg);
float wrapPi(float rad);

struct GeoRef {
  int32_t lat0_e7, lon0_e7;
  double cos_lat0;
};
void geoSet(GeoRef* g, int32_t lat_e7, int32_t lon_e7);
void geoToNE(const GeoRef& g, int32_t lat_e7, int32_t lon_e7, float* n_m, float* e_m);
void geoFromNE(const GeoRef& g, float n, float e, int32_t* lat_e7, int32_t* lon_e7);

}  // namespace qn
