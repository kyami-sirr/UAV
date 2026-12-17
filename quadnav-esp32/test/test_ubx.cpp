#include <cstdlib>
#include <cstring>
#include <vector>
#include "check.h"
#include "fc_ubx.h"
using namespace qn;

static void put32(uint8_t* p, int32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint32_t)v >> (8 * i); }

static int buildPvt(uint8_t* out, int cap) {
  uint8_t p[92] = {0};
  put32(p + 0, 123456); p[20] = 3; p[21] = 0x01; p[23] = 9;
  put32(p + 24, 1068166000); put32(p + 28, -62001234);
  put32(p + 36, 12345); put32(p + 40, 1500); put32(p + 44, 2500);
  put32(p + 48, 1500); put32(p + 52, -250); put32(p + 56, 100); put32(p + 68, 300);
  return ubxBuild(0x01, 0x07, p, 92, out, cap);
}

TEST(checksum_known_vector) {
  const uint8_t pl[6] = {0xC8, 0x00, 0x01, 0x00, 0x01, 0x00};
  const uint8_t exp[14] = {0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0xC8, 0x00, 0x01, 0x00, 0x01, 0x00, 0xDE, 0x6A};
  uint8_t out[32];
  CHECK(ubxBuild(0x06, 0x08, pl, 6, out, 32) == 14);
  CHECK(memcmp(out, exp, 14) == 0);
  CHECK(ubxBuild(0x06, 0x08, pl, 6, out, 13) == -1);
}

TEST(parse_navpvt) {
  uint8_t f[128]; int n = buildPvt(f, 128);
  CHECK(n == 100);
  UbxParser u; bool got = false;
  for (int i = 0; i < n; i++) got = u.feed(f[i]);
  CHECK(got);
  const GpsSolution& s = u.solution();
  CHECK(s.lat_e7 == -62001234); CHECK(s.lon_e7 == 1068166000);
  CHECK_NEAR(s.alt_msl_m, 12.345, 1e-6);
  CHECK_NEAR(s.vel_ned[0], 1.5, 1e-6); CHECK_NEAR(s.vel_ned[1], -0.25, 1e-6); CHECK_NEAR(s.vel_ned[2], 0.1, 1e-6);
  CHECK_NEAR(s.hacc_m, 1.5, 1e-6); CHECK_NEAR(s.vacc_m, 2.5, 1e-6); CHECK_NEAR(s.sacc_mps, 0.3, 1e-6);
  CHECK(s.num_sv == 9 && s.fix_type == 3 && s.valid_fix && s.itow_ms == 123456);
}

TEST(valid_fix_needs_flag) {
  uint8_t p[92] = {0}; p[20] = 3;  // fixOK flag clear
  uint8_t f[128]; int n = ubxBuild(0x01, 0x07, p, 92, f, 128);
  UbxParser u; bool got = false;
  for (int i = 0; i < n; i++) got = u.feed(f[i]);
  CHECK(got); CHECK(!u.solution().valid_fix);
}

TEST(rejects_bad_checksum) {
  uint8_t f[128]; int n = buildPvt(f, 128);
  f[40] ^= 0x55;
  UbxParser u; bool got = false;
  for (int i = 0; i < n; i++) got |= u.feed(f[i]);
  CHECK(!got); CHECK(u.checksumErrors() == 1);
}

TEST(resyncs_after_garbage) {
  UbxParser u; bool got = false;
  srand(1);
  for (int i = 0; i < 2000; i++) u.feed(rand() & 0xFF);
  // oversize-length header must not overflow and must resync
  const uint8_t big[] = {0xB5, 0x62, 0x01, 0x07, 0xFF, 0xFF};
  for (uint8_t b : big) u.feed(b);
  uint8_t ack[] = {0x05, 0x01, 0x02, 0x00, 0x06, 0x08}, f[16];
  int an = ubxBuild(0x05, 0x01, ack + 4, 2, f, 16);
  bool ack_got = false;
  for (int i = 0; i < an; i++) ack_got |= u.feed(f[i]);
  CHECK(!ack_got);  // other messages consumed silently
  uint8_t g[128]; int n = buildPvt(g, 128);
  for (int i = 0; i < n; i++) got = u.feed(g[i]);
  CHECK(got); CHECK(u.solution().num_sv == 9);
}

TEST(config_sequence_well_formed) {
  uint8_t o[256];
  int n = ubxConfigSequence(o, 256, 57600);
  CHECK(n == 28 + 14 + 11 + 44);
  int pos = 0, msgs = 0;
  const uint8_t cls[4] = {0x06, 0x06, 0x06, 0x06}, id[4] = {0x00, 0x08, 0x01, 0x24};
  while (pos < n && msgs < 4) {
    CHECK(o[pos] == 0xB5 && o[pos + 1] == 0x62);
    CHECK(o[pos + 2] == cls[msgs] && o[pos + 3] == id[msgs]);
    int len = o[pos + 4] | (o[pos + 5] << 8);
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 6 + len; i++) { a += o[pos + i]; b += a; }
    CHECK(o[pos + 6 + len] == a && o[pos + 7 + len] == b);
    if (msgs == 0) {
      CHECK(len == 20 && o[pos + 6] == 1);
      uint32_t baud = o[pos + 14] | (o[pos + 15] << 8) | (o[pos + 16] << 16) | ((uint32_t)o[pos + 17] << 24);
      CHECK(baud == 57600);
      CHECK(o[pos + 10] == 0xD0 && o[pos + 11] == 0x08);
      CHECK(o[pos + 18] == 1 && o[pos + 19] == 0 && o[pos + 20] == 1 && o[pos + 21] == 0);
    }
    if (msgs == 3) CHECK(len == 36 && o[pos + 6] == 1 && o[pos + 7] == 0 && o[pos + 8] == 7);
    pos += 8 + len; msgs++;
  }
  CHECK(msgs == 4 && pos == n);
  CHECK(ubxConfigSequence(o, 50, 57600) == -1);
}
