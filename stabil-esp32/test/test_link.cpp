#include <cstring>
#include "check.h"
#include "sb_link.h"
using namespace sb;

TEST(frame_roundtrip) {
  uint8_t buf[250];
  const char* text = "hold 30";
  int n = linkEncode(LinkType::Line, 7, (const uint8_t*)text, 7, buf, sizeof buf);
  CHECK(n == 4 + 7);
  LinkType t; uint8_t seq; const uint8_t* p; int len;
  CHECK(linkDecode(buf, n, &t, &seq, &p, &len));
  CHECK(t == LinkType::Line); CHECK(seq == 7); CHECK(len == 7); CHECK(std::memcmp(p, text, 7) == 0);
}

TEST(frame_rejects_foreign_and_oversize) {
  uint8_t buf[300];
  uint8_t junk[5] = {'X', 'Y', 1, 0, 'a'};
  LinkType t; uint8_t seq; const uint8_t* p; int len;
  CHECK(!linkDecode(junk, 5, &t, &seq, &p, &len));
  CHECK(!linkDecode(junk, 3, &t, &seq, &p, &len));
  uint8_t big[241] = {};
  CHECK(linkEncode(LinkType::Out, 0, big, 241, buf, sizeof buf) == 0);  // payload max 240
  CHECK(linkEncode(LinkType::Out, 0, big, 240, buf, 10) == 0);          // buffer too small
  uint8_t bad[6] = {'S', 'B', 99, 0, 0, 0};
  CHECK(!linkDecode(bad, 6, &t, &seq, &p, &len));  // unknown type
}

TEST(link_watch_kills_only_when_paired_and_armed) {
  LinkWatch w;
  CHECK(!w.lost(10000, true, 500));  // never heard a ground station: USB-only use, no failsafe
  w.heard(1000);
  CHECK(!w.lost(1400, true, 500));
  CHECK(w.lost(1501, true, 500));
  CHECK(!w.lost(5000, false, 500));  // disarmed: nothing to stop
  w.heard(5000); CHECK(!w.lost(5200, true, 500));
}

TEST(link_watch_wraps_millis) {
  LinkWatch w; w.heard(0xFFFFFF00u);
  CHECK(!w.lost(0x00000010u, true, 500));  // 0x110 ms later across the wrap
  CHECK(w.lost(0x00000300u, true, 500));
}
