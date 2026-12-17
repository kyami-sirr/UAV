#include "check.h"

int main() {
  int n = 0;
  for (auto& c : tf::cases()) {
    tf::current() = c.name;
    c.fn();
    n++;
  }
  if (tf::failures()) {
    std::printf("%d CHECK(S) FAILED in %d tests\n", tf::failures(), n);
    return 1;
  }
  std::printf("ALL TESTS PASSED (%d)\n", n);
  return 0;
}
