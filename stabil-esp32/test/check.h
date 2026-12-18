// Minimal test framework: TEST(name), CHECK, CHECK_NEAR.
#pragma once
#include <cmath>
#include <cstdio>
#include <vector>

namespace tf {
struct Case { const char* name; void (*fn)(); };
inline std::vector<Case>& cases() { static std::vector<Case> c; return c; }
inline int& failures() { static int f = 0; return f; }
inline const char*& current() { static const char* n = ""; return n; }
struct Reg { Reg(const char* n, void (*f)()) { cases().push_back({n, f}); } };
}  // namespace tf

#define TEST(name)                                  \
  static void test_##name();                        \
  static tf::Reg reg_##name(#name, test_##name);    \
  static void test_##name()

#define CHECK(cond)                                                              \
  do {                                                                           \
    if (!(cond)) {                                                               \
      std::printf("FAIL [%s] %s:%d: %s\n", tf::current(), __FILE__, __LINE__, #cond); \
      tf::failures()++;                                                          \
    }                                                                            \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                    \
  do {                                                                           \
    double a_ = (a), b_ = (b), t_ = (tol);                                       \
    if (!(std::fabs(a_ - b_) <= t_)) {  /* also fails on NaN */                  \
      std::printf("FAIL [%s] %s:%d: %s ~ %s: %.9g vs %.9g (tol %.3g)\n",         \
                  tf::current(), __FILE__, __LINE__, #a, #b, a_, b_, t_);        \
      tf::failures()++;                                                          \
    }                                                                            \
  } while (0)
