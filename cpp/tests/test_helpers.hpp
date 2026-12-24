#pragma once

#include <cmath>
#include <iostream>
#include <string>

namespace mosaic_test {

inline int g_failures = 0;

inline void check(bool cond, const std::string& name) {
  if (!cond) {
    std::cerr << "FAIL: " << name << "\n";
    ++g_failures;
  }
}

inline void near(double a, double b, double tol, const std::string& name) {
  if (!(std::abs(a - b) <= tol)) {
    std::cerr << "FAIL: " << name << " (" << a << " vs " << b << ")\n";
    ++g_failures;
  }
}

}  // namespace mosaic_test
