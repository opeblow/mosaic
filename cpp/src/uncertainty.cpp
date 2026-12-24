#include "mosaic/uncertainty.hpp"

#include <algorithm>
#include <cmath>

namespace mosaic {

double uncertainty_radius(double cxx, double cxy, double cyy, double k) {
  const double half_trace = 0.5 * (cxx + cyy);
  const double half_diff = 0.5 * (cxx - cyy);
  const double disc = std::sqrt(half_diff * half_diff + cxy * cxy);
  const double lambda_max = half_trace + disc;
  return k * std::sqrt(std::max(lambda_max, 0.0));
}

}  // namespace mosaic
