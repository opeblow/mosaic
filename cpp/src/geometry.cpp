#include "mosaic/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mosaic {

std::array<Vec2, 4> obb_corners(double x, double y, double yaw_rad,
                                double length_m, double width_m) {
  const double hl = length_m / 2.0;
  const double hw = width_m / 2.0;
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  const double lx[4] = {hl, hl, -hl, -hl};
  const double ly[4] = {hw, -hw, -hw, hw};
  std::array<Vec2, 4> out{};
  for (std::size_t i = 0; i < 4; ++i) {
    out[i].x = x + c * lx[i] - s * ly[i];
    out[i].y = y + s * lx[i] + c * ly[i];
  }
  return out;
}

std::array<Vec2, 4> obb_axes(double yaw_a, double yaw_b) {
  return {Vec2{std::cos(yaw_a), std::sin(yaw_a)},
          Vec2{-std::sin(yaw_a), std::cos(yaw_a)},
          Vec2{std::cos(yaw_b), std::sin(yaw_b)},
          Vec2{-std::sin(yaw_b), std::cos(yaw_b)}};
}

double obb_clearance(double ax, double ay, double ayaw, double al, double aw,
                     double bx, double by, double byaw, double bl, double bw) {
  const auto ca = obb_corners(ax, ay, ayaw, al, aw);
  const auto cb = obb_corners(bx, by, byaw, bl, bw);
  const auto axes = obb_axes(ayaw, byaw);
  double max_gap = -std::numeric_limits<double>::infinity();
  for (const auto& axis : axes) {
    double min_a = std::numeric_limits<double>::infinity();
    double max_a = -std::numeric_limits<double>::infinity();
    double min_b = std::numeric_limits<double>::infinity();
    double max_b = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < 4; ++i) {
      const double pa = ca[i].x * axis.x + ca[i].y * axis.y;
      const double pb = cb[i].x * axis.x + cb[i].y * axis.y;
      min_a = std::min(min_a, pa);
      max_a = std::max(max_a, pa);
      min_b = std::min(min_b, pb);
      max_b = std::max(max_b, pb);
    }
    const double gap = std::max(min_a - max_b, min_b - max_a);
    max_gap = std::max(max_gap, gap);
  }
  return std::max(0.0, max_gap);
}

bool obb_overlap(double ax, double ay, double ayaw, double al, double aw,
                 double bx, double by, double byaw, double bl, double bw,
                 double tol) {
  return obb_clearance(ax, ay, ayaw, al, aw, bx, by, byaw, bl, bw) <= tol;
}

double obb_projected_clearance(double ax, double ay, double ayaw, double al, double aw,
                               double bx, double by, double byaw, double bl, double bw) {
  const double ahx = std::abs(std::cos(ayaw)) * al / 2.0 + std::abs(std::sin(ayaw)) * aw / 2.0;
  const double ahy = std::abs(std::sin(ayaw)) * al / 2.0 + std::abs(std::cos(ayaw)) * aw / 2.0;
  const double bhx = std::abs(std::cos(byaw)) * bl / 2.0 + std::abs(std::sin(byaw)) * bw / 2.0;
  const double bhy = std::abs(std::sin(byaw)) * bl / 2.0 + std::abs(std::cos(byaw)) * bw / 2.0;
  const double dx = std::abs(ax - bx) - (ahx + bhx);
  const double dy = std::abs(ay - by) - (ahy + bhy);
  if (dx <= 0.0 && dy <= 0.0) {
    return 0.0;
  }
  return std::hypot(std::max(dx, 0.0), std::max(dy, 0.0));
}

}  // namespace mosaic
