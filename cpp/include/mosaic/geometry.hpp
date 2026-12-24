#pragma once

#include <array>
#include <cstddef>
#include <utility>

namespace mosaic {

struct OBB {
  double x_m = 0.0;
  double y_m = 0.0;
  double yaw_rad = 0.0;
  double length_m = 0.0;
  double width_m = 0.0;
};

struct Vec2 {
  double x = 0.0;
  double y = 0.0;
};

std::array<Vec2, 4> obb_corners(double x, double y, double yaw_rad,
                                double length_m, double width_m);

std::array<Vec2, 4> obb_axes(double yaw_a, double yaw_b);

double obb_clearance(double ax, double ay, double ayaw, double al, double aw,
                     double bx, double by, double byaw, double bl, double bw);

bool obb_overlap(double ax, double ay, double ayaw, double al, double aw,
                 double bx, double by, double byaw, double bl, double bw,
                 double tol = 1e-9);

double obb_projected_clearance(double ax, double ay, double ayaw, double al, double aw,
                               double bx, double by, double byaw, double bl, double bw);

}  // namespace mosaic
