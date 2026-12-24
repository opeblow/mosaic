#include "mosaic/collision.hpp"

#include "mosaic/geometry.hpp"

namespace mosaic {

bool swept_obb_overlap(const Pose2& prev_a, const Pose2& curr_a,
                       const VehicleDimensions& dims_a,
                       const Pose2& prev_b, const Pose2& curr_b,
                       const VehicleDimensions& dims_b,
                       int samples, double tol) {
  if (samples <= 0) {
    return false;
  }
  const double inv = 1.0 / static_cast<double>(samples);
  for (int i = 0; i <= samples; ++i) {
    const double t = static_cast<double>(i) * inv;
    const double ax = prev_a.x_m + (curr_a.x_m - prev_a.x_m) * t;
    const double ay = prev_a.y_m + (curr_a.y_m - prev_a.y_m) * t;
    const double ayaw = prev_a.yaw_rad + (curr_a.yaw_rad - prev_a.yaw_rad) * t;
    const double bx = prev_b.x_m + (curr_b.x_m - prev_b.x_m) * t;
    const double by = prev_b.y_m + (curr_b.y_m - prev_b.y_m) * t;
    const double byaw = prev_b.yaw_rad + (curr_b.yaw_rad - prev_b.yaw_rad) * t;
    if (obb_overlap(ax, ay, ayaw, dims_a.length_m, dims_a.width_m,
                    bx, by, byaw, dims_b.length_m, dims_b.width_m, tol)) {
      return true;
    }
  }
  return false;
}

}  // namespace mosaic
