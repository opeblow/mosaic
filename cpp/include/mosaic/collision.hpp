#pragma once

#include <cstddef>

namespace mosaic {

struct Pose2 {
  double x_m = 0.0;
  double y_m = 0.0;
  double yaw_rad = 0.0;
};

struct VehicleDimensions {
  double length_m = 4.5;
  double width_m = 2.0;
};

bool swept_obb_overlap(const Pose2& prev_a, const Pose2& curr_a,
                       const VehicleDimensions& dims_a,
                       const Pose2& prev_b, const Pose2& curr_b,
                       const VehicleDimensions& dims_b,
                       int samples = 12, double tol = 1e-9);

}  // namespace mosaic
