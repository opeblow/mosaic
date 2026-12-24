#include "mosaic/geometry.hpp"
#include "test_helpers.hpp"

using namespace mosaic;

int run_geometry_tests() {
  mosaic_test::near(obb_clearance(0, 0, 0, 4.5, 2.0, 0, 0, 0, 4.5, 2.0), 0.0, 1e-9, "identical");
  mosaic_test::check(obb_overlap(0, 0, 0, 4.5, 2.0, 0, 0, 0, 4.5, 2.0), "identical overlap");
  mosaic_test::near(obb_clearance(0, 0, 0, 4.5, 2.0, 10, 0, 0, 4.5, 2.0), 5.5, 1e-9, "separated x");
  mosaic_test::check(!obb_overlap(0, 0, 0, 4.5, 2.0, 10, 0, 0, 4.5, 2.0), "separated no overlap");
  mosaic_test::near(obb_clearance(0, 0, 0, 4.5, 2.0, 4.5, 0, 0, 4.5, 2.0), 0.0, 1e-9, "edge contact");
  mosaic_test::check(obb_overlap(0, 0, 0, 4.5, 2.0, 4.5, 0, 0, 4.5, 2.0, 1e-9), "edge contact overlap");
  mosaic_test::near(obb_clearance(0, 0, 0, 4.5, 2.0, 4.5 + 1e-6, 0, 0, 4.5, 2.0), 1e-6, 1e-9,
                    "near-zero separation");
  mosaic_test::check(!obb_overlap(0, 0, 0, 4.5, 2.0, 4.5 + 1e-6, 0, 0, 4.5, 2.0), "near-zero no overlap");
  mosaic_test::near(obb_clearance(0, 0, 0.3, 4.5, 2.0, 8, 1, -0.4, 4.0, 1.8),
                    obb_clearance(8, 1, -0.4, 4.0, 1.8, 0, 0, 0.3, 4.5, 2.0), 1e-9, "symmetry rotated");
  mosaic_test::near(obb_projected_clearance(0, 0, 0, 4.5, 2.0, 10, 0, 0, 4.5, 2.0), 5.5, 1e-9,
                    "projected clearance");
  const auto corners = obb_corners(1.0, 2.0, 0.0, 4.0, 2.0);
  mosaic_test::near(corners[0].x, 3.0, 1e-9, "corner 0 x");
  mosaic_test::near(corners[0].y, 3.0, 1e-9, "corner 0 y");
  mosaic_test::near(corners[2].x, -1.0, 1e-9, "corner 2 x");
  mosaic_test::near(corners[2].y, 1.0, 1e-9, "corner 2 y");

  if (mosaic_test::g_failures == 0) {
    std::cout << "test_geometry: PASS\n";
  }
  return 0;
}
