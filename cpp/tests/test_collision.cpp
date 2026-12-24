#include "mosaic/collision.hpp"
#include "test_helpers.hpp"

using namespace mosaic;

int run_collision_tests() {
  const VehicleDimensions ego{4.5, 2.0};
  const VehicleDimensions other{4.5, 2.0};
  mosaic_test::check(swept_obb_overlap({0, 0, 0}, {10, 0, 0}, ego,
                                       {5, 0, 0}, {5, 0, 0}, other, 12),
                     "high-speed cross-through detected");
  mosaic_test::check(!swept_obb_overlap({0, 3, 0}, {10, 3, 0}, ego,
                                        {5, 0, 0}, {5, 0, 0}, other, 12),
                     "passing with lateral gap");
  mosaic_test::check(swept_obb_overlap({0, 0, 0}, {6, 0, 0}, ego,
                                       {6, 0, 0}, {0, 0, 0}, other, 12),
                     "opposing movement detected");
  const VehicleDimensions small{2.0, 1.0};
  mosaic_test::check(swept_obb_overlap({0, 0, 0}, {10, 0, 0}, ego,
                                       {5, 0, 0}, {5, 0, 0}, small, 12),
                     "different dimensions cross-through");
  mosaic_test::check(!swept_obb_overlap({0, 0, 0}, {1, 0, 0}, ego,
                                        {0, 0, 0}, {1, 0, 0}, other, 0),
                     "invalid samples=0 returns false");

  if (mosaic_test::g_failures == 0) {
    std::cout << "test_collision: PASS\n";
  }
  return 0;
}
