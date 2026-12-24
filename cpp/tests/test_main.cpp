#include "test_helpers.hpp"

int run_geometry_tests();
int run_collision_tests();
int run_uncertainty_tests();

int main() {
  run_geometry_tests();
  run_collision_tests();
  run_uncertainty_tests();
  return mosaic_test::g_failures == 0 ? 0 : 1;
}
