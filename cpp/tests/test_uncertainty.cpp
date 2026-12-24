#include "mosaic/uncertainty.hpp"
#include "test_helpers.hpp"

using namespace mosaic;

int run_uncertainty_tests() {
  mosaic_test::near(uncertainty_radius(1.0, 0.0, 1.0, 2.0), 2.0, 1e-12, "isotropic");
  mosaic_test::near(uncertainty_radius(4.0, 0.0, 1.0, 2.0), 4.0, 1e-12, "diagonal dominant");
  mosaic_test::near(uncertainty_radius(1.0, 0.0, 9.0, 2.0), 6.0, 1e-12, "y dominant");
  mosaic_test::near(uncertainty_radius(2.0, 1.0, 2.0, 2.0), 2.0 * std::sqrt(3.0), 1e-12, "correlated");
  mosaic_test::near(uncertainty_radius(0.0, 0.0, 0.0, 2.0), 0.0, 1e-12, "zero covariance");
  mosaic_test::near(uncertainty_radius(-1.0, 0.0, -1.0, 2.0), 0.0, 1e-12, "negative covariance clamped");
  mosaic_test::near(uncertainty_radius(1.0, 0.0, 1.0, 3.0), 3.0, 1e-12, "k=3");

  if (mosaic_test::g_failures == 0) {
    std::cout << "test_uncertainty: PASS\n";
  }
  return 0;
}
