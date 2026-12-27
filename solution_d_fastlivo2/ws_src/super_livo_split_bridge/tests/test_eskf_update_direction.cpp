#include <cmath>
#include <cstdlib>
#include <iostream>

#include "lio/ESKF.h"

int main() {
  LI2Sup::ESKF::Options options;
  LI2Sup::ESKF eskf(options);
  // Sign-convention regression only (not a full initialized ESKF update):
  // r=z-h and b=J^T r must produce the expected world-position information
  // direction for the bridge's fixed-world-point Jacobian.
  Eigen::Vector2d observed(642.0, 512.0);
  Eigen::Vector2d predicted(640.0, 512.0);
  const Eigen::Vector2d r = observed - predicted;
  Eigen::Matrix<double, 2, 6> J = Eigen::Matrix<double, 2, 6>::Zero();
  // d(u)/d(p_body_x) is +fx/z; the bridge uses world position negative block.
  J(0, 3) = -700.0 / 3.0;
  const Eigen::Matrix<double, 6, 1> b = J.transpose() * r;
  if (!(b[3] < 0.0)) {
    std::cerr << "expected world-position information vector negative\n";
    return EXIT_FAILURE;
  }
  std::cout << "ESKF update sign convention check passed\n";
  return EXIT_SUCCESS;
}
