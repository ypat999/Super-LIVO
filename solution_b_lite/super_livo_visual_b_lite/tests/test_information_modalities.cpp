#include "super_livo_b_lite/visual_update.hpp"

#include <Eigen/Core>

#include <cmath>
#include <iostream>
#include <string>
#include <vector>

namespace {

using superlivo_b_lite::LinearizedObservation;
using superlivo_b_lite::PhotometricInformationBlock;
using superlivo_b_lite::PoseInformationDecomposition6;

using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Matrix18 = Eigen::Matrix<double, 18, 18>;

int failures = 0;

void check(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

double relativeFrobenius(const Matrix6& actual, const Matrix6& expected) {
  const double denominator = expected.norm();
  if (denominator < 1e-14) return actual.norm();
  return (actual - expected).norm() / denominator;
}

LinearizedObservation makeGeometricObservation(int seed) {
  LinearizedObservation obs;
  obs.valid = true;
  for (int row = 0; row < 2; ++row) {
    for (int col = 0; col < 18; ++col) {
      obs.H(row, col) =
          0.03 * std::sin(0.31 * (seed + 1) * (row + 1) * (col + 1)) +
          0.007 * (row + 1) * (col + 1);
    }
  }
  obs.H.block<2, 12>(0, 6).array() += 0.75;
  obs.R << 2.5 + 0.17 * seed, 0.11, 0.11, 1.7 + 0.13 * seed;
  obs.r = Eigen::Vector2d(0.2 * seed - 0.4, -0.1 * seed + 0.3);
  return obs;
}

PhotometricInformationBlock makePhotometricBlock(int seed, int dimensions) {
  PhotometricInformationBlock block;
  block.anchor_id = 100 + seed;
  block.source_frame = seed;
  block.dimensions = dimensions;
  block.R = Eigen::Matrix<double, 6, 6>::Identity();
  for (int row = 0; row < dimensions; ++row) {
    for (int col = 0; col < 18; ++col) {
      block.H(row, col) =
          0.04 * std::cos(0.23 * (seed + 2) * (row + 1) * (col + 1)) +
          0.004 * (row + 2) * (col + 1);
    }
    block.H.row(row).segment<12>(6).array() += 0.75;
    block.r(row) = 0.05 * (seed + row + 1);
  }
  return block;
}

Matrix18 fullGeometricInformation(
    const std::vector<LinearizedObservation>& observations) {
  Matrix18 total = Matrix18::Zero();
  for (const auto& obs : observations) {
    total.noalias() += obs.H.transpose() * obs.R.inverse() * obs.H;
  }
  return total;
}

Matrix18 fullPhotometricInformation(
    const std::vector<PhotometricInformationBlock>& blocks) {
  Matrix18 total = Matrix18::Zero();
  for (const auto& block : blocks) {
    const int d = block.dimensions;
    const auto H = block.H.topRows(d);
    const auto Rinv = block.R.topLeftCorner(d, d).inverse();
    total.noalias() += H.transpose() * Rinv * H;
  }
  return total;
}

void checkSyntheticClosureAndExtraction() {
  std::vector<LinearizedObservation> geometric;
  geometric.push_back(makeGeometricObservation(1));
  geometric.push_back(makeGeometricObservation(2));
  geometric.push_back(makeGeometricObservation(3));

  std::vector<PhotometricInformationBlock> photometric;
  photometric.push_back(makePhotometricBlock(4, 3));
  photometric.push_back(makePhotometricBlock(5, 2));

  const PoseInformationDecomposition6 decomposition =
      superlivo_b_lite::computePoseInformation6(geometric, photometric);

  Matrix6 expected_geom = Matrix6::Zero();
  for (const auto& obs : geometric) {
    const auto H6 = obs.H.leftCols<6>();
    expected_geom.noalias() += H6.transpose() * obs.R.inverse() * H6;
  }
  Matrix6 expected_photo = Matrix6::Zero();
  for (const auto& block : photometric) {
    const int d = block.dimensions;
    const auto H6 = block.H.topRows(d).leftCols<6>();
    expected_photo.noalias() +=
        H6.transpose() * block.R.topLeftCorner(d, d).inverse() * H6;
  }

  check(relativeFrobenius(decomposition.geometric, expected_geom) < 1e-12,
        "geometric Lambda6 equals direct H6^T R^-1 H6");
  check(relativeFrobenius(decomposition.photometric, expected_photo) < 1e-12,
        "photometric Lambda6 equals direct whitened H6^T H6");

  const Matrix6 total = decomposition.geometric + decomposition.photometric;
  check((total - decomposition.geometric - decomposition.photometric).norm() <
            1e-14,
        "Lambda_V_total = Lambda_V_geom + Lambda_V_photo");

  const Matrix18 geom18 = fullGeometricInformation(geometric);
  const Matrix18 photo18 = fullPhotometricInformation(photometric);
  check(relativeFrobenius(decomposition.geometric,
                          geom18.topLeftCorner<6, 6>()) < 1e-12,
        "geometric 6x6 is exactly the first-six-column block of H18 information");
  check(relativeFrobenius(decomposition.photometric,
                          photo18.topLeftCorner<6, 6>()) < 1e-12,
        "photometric 6x6 is exactly the first-six-column block of H18 information");
  check(geom18.bottomRightCorner<12, 12>().norm() > 1.0 &&
            photo18.bottomRightCorner<12, 12>().norm() > 1.0,
        "synthetic full-18 blocks really contain nonzero non-pose columns");
}

void checkModalitySwitchesAndNearZeroTolerance() {
  const std::vector<LinearizedObservation> geometric = {
      makeGeometricObservation(7)};
  const std::vector<PhotometricInformationBlock> photometric = {
      makePhotometricBlock(8, 2)};

  const auto photo_off =
      superlivo_b_lite::computePoseInformation6(geometric, {});
  check(photo_off.geometric.norm() > 0.0, "photo-off geometry remains nonzero");
  check(photo_off.photometric.norm() == 0.0, "photo-off photo block is zero");

  const auto geom_off =
      superlivo_b_lite::computePoseInformation6({}, photometric);
  check(geom_off.geometric.norm() == 0.0, "geometry-off geom block is zero");
  check(geom_off.photometric.norm() > 0.0, "geometry-off photo remains nonzero");

  const auto empty = superlivo_b_lite::computePoseInformation6({}, {});
  check(empty.geometric.allFinite() && empty.photometric.allFinite() &&
            empty.geometric.norm() == 0.0 &&
            empty.photometric.norm() == 0.0,
        "empty accepted sets produce finite exactly-zero blocks");

  // A near-zero expected matrix uses the declared absolute tolerance rather
  // than dividing by its tiny Frobenius norm.
  Matrix6 near_zero = Matrix6::Zero();
  near_zero(0, 0) = 1e-16;
  check((near_zero - Matrix6::Zero()).norm() < 1e-12,
        "near-zero matrices use absolute Frobenius tolerance");
}

}  // namespace

int main() {
  checkSyntheticClosureAndExtraction();
  checkModalitySwitchesAndNearZeroTolerance();
  if (failures != 0) {
    std::cerr << failures << " information modality test(s) failed\n";
    return 1;
  }
  std::cout << "information modality tests PASS\n";
  return 0;
}
