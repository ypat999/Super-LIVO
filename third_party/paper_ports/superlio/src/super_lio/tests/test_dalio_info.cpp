#include "lio/dalio_info.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

using namespace LI2Sup;
using dalio::Mat6;
using dalio::Vec6;

namespace {

void expectNear(double a, double b, double tol, const char* what) {
  if (!std::isfinite(a) || std::abs(a - b) > tol * std::max(1.0, std::abs(b))) {
    std::cerr << "FAIL " << what << ": " << a << " vs " << b << "\n";
    std::abort();
  }
}

Mat6 anisotropicInformation(double weak_rot = 0.01, double weak_pos = 0.02) {
  Vec6 d;
  d << weak_rot, 20.0, 30.0, weak_pos, 40.0, 50.0;
  return d.asDiagonal();
}

void testGeometryAndProjection() {
  dalio::Scale scale{2.0};
  Mat6 h = anisotropicInformation();
  auto g = dalio::analyze(h, 1.0, scale);
  assert(g.ok);
  assert(g.degenerate);
  assert(g.healthy_rank == 4);
  expectNear(g.lambda_min, 0.02, 1e-10, "scaled weakest eigenvalue");
  expectNear(g.Q.determinant(), 0.0, 1e-8, "rank-deficient Q");

  // Rotation scaling means Q is not Euclidean-orthogonal in physical space,
  // but it is idempotent and removes sensitivity in both weak directions.
  const Mat6 q2 = g.Q * g.Q;
  expectNear((q2 - g.Q).norm(), 0.0, 1e-9, "Q idempotent");
  const Vec6 jr = Vec6::Unit(0);
  const Vec6 jp = Vec6::Unit(3);
  expectNear((g.Q.transpose() * jr).norm(), 0.0, 1e-10, "weak rotation removed");
  expectNear((g.Q.transpose() * jp).norm(), 0.0, 1e-10, "weak translation removed");
  expectNear((g.Q.transpose() * Vec6::Unit(1)).norm(), 1.0, 1e-9, "healthy rotation kept");
  expectNear((g.Q.transpose() * Vec6::Unit(4)).norm(), 1.0, 1e-9, "healthy translation kept");

  auto healthy = dalio::analyze(Mat6::Identity() * 100.0, 1.0, scale);
  assert(healthy.ok && !healthy.degenerate && healthy.healthy_rank == 6);
  expectNear((healthy.Q - Mat6::Identity()).norm(), 0.0, 1e-10, "full-rank Q");

  // Mix rotation and translation in the scaled eigenbasis.  Axis-aligned
  // cases cannot detect a reversed similarity transform in Q.
  Vec6 weak_scaled;
  weak_scaled << 0.6, 0.0, 0.0, 0.8, 0.0, 0.0;
  weak_scaled.normalize();
  const Mat6 scaled_information = Mat6::Identity() * 100.0 -
                                  99.99 * weak_scaled * weak_scaled.transpose();
  dalio::Scale mixed_scale{2.0};
  const Vec6 s = mixed_scale.diagonal();
  const Vec6 sinv = s.cwiseInverse();
  const Mat6 mixed_h = sinv.asDiagonal() * scaled_information * sinv.asDiagonal();
  auto mixed = dalio::analyze(mixed_h, 1.0, mixed_scale);
  assert(mixed.ok && mixed.healthy_rank == 5 && mixed.degenerate);
  // Q acts on pose coordinates; Q^T acts on physical Jacobian rows.  A row
  // whose scaled sensitivity is v therefore has physical form S^-1 v.
  const Vec6 weak_measurement = sinv.asDiagonal() * weak_scaled;
  Vec6 healthy_scaled = Vec6::Unit(1) - weak_scaled(1) * weak_scaled;
  healthy_scaled.normalize();
  const Vec6 healthy_measurement = sinv.asDiagonal() * healthy_scaled;
  expectNear(((Mat6::Identity() - mixed.Q).transpose() * weak_measurement).norm(),
             weak_measurement.norm(), 1e-8, "mixed weak physical sensitivity");
  expectNear((mixed.Q.transpose() * weak_measurement).norm(), 0.0, 1e-8,
             "mixed weak direction removed");
  expectNear(((Mat6::Identity() - mixed.Q).transpose() * healthy_measurement).norm(),
             0.0, 1e-8, "mixed healthy direction retained");
  expectNear((mixed.Q * mixed.Q - mixed.Q).norm(), 0.0, 1e-8,
             "physical Q idempotent");

  auto bad = dalio::analyze(Mat6::Constant(std::numeric_limits<double>::quiet_NaN()),
                            1.0, scale);
  assert(!bad.ok);
  auto neg = dalio::analyze(h, -2.0, scale);
  assert(!neg.ok);
}

void testReferenceRtildeAndProjection() {
  dalio::Scale scale{2.0};
  Eigen::AngleAxisd rot(0.31, Eigen::Vector3d(1.0, -2.0, 4.0).normalized());
  Mat6 rotation = Mat6::Identity();
  rotation.topLeftCorner<3, 3>() = rot.toRotationMatrix();
  rotation.bottomRightCorner<3, 3>() = rot.toRotationMatrix();
  const Mat6 h = rotation * anisotropicInformation(0.005, 0.015) *
                 rotation.transpose();
  auto geometry = dalio::analyze(h, 1.0, scale);
  assert(geometry.ok && geometry.degenerate && geometry.healthy_rank == 4);

  Mat6 p = Mat6::Identity() * 0.08;
  p(0, 0) = 1.7;
  p(3, 3) = 0.4;
  p(0, 3) = p(3, 0) = 0.07;
  assert(dalio::validPriorCovariance(p));

  std::vector<dalio::Observation, Eigen::aligned_allocator<dalio::Observation>> obs;
  for (int i = 0; i < 7; ++i) {
    dalio::Observation o;
    o.J = Vec6(std::sin(0.7 * i), std::cos(0.3 * i), 0.2 * i - 0.6,
               0.4 * std::sin(1.1 * i), 0.35 * i - 1.0,
               std::cos(0.9 * i + 0.2));
    o.w = 40.0 + 13.0 * i;
    o.error = -0.03 + 0.007 * i;
    obs.push_back(o);
  }
  dalio::Observation invalid = obs.front();
  invalid.J(2) = std::numeric_limits<double>::quiet_NaN();
  obs.push_back(invalid);
  invalid = obs.front();
  invalid.w = 0.0;
  obs.push_back(invalid);
  invalid = obs.front();
  invalid.error = std::numeric_limits<double>::infinity();
  obs.push_back(invalid);

  const Mat6 iq = Mat6::Identity() - geometry.Q;
  Mat6 expected_h = Mat6::Zero();
  Vec6 expected_r = Vec6::Zero();
  Mat6 expected_pure_h = Mat6::Zero();
  Vec6 expected_pure_r = Vec6::Zero();
  double expected_max_extra = 0.0;
  int valid_count = 0;
  for (const auto& o : obs) {
    if (!o.J.allFinite() || !std::isfinite(o.error) ||
        !std::isfinite(o.w) || o.w <= 0.0) {
      continue;
    }
    ++valid_count;
    const Vec6 jbar = geometry.Q.transpose() * o.J;
    const Vec6 jtilde = iq.transpose() * o.J;
    const double extra = jtilde.dot(p * jtilde);
    const double r_tilde = 1.0 / o.w + extra;
    assert(r_tilde > 0.0 && std::isfinite(r_tilde));
    expected_h += jbar * jbar.transpose() / r_tilde;
    expected_r -= jbar * o.error / r_tilde;
    expected_pure_h += jbar * o.w * jbar.transpose();
    expected_pure_r -= jbar * o.w * o.error;
    expected_max_extra = std::max(expected_max_extra, extra);
  }
  assert(valid_count == 7);

  const auto statistical = dalio::buildProjectedUpdate(obs, geometry, p, true);
  assert(statistical.used == valid_count && statistical.nonfinite_cov == 0);
  expectNear((statistical.H - expected_h).norm(), 0.0, 1e-10,
             "reference Rtilde projected H");
  expectNear((statistical.r - expected_r).norm(), 0.0, 1e-10,
             "reference Rtilde projected r");
  expectNear(statistical.max_noise_inflation, expected_max_extra, 1e-10,
             "reference maximum Rtilde inflation");

  const auto pure = dalio::buildProjectedUpdate(obs, geometry, p, false);
  assert(pure.used == valid_count);
  expectNear((pure.H - expected_pure_h).norm(), 0.0, 1e-10,
             "pure Q^T H Q reference");
  expectNear((pure.r - expected_pure_r).norm(), 0.0, 1e-10,
             "pure Q^T r reference");

  // Explicit axis-aligned numerical example: weak physical axes are 0 and 3.
  dalio::Scale unit_scale{1.0};
  auto axis_geometry = dalio::analyze(anisotropicInformation(), 1.0, unit_scale);
  assert(axis_geometry.ok && axis_geometry.healthy_rank == 4);
  Mat6 axis_p = Mat6::Identity() * 0.1;
  axis_p(0, 0) = 2.0;
  axis_p(3, 3) = 0.1;
  dalio::Observation axis_obs;
  axis_obs.J = Vec6(2.0, 1.0, 0.0, 3.0, 0.0, 0.0);
  axis_obs.w = 100.0;
  axis_obs.error = 0.02;
  const auto axis = dalio::buildProjectedUpdate(
      {axis_obs}, axis_geometry, axis_p, true);
  // Jtilde P Jtilde^T = 2*2^2 + 0.1*3^2 = 8.9; R=0.01, w_eff=1/8.91.
  expectNear(axis.max_noise_inflation, 8.9, 1e-12, "explicit Rtilde scalar");
  const double axis_w_eff = 1.0 / 8.91;
  expectNear(axis.H(1, 1), axis_w_eff, 1e-12, "explicit healthy H weight");
  expectNear(axis.H(0, 0), 0.0, 1e-12, "weak rotation H removed");
  expectNear(axis.H(3, 3), 0.0, 1e-12, "weak translation H removed");
  expectNear(axis.r(1), -axis_w_eff * 0.02, 1e-12,
             "explicit projected healthy r");

  for (const Mat6& bad_p : {Mat6::Constant(std::numeric_limits<double>::quiet_NaN()),
                            Mat6::Constant(std::numeric_limits<double>::infinity())}) {
    const auto bad = dalio::buildProjectedUpdate(obs, geometry, bad_p, true);
    assert(bad.used == 0 && bad.nonfinite_cov == valid_count);
    assert(bad.H.isZero(0.0) && bad.r.isZero(0.0));
    assert(!dalio::validPriorCovariance(bad_p));
  }

  Mat6 singular_p = p;
  singular_p.col(3).setZero();
  singular_p.row(3).setZero();
  assert(!dalio::validPriorCovariance(singular_p));
  auto singular = dalio::solve6D(h, Vec6::Zero(), singular_p, geometry);
  assert(!singular.ok && singular.dx.isZero(0.0) && singular.cov.isZero(0.0));

  auto nonfinite_h = dalio::solve6D(Mat6::Constant(std::numeric_limits<double>::quiet_NaN()),
                                   Vec6::Zero(), p, geometry);
  assert(!nonfinite_h.ok);
  Vec6 bad_r = Vec6::Zero();
  bad_r(2) = std::numeric_limits<double>::infinity();
  auto nonfinite_r = dalio::solve6D(h, bad_r, p, geometry);
  assert(!nonfinite_r.ok);
}

void testSuppressionThresholdActivation() {
  dalio::Scale scale{1.0};
  const Mat6 healthy_h = Mat6::Identity() * 100.0;
  auto natural = dalio::analyze(healthy_h, 20.0, scale);
  assert(natural.ok && !natural.degenerate && natural.healthy_rank == 6);
  auto forced = dalio::analyze(healthy_h, 101.0, scale);
  assert(forced.ok && forced.degenerate && forced.healthy_rank == 0);
  assert(forced.Q.isZero(0.0));

  dalio::Observation o;
  o.J = Vec6::Unit(0);
  o.w = 10.0;
  o.error = 0.1;
  Mat6 p = Mat6::Identity() * 0.1;
  auto projected = dalio::buildProjectedUpdate({o}, forced, p, true);
  assert(projected.used == 1 && projected.H.isZero(0.0) &&
         projected.r.isZero(0.0));

  auto bad_epsilon = dalio::analyze(healthy_h, -1.0, scale);
  assert(!bad_epsilon.ok);
  bad_epsilon = dalio::analyze(healthy_h, std::numeric_limits<double>::quiet_NaN(), scale);
  assert(!bad_epsilon.ok);
}

void testBatchPolicy() {
  dalio::BatchPolicy policy{8};
  assert(policy.batchSize(100) == 13);
  std::vector<std::size_t> boundaries;
  for (std::size_t i = 0; i < 100; ++i)
    if (policy.isBoundary(i, 100)) boundaries.push_back(i);
  assert(boundaries.size() == 8);
  assert(boundaries.front() == 12 && boundaries.back() == 99);
  assert(policy.isBoundary(9, 10));  // final partial batch
  assert(!policy.isBoundary(8, 10));

  dalio::Scale scale{1.0};
  assert(policy.shouldStop(Mat6::Identity() * 20.0, 20.0, scale));
  assert(!policy.shouldStop(Mat6::Identity() * 19.0, 20.0, scale));
  assert(!policy.shouldStop(Mat6::Zero(), 20.0, scale));
}

void testNoiseInflationAndShadow() {
  std::vector<dalio::Observation, Eigen::aligned_allocator<dalio::Observation>> obs;
  for (int i = 0; i < 20; ++i) {
    dalio::Observation o;
    o.J = Vec6::Unit(i % 6);
    o.w = 100.0;
    o.error = 0.01;
    obs.push_back(o);
  }
  Mat6 h = Mat6::Zero();
  Vec6 r = Vec6::Zero();
  for (const auto& o : obs) {
    h += o.J * o.w * o.J.transpose();
    r -= o.J * o.w * o.error;
  }
  dalio::Scale scale{1.0};
  auto g = dalio::analyze(h, 1000.0, scale);
  assert(g.ok && g.degenerate);
  Mat6 p = Mat6::Identity() * 0.1;
  p(0, 0) = 2.0;
  p = 0.5 * (p + p.transpose());

  auto projected = dalio::buildProjectedUpdate(obs, g, p, false);
  auto statistical = dalio::buildProjectedUpdate(obs, g, p, true);
  assert(projected.used == 20 && statistical.used == 20);
  // Axis-aligned eigenbasis: each row is either fully healthy or fully weak,
  // so Rtilde changes weights but not the surviving healthy rows.
  expectNear((statistical.H - projected.H).norm(), 0.0, 1e-10,
             "axis-aligned projected information");
  assert(statistical.max_noise_inflation > 0.0);

  // Rotated basis: a physical measurement row generally has both healthy and
  // weak components.  Its healthy Hbar contribution must use Rtilde, not R.
  Eigen::AngleAxisd rot(0.37, Eigen::Vector3d(1.0, 2.0, 3.0).normalized());
  Mat6 rotation = Mat6::Identity();
  rotation.topLeftCorner<3, 3>() = rot.toRotationMatrix();
  rotation.bottomRightCorner<3, 3>() = rot.toRotationMatrix();
  Mat6 hr = rotation * anisotropicInformation() * rotation.transpose();
  dalio::Scale sr{1.0};
  auto gr = dalio::analyze(hr, 1.0, sr);
  assert(gr.ok && gr.degenerate);
  std::vector<dalio::Observation, Eigen::aligned_allocator<dalio::Observation>> mixed;
  for (int i = 0; i < 12; ++i) {
    dalio::Observation o;
    o.J = Vec6::Unit(i % 6) * (1.0 + 0.1 * i);
    o.w = 100.0;
    o.error = 0.01;
    mixed.push_back(o);
  }
  auto mixed_pure = dalio::buildProjectedUpdate(mixed, gr, p, false);
  auto mixed_stat = dalio::buildProjectedUpdate(mixed, gr, p, true);
  assert(mixed_pure.used == 12 && mixed_stat.used == 12);
  assert(mixed_stat.max_noise_inflation > 0.0);
  assert((mixed_stat.H - mixed_pure.H).norm() > 1e-6);
  assert(mixed_stat.H.allFinite() && mixed_stat.r.allFinite());

  auto raw = dalio::solve6D(h, r, p, g);
  auto cp_proj = dalio::solve6D(projected.H, projected.r, p, g);
  auto cp_stat = dalio::solve6D(statistical.H, statistical.r, p, g);
  assert(raw.ok && cp_proj.ok && cp_stat.ok);
  expectNear(cp_proj.dx(0), 0.0, 1e-8, "projected weak gradient");
  expectNear(cp_stat.dx(0), 0.0, 1e-8, "statistical weak gradient");
  assert(cp_stat.weak_var_after >= cp_proj.weak_var_after - 1e-8);
  expectNear((cp_stat.cov - cp_stat.cov.transpose()).norm(), 0.0, 1e-10,
             "symmetric posterior");

  Mat6 badp = p;
  badp(0, 0) = -1.0;
  assert(!dalio::validPriorCovariance(badp));
  auto bad = dalio::solve6D(h, r, badp, g);
  assert(!bad.ok);
  Mat6 huge = p;
  huge(0, 0) = 1e20;
  assert(!dalio::validPriorCovariance(huge));
  Mat6 nonfinite = p;
  nonfinite(1, 1) = std::numeric_limits<double>::infinity();
  assert(!dalio::validPriorCovariance(nonfinite));
  Mat6 asymmetric = p;
  asymmetric(0, 1) += 1.0;
  assert(!dalio::validPriorCovariance(asymmetric));
  assert(dalio::validPriorCovariance(p));
}

}  // namespace

int main() {
  testGeometryAndProjection();
  testReferenceRtildeAndProjection();
  testSuppressionThresholdActivation();
  testNoiseInflationAndShadow();
  testBatchPolicy();
  std::cout << "test_dalio_info: PASS\n";
  return 0;
}
