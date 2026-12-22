#include "fast_livo_split/factor_math.hpp"
#include "fast_livo_split/vio_match.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using fast_livo_split::VioReuseLimits;
using fast_livo_split::selectVioReuseCandidate;

namespace {
int failures = 0;
void check(bool ok, const char* message) {
  if (!ok) {
    std::cerr << "FAIL: " << message << "\n";
    ++failures;
  }
}

Eigen::Isometry3d pose(double x, double yaw = 0.0) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation().x() = x;
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}
}  // namespace

int main() {
  const std::vector<double> cuts{10.0, 10.1};
  auto p = fast_livo_split::matchFl2ImageCut(cuts, 10.001, 0.005, 0.25, true);
  check(p.ok && p.mode == "exact", "near-exact image cut preserved");
  p = fast_livo_split::matchFl2ImageCut(cuts, 10.05, 0.005, 0.25, true);
  check(p.ok && p.mode == "interpolated_pose" && p.left_index == 0 &&
            p.right_index == 1,
        "small complete bracket allows pose interpolation");
  p = fast_livo_split::matchFl2ImageCut(cuts, 10.05, 0.005, 0.04, true);
  check(!p.ok && p.reason == "bracket_gap_too_large",
        "large state hole rejects interpolation");
  p = fast_livo_split::matchFl2ImageCut(cuts, 10.05, 0.005, 0.25, false);
  check(!p.ok && p.reason == "interpolation_disabled",
        "interpolation switch restores strict matching");
  p = fast_livo_split::matchFl2ImageCut(cuts, 9.9, 0.005, 0.25, true);
  check(!p.ok && !p.wait_for_future && p.reason == "before_history",
        "old image never clamps to front");
  p = fast_livo_split::matchFl2ImageCut(cuts, 10.2, 0.005, 0.25, true);
  check(!p.ok && p.wait_for_future, "future image remains queued");
  p = fast_livo_split::matchFl2ImageCut({}, 10.2, 0.005, 0.25, true);
  check(!p.ok, "empty history rejected");
  p = fast_livo_split::matchFl2ImageCut(cuts, std::nan(""), 0.005, 0.25, true);
  check(!p.ok, "non-finite image time rejected");
  p = fast_livo_split::matchFl2ImageCut({10.0, 10.0}, 10.001, 0.005, 0.25, true);
  check(!p.ok && p.reason == "duplicate_history_time",
        "duplicate history timestamps never produce a match");
  p = fast_livo_split::matchFl2ImageCut({10.0, 9.9}, 9.95, 0.005, 0.25, true);
  check(!p.ok && p.reason == "non_monotonic_history",
        "out-of-order history is rejected before front/back access");
  p = fast_livo_split::matchFl2ImageCut({10.0, std::nan("")}, 10.001,
                                        0.005, 0.25, true);
  check(!p.ok && p.reason == "invalid_history_time",
        "non-finite history time rejected");

  const std::vector<double> times{10.0, 10.1};
  const std::vector<Eigen::Isometry3d> poses{pose(0.0), pose(0.05)};
  const std::vector<bool> unused{false, false};
  VioReuseLimits limits;

  auto c = selectVioReuseCandidate(times, poses, 10.08, unused, pose(0.04), limits);
  check(c.valid && c.index == 0 && c.image_dt > 0.079,
        "previous bounded scan selected for missing cut");
  std::vector<bool> used{true, false};
  c = selectVioReuseCandidate(times, poses, 10.08, used, pose(0.04), limits);
  check(!c.valid, "used scan is never donated twice");

  c = selectVioReuseCandidate(times, poses, 10.21, unused, pose(0.10), limits);
  check(!c.valid, "scan older than max age rejected");
  c = selectVioReuseCandidate(times, poses, 10.08, unused, pose(0.30), limits);
  check(!c.valid, "excessive translation rejected");
  c = selectVioReuseCandidate(times, poses, 10.08, unused, pose(0.04, 0.1), limits);
  check(!c.valid, "excessive rotation rejected");
  c = selectVioReuseCandidate(times, poses, 9.99, unused, pose(0.0), limits);
  check(!c.valid, "future scan cannot clamp to image");

  auto bad_times = times;
  bad_times[1] = std::nan("");
  c = selectVioReuseCandidate(bad_times, poses, 10.08, unused, pose(0.04), limits);
  check(c.valid, "non-finite unrelated scan skipped");
  bad_times[0] = std::nan("");
  c = selectVioReuseCandidate(bad_times, poses, 10.08, unused, pose(0.04), limits);
  check(!c.valid, "all non-finite times rejected");

  const Eigen::Vector3d p_b(1.0, 2.0, 3.0);
  const Eigen::Isometry3d T_wi_scan = pose(0.0);
  const Eigen::Isometry3d T_wi_image = pose(0.2, 0.05);
  const Eigen::Isometry3d T_il = Eigen::Isometry3d::Identity();
  const auto T_strict = fast_livo_split::vioPointGeometryPose(
      T_wi_image, T_wi_scan, true);
  const auto T_legacy = fast_livo_split::vioPointGeometryPose(
      T_wi_image, T_wi_scan, false);
  const Eigen::Vector3d p_strict = T_strict * (T_il * p_b);
  const Eigen::Vector3d p_legacy = T_legacy * (T_il * p_b);
  check((p_strict - p_b).norm() < 1e-12,
        "strict scan geometry does not move old points with image pose");
  const Eigen::Vector3d p_legacy_expected = T_wi_image * (T_il * p_b);
  check((p_legacy - p_legacy_expected).norm() < 1e-12 &&
            (p_legacy - p_strict).norm() > 0.05,
        "legacy helper preserves the old current-pose reprojection behavior");

  // Full scan-geometry invariants with non-identity extrinsic and covariance.
  Eigen::Isometry3d T_il_full = Eigen::Isometry3d::Identity();
  T_il_full.linear() = Eigen::AngleAxisd(0.17, Eigen::Vector3d::UnitY()).toRotationMatrix() *
                       Eigen::AngleAxisd(-0.09, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_il_full.translation() = Eigen::Vector3d(0.04165, 0.02326, -0.0284);
  const Eigen::Isometry3d T_wi_scan_full = pose(0.35, 0.21) *
      Eigen::Translation3d(0.07, -0.04, 0.12);
  const Eigen::Isometry3d T_msg_wl = T_wi_scan_full * T_il_full;
  const Eigen::Vector3d p_b_full(1.7, -0.4, 0.8);
  const Eigen::Vector3d normal_b(0.3, 0.5, 0.81);
  const Eigen::Vector3d normal_w = T_msg_wl.linear() * normal_b.normalized();
  Eigen::Matrix3d body_var;
  body_var << 0.02, 0.003, -0.001,
              0.003, 0.03, 0.002,
             -0.001, 0.002, 0.04;
  const Eigen::Isometry3d T_image_a = pose(0.55, -0.13);
  const Eigen::Isometry3d T_image_b = pose(-0.15, 0.37) *
      Eigen::Translation3d(0.03, 0.08, -0.02);
  const auto strict_a = fast_livo_split::vioScanGeometry(
      p_b_full, normal_w, true, body_var, T_image_a, T_msg_wl,
      T_wi_scan_full, T_il_full, true);
  const auto strict_b = fast_livo_split::vioScanGeometry(
      p_b_full, normal_w, true, body_var, T_image_b, T_msg_wl,
      T_wi_scan_full, T_il_full, true);
  const auto legacy = fast_livo_split::vioScanGeometry(
      p_b_full, normal_w, true, body_var, T_image_b, T_msg_wl,
      T_wi_scan_full, T_il_full, false);
  const Eigen::Vector3d expected_w = T_msg_wl * p_b_full;
  check((strict_a.point_w - expected_w).norm() < 1e-11,
        "strict world point equals original T_wl*p_b with lever arm");
  check((strict_a.point_w - strict_b.point_w).norm() < 1e-11 &&
            (strict_a.normal_w - strict_b.normal_w).norm() < 1e-12 &&
            (strict_a.var_nostate - strict_b.var_nostate).norm() < 1e-12,
        "strict world point/normal/covariance independent of current image pose");
  check((strict_a.point_i - strict_b.point_i).norm() < 1e-12 &&
            (strict_a.body_var_i - strict_b.body_var_i).norm() < 1e-12,
        "body/IMU geometry and IMU covariance remain scan-local");
  check((strict_a.point_crossmat - strict_b.point_crossmat).norm() < 1e-12,
        "point skew matrix remains scan-local");
  check((strict_a.normal_w - normal_w).norm() < 1e-12,
        "strict source world normal preserved at matching scan pose");
  check((strict_a.var_nostate - strict_a.var_nostate.transpose()).norm() < 1e-12 &&
            (strict_a.body_var_i - strict_a.body_var_i.transpose()).norm() < 1e-12,
        "rotated measurement covariances are symmetric");
  check((legacy.point_w - strict_a.point_w).norm() > 0.05 &&
            (legacy.normal_w - strict_a.normal_w).norm() > 0.01 &&
            (legacy.var_nostate - strict_a.var_nostate).norm() > 1e-4,
        "legacy A/B changes world geometry/normal/covariance with image pose");
  check((legacy.point_i - strict_a.point_i).norm() < 1e-12,
        "legacy difference is world/pose mapping, not body coordinates");

  fast_livo_split::ReprojectionModel camera;
  camera.T_wb = T_image_b;
  camera.T_bc = T_il_full;
  camera.fx = camera.fy = 1000.0;
  camera.cx = 640.0; camera.cy = 512.0;
  const Eigen::Vector2d observed(640.0, 512.0);
  const auto projected_strict = fast_livo_split::reproject(
      strict_a.point_w, observed, camera);
  camera.T_wb = T_image_b;
  const auto projected_legacy = fast_livo_split::reproject(
      legacy.point_w, observed, camera);
  check(projected_strict.valid && projected_legacy.valid,
        "fixed-observation A/B projections are valid");
  if (projected_strict.valid && projected_legacy.valid) {
    const double uv_delta = (projected_strict.uv - projected_legacy.uv).norm();
    check(uv_delta > 1.0, "geometry-only A/B changes projected pixels");
    std::cout << "fixed_geometry_ab_uv_delta_px=" << uv_delta << '\n';
  }

  // Fixed-observation information/residual A/B. The only input difference is
  // whether world geometry and covariance come from T_wi_scan (strict) or
  // T_wi_image (legacy). No robust weights or gate are applied here, making
  // H=sum(J^T J), b=sum(J^T r), SSE and RMS directly comparable.
  struct AbRow {
    Eigen::Vector3d p_b;
    Eigen::Vector2d observed;
    fast_livo_split::VioScanGeometry strict;
    fast_livo_split::VioScanGeometry legacy;
  };
  std::vector<AbRow> ab_rows;
  const std::vector<Eigen::Vector3d> body_points = {
      {1.7, -0.4, 0.8}, {2.4, 0.3, 0.6}, {3.1, 0.8, 1.4},
      {1.2, 1.1, 2.2}, {4.0, -1.2, 0.4}, {2.8, -1.5, 1.9},
      {1.9, 0.6, 3.0}, {3.7, 1.4, 0.9}};
  for (size_t i = 0; i < body_points.size(); ++i) {
    const auto strict_i = fast_livo_split::vioScanGeometry(
        body_points[i], normal_w, true, body_var, T_image_b, T_msg_wl,
        T_wi_scan_full, T_il_full, true);
    const auto legacy_i = fast_livo_split::vioScanGeometry(
        body_points[i], normal_w, true, body_var, T_image_b, T_msg_wl,
        T_wi_scan_full, T_il_full, false);
    const auto legacy_projection = fast_livo_split::reproject(
        legacy_i.point_w, Eigen::Vector2d::Zero(), camera);
    if (!legacy_projection.valid) {
      std::cerr << "fixed A/B excluded point index " << i
                << ": " << legacy_projection.reason << '\n';
      continue;
    }
    // Synthetic fixed pixels are seeded once, then shared by both modes. The
    // small common offset avoids a degenerate zero-b legacy baseline.
    const Eigen::Vector2d observed =
        legacy_projection.uv + Eigen::Vector2d(5.0, -3.0);
    const auto strict_check = fast_livo_split::reproject(
        strict_i.point_w, observed, camera);
    const auto legacy_check = fast_livo_split::reproject(
        legacy_i.point_w, observed, camera);
    check(strict_check.valid && legacy_check.valid,
          "both fixed A/B projections are valid");
    if (!strict_check.valid || !legacy_check.valid) continue;
    ab_rows.push_back({body_points[i], observed, strict_i, legacy_i});
  }

  struct AbStats {
    Eigen::Matrix<double, 6, 6> H{Eigen::Matrix<double, 6, 6>::Zero()};
    Eigen::Matrix<double, 6, 1> b{Eigen::Matrix<double, 6, 1>::Zero()};
    double sse{0.0};
    double residual_norm_sum{0.0};
    int used{0};
  };
  const auto accumulate_ab = [&](bool strict_mode, AbStats* stats) {
    for (const auto& row : ab_rows) {
      const Eigen::Vector3d& p_w = strict_mode ? row.strict.point_w
                                                : row.legacy.point_w;
      const auto result = fast_livo_split::reproject(p_w, row.observed, camera);
      if (!result.valid) continue;
      stats->H.noalias() += result.J_proj.transpose() * result.J_proj;
      stats->b.noalias() += result.J_proj.transpose() * result.residual;
      stats->sse += result.residual.squaredNorm();
      stats->residual_norm_sum += result.residual.norm();
      ++stats->used;
    }
  };
  AbStats ab_strict, ab_legacy;
  accumulate_ab(true, &ab_strict);
  accumulate_ab(false, &ab_legacy);
  check(ab_strict.used == static_cast<int>(ab_rows.size()) &&
            ab_legacy.used == ab_strict.used,
        "both geometry modes evaluate every fixed observation");
  check(ab_strict.H.allFinite() && ab_legacy.H.allFinite() &&
            ab_strict.b.allFinite() && ab_legacy.b.allFinite(),
        "fixed A/B H and b are finite");
  check((ab_strict.H - ab_legacy.H).norm() > 0.0 &&
            (ab_strict.b - ab_legacy.b).norm() > 0.0 &&
            ab_strict.sse != ab_legacy.sse,
        "geometry-only A/B changes H, b and residual SSE");

  const char* ab_path = std::getenv("B_FREEZE_GEOMETRY_AB_JSON");
  if (ab_path != nullptr && *ab_path != '\0') {
    std::ofstream out(ab_path, std::ios::out | std::ios::trunc);
    check(static_cast<bool>(out), "cannot open geometry A/B JSON output");
    if (out) {
      const auto write_vec3 = [](std::ostream& os, const Eigen::Vector3d& v) {
        os << '[' << v.x() << ',' << v.y() << ',' << v.z() << ']';
      };
      const auto write_mat3 = [](std::ostream& os, const Eigen::Matrix3d& M) {
        os << '[';
        for (int r = 0; r < 3; ++r)
          for (int c = 0; c < 3; ++c) {
            if (r || c) os << ',';
            os << M(r, c);
          }
        os << ']';
      };
      const auto write_h = [](std::ostream& os,
                              const Eigen::Matrix<double, 6, 6>& H) {
        os << '[';
        for (int r = 0; r < 6; ++r) {
          for (int c = 0; c < 6; ++c) {
            if (r || c) os << ',';
            os << H(r, c);
          }
        }
        os << ']';
      };
      out << std::setprecision(17) << "{\n"
          << " \"schema\":\"b-freeze-fixed-geometry-ab-v1\",\n"
          << " \"only_variable\":\"strict_scan_vs_legacy_image_pose_geometry\",\n"
          << " \"weights\":\"none; H=sum(J^T J), b=sum(J^T r), r=observed-predicted\",\n"
          << " \"candidate_points\":" << body_points.size()
          << ",\n \"evaluated_observations\":" << ab_rows.size() << ",\n"
          << " \"strict\":{\"used\":" << ab_strict.used
          << ",\"sse_px2\":" << ab_strict.sse
          << ",\"rms_px\":" << std::sqrt(ab_strict.sse / std::max(1, ab_strict.used))
          << ",\"mean_radial_px\":"
          << ab_strict.residual_norm_sum / std::max(1, ab_strict.used)
          << ",\"H_fro\":" << ab_strict.H.norm()
          << ",\"b_norm\":" << ab_strict.b.norm() << ",\"H_flat_rowmajor\":";
      // Flat matrices use row-major order for language-independent audit.
      write_h(out, ab_strict.H);
      out << ",\"b_flat\":[";
      for (int i = 0; i < 6; ++i) {
        if (i) out << ',';
        out << ab_strict.b[i];
      }
      out << "]},\n \"legacy\":{\"used\":" << ab_legacy.used
          << ",\"sse_px2\":" << ab_legacy.sse
          << ",\"rms_px\":" << std::sqrt(ab_legacy.sse / std::max(1, ab_legacy.used))
          << ",\"mean_radial_px\":"
          << ab_legacy.residual_norm_sum / std::max(1, ab_legacy.used)
          << ",\"H_fro\":" << ab_legacy.H.norm()
          << ",\"b_norm\":" << ab_legacy.b.norm() << ",\"H_flat_rowmajor\":";
      write_h(out, ab_legacy.H);
      out << ",\"b_flat\":[";
      for (int i = 0; i < 6; ++i) {
        if (i) out << ',';
        out << ab_legacy.b[i];
      }
      out << "]},\n \"differences\":{"
          << "\"H_rel_fro\":"
          << (ab_strict.H - ab_legacy.H).norm() /
                 std::max(1e-300, ab_strict.H.norm())
          << ",\"b_rel_norm\":"
          << (ab_strict.b - ab_legacy.b).norm() /
                 std::max(1e-300, ab_strict.b.norm())
          << ",\"sse_delta_px2\":" << (ab_strict.sse - ab_legacy.sse)
          << "},\n \"rows\":[\n";
      for (size_t i = 0; i < ab_rows.size(); ++i) {
        const auto& row = ab_rows[i];
        const auto rs = fast_livo_split::reproject(row.strict.point_w,
                                                   row.observed, camera);
        const auto rl = fast_livo_split::reproject(row.legacy.point_w,
                                                   row.observed, camera);
        out << "  {\"point_b\":";
        write_vec3(out, row.p_b);
        out << ",\"observed_uv\":[" << row.observed.x() << ','
            << row.observed.y() << "],\"strict_point_w\":";
        write_vec3(out, row.strict.point_w);
        out << ",\"legacy_point_w\":";
        write_vec3(out, row.legacy.point_w);
        out << ",\"strict_uv\":[" << rs.uv.x() << ',' << rs.uv.y()
            << "],\"legacy_uv\":[" << rl.uv.x() << ',' << rl.uv.y()
            << "],\"strict_r\":[" << rs.residual.x() << ','
            << rs.residual.y() << "],\"legacy_r\":[" << rl.residual.x()
            << ',' << rl.residual.y() << "],\"strict_var_trace\":"
            << row.strict.var_nostate.trace()
            << ",\"legacy_var_trace\":" << row.legacy.var_nostate.trace()
            << ",\"strict_var_nostate_rowmajor\":";
        write_mat3(out, row.strict.var_nostate);
        out << ",\"legacy_var_nostate_rowmajor\":";
        write_mat3(out, row.legacy.var_nostate);
        out << '}' << (i + 1 == ab_rows.size() ? "\n" : ",\n");
      }
      out << " ]\n}\n";
      out.close();
      check(static_cast<bool>(out), "geometry A/B JSON close failed");
    }
  }
  std::cout << "fixed_geometry_ab_used=" << ab_strict.used
            << "/" << ab_legacy.used
            << " strict_sse=" << ab_strict.sse
            << " legacy_sse=" << ab_legacy.sse
            << " H_rel_fro="
            << (ab_strict.H - ab_legacy.H).norm() /
                   std::max(1e-300, ab_strict.H.norm())
            << '\n';

  if (failures) {
    std::cerr << failures << " VIO reuse checks failed\n";
    return 1;
  }
  std::cout << "VIO reuse checks passed\n";
  return 0;
}
