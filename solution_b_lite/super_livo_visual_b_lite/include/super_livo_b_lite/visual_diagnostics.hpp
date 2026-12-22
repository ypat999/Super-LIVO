#pragma once

#include "super_livo_b_lite/visual_update.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

namespace superlivo_b_lite {

// Writes three small CSV files per attempted image:
//   <prefix>_summary.csv, <prefix>_states.csv, <prefix>_observations.csv
// Matrix/vector cells use semicolons and are quoted. No PCD or map data are
// written here.
inline bool writeVisualUpdateAudit(const std::filesystem::path& directory,
                                   const std::string& prefix,
                                   const VisualUpdateResult& result,
                                   std::string& error) {
  std::error_code ec;
  std::filesystem::create_directories(directory, ec);
  if (ec) {
    error = "create_directories: " + ec.message();
    return false;
  }

  const auto path = [&](const std::string& suffix) {
    return directory / (prefix + suffix);
  };

  std::ofstream summary(path("_summary.csv"), std::ios::out | std::ios::trunc);
  std::ofstream states(path("_states.csv"), std::ios::out | std::ios::trunc);
  std::ofstream observations(path("_observations.csv"),
                             std::ios::out | std::ios::trunc);
  std::ofstream photometry(path("_photometric_patches.csv"),
                           std::ios::out | std::ios::trunc);
  std::ofstream holdout(path("_photometric_holdout.csv"),
                        std::ios::out | std::ios::trunc);
  std::ofstream photo_samples(path("_photometric_samples.csv"),
                              std::ios::out | std::ios::trunc);
  std::ofstream holdout_samples(path("_holdout_samples.csv"),
                                std::ios::out | std::ios::trunc);
  if (!summary.is_open() || !states.is_open() || !observations.is_open() ||
      !photometry.is_open() || !holdout.is_open() ||
      !photo_samples.is_open() || !holdout_samples.is_open()) {
    error = "unable to open audit CSV files";
    return false;
  }

  holdout << std::setprecision(17)
          << "image_id,lio_frame,anchor_id,source_frame,map_epoch,"
             "before_valid,after_valid,paired,before_reason,after_reason,"
             "sample_count,before_sse,after_sse,before_weighted_cost,"
             "after_weighted_cost\n";
  for (const auto& patch : result.holdout.patches) {
    holdout << result.image_id << ',' << result.lio_frame << ','
            << patch.anchor_id << ',' << patch.source_frame << ','
            << patch.map_epoch << ',' << patch.before_valid << ','
            << patch.after_valid << ',' << patch.paired << ",\""
            << patch.before_reason << "\",\"" << patch.after_reason << "\","
            << patch.sample_count << ',' << patch.before_sse << ','
            << patch.after_sse << ',' << patch.before_weighted_cost << ','
            << patch.after_weighted_cost << '\n';
  }

  summary << std::setprecision(17);
  summary << "image_id,lio_frame,attempted,applied,shadow,rolled_back,accepted,"
             "reason,total_observations,accepted_observations,"
             "valid_projections,nis_rejected,pose_rank,iterations,"
             "initial_cost,final_cost,initial_innovation_nis,"
             "initial_joint_nis,rotation_delta_deg,position_delta_m,"
             "velocity_delta_mps,cov_trace_before,cov_trace_after,"
             "photo_candidates,photo_accepted,photo_rejected,photo_budget_skipped,photo_samples,"
             "initial_geometric_cost,initial_photometric_cost,initial_total_cost,"
             "final_geometric_cost,final_photometric_cost,final_total_cost,"
             "initial_photometric_eskf_cost,final_photometric_eskf_cost,"
             "candidate_total_cost,candidate_geometric_cost,"
             "candidate_photometric_cost,final_cost_at_restored_state,"
             "exposure_gain,exposure_bias\n";
  summary << result.image_id << ',' << result.lio_frame << ','
          << result.attempted << ',' << result.applied << ',' << result.shadow
          << ',' << result.rolled_back << ',' << result.accepted << ",\""
          << result.reason << "\"," << result.total_observations << ','
          << result.accepted_observations << ','
          << result.valid_projection_observations << ','
          << result.nis_rejected_observations << ',' << result.pose_rank << ','
          << result.eskf_iterations << ','
          << result.initial_cost << ',' << result.final_cost << ','
          << result.initial_innovation_nis << ',' << result.initial_joint_nis
          << ',' << result.rotation_delta_deg << ',' << result.position_delta_m << ','
          << result.velocity_delta_mps << ','
          << result.covariance_trace_before << ','
          << result.covariance_trace_after << ','
          << result.photometric_candidate_patches << ','
          << result.photometric_accepted_patches << ','
          << result.photometric_rejected_patches << ','
          << result.photometric_budget_skipped << ','
          << result.photometric_samples << ','
          << result.initial_geometric_cost << ','
          << result.initial_photometric_cost << ',' << result.initial_total_cost
          << ',' << result.final_geometric_cost << ','
          << result.final_photometric_cost << ',' << result.final_total_cost
          << ',' << result.initial_photometric_eskf_cost << ','
          << result.final_photometric_eskf_cost << ','
          << result.candidate_total_cost << ','
          << result.candidate_geometric_cost << ','
          << result.candidate_photometric_cost << ','
          << result.final_cost_at_restored_state << ','
          << result.exposure.gain << ',' << result.exposure.bias << '\n';

  const auto vector_cell = [](const auto& values) {
    std::ostringstream out;
    out << std::setprecision(17) << '"';
    for (int i = 0; i < values.size(); ++i) {
      if (i) out << ';';
      out << values[i];
    }
    out << '"';
    return out.str();
  };
  const auto matrix_cell = [](const auto& values) {
    std::ostringstream out;
    out << std::setprecision(17) << '"';
    for (int c = 0; c < values.cols(); ++c) {
      for (int r = 0; r < values.rows(); ++r) {
        if (r || c) out << ';';
        out << values(r, c);
      }
    }
    out << '"';
    return out.str();
  };

  states << "stage,x18,P18_colmajor\n";
  states << "before," << vector_cell(result.state_before) << ','
         << matrix_cell(result.P_before) << '\n';
  states << "after," << vector_cell(result.state_after) << ','
         << matrix_cell(result.P_after) << '\n';

  observations << std::setprecision(17)
               << "image_id,observation_id,anchor_id,map_epoch,source,"
                  "p_w_x,p_w_y,p_w_z,u_observed,v_observed,u_pred,v_pred,"
                  "depth,r_u,r_v,mahalanobis_sq,innovation_nis,"
                  "H2x18_colmajor,R2x2_colmajor\n";
  for (const auto& obs : result.initial_observations) {
    observations << result.image_id << ',' << obs.source.observation_id << ','
                 << obs.source.anchor_id << ',' << obs.source.map_epoch << ','
                 << obs.source.anchor_source << ',' << obs.source.p_w.x() << ','
                 << obs.source.p_w.y() << ',' << obs.source.p_w.z() << ','
                 << obs.source.uv_observed.x() << ','
                 << obs.source.uv_observed.y() << ',' << obs.projection.uv.x()
                 << ',' << obs.projection.uv.y() << ','
                 << obs.projection.p_c.z() << ',' << obs.r.x() << ','
                 << obs.r.y() << ',' << obs.mahalanobis_sq << ','
                 << obs.innovation_nis << ','
                 << matrix_cell(obs.H) << ',' << matrix_cell(obs.R) << '\n';
  }

  photometry << std::setprecision(17)
             << "image_id,lio_frame,anchor_id,source_frame,map_epoch,"
                "p_w_x,p_w_y,p_w_z,accepted,rejection_reason,sample_count,"
                "reference_mean,current_mean,rms,gradient_mean,"
                "sum_innovation_nis\n";
  for (const auto& patch : result.photometric_audit) {
    double nis = 0.0;
    for (const auto& sample : patch.samples) nis += sample.innovation_nis;
    photometry << result.image_id << ',' << result.lio_frame << ','
               << patch.anchor_id << ',' << patch.source_frame << ','
               << patch.map_epoch << ',' << patch.p_w.x() << ','
               << patch.p_w.y() << ',' << patch.p_w.z() << ','
               << (patch.valid ? 1 : 0) << ",\"" << patch.rejection_reason
               << "\"," << patch.samples.size() << ',' << patch.reference_mean
               << ',' << patch.current_mean << ',' << patch.rms << ','
               << patch.gradient_mean << ',' << nis << '\n';
  }

  const auto write_number = [](std::ofstream& out, double value) {
    if (std::isfinite(value)) {
      out << value;
    }
  };
  const std::string sample_header =
      "image_id,lio_frame,anchor_id,source_frame,map_epoch,"
      "observation_index,patch_index,sample_index,patch_sample_index,"
      "holdout,offset_u,offset_v,p_w_x,p_w_y,p_w_z,reference_gray,"
      "before_u,before_v,before_depth,before_center_valid,before_valid,"
      "before_reason,before_current_gray,before_residual,"
      "after_u,after_v,after_depth,after_center_valid,after_valid,"
      "after_reason,after_current_gray,after_residual,after_state,"
      "before_patch_valid,before_patch_rejection_reason,"
      "after_patch_valid,after_patch_rejection_reason\n";
  const auto write_sample = [&](std::ofstream& out,
                                const PhotometricSampleRecord& row,
                                bool holdout_row) {
    out << result.image_id << ',' << result.lio_frame << ',' << row.anchor_id
        << ',' << row.source_frame << ',' << row.map_epoch << ','
        << row.observation_index << ',' << row.patch_index << ','
        << row.sample_index << ',' << row.sample_index << ','
        << (holdout_row ? 1 : 0) << ',';
    write_number(out, row.offset.x());
    out << ',';
    write_number(out, row.offset.y());
    out << ',';
    write_number(out, row.p_w.x());
    out << ',';
    write_number(out, row.p_w.y());
    out << ',';
    write_number(out, row.p_w.z());
    out << ',';
    write_number(out, row.reference);
    const char* names[2] = {"before", "after"};
    const PhotometricSampleStageAudit* stages[2] = {&row.before, &row.after};
    for (int i = 0; i < 2; ++i) {
      const auto& stage = *stages[i];
      out << ',';
      if (std::isfinite(stage.uv.x())) write_number(out, stage.uv.x());
      out << ',';
      if (std::isfinite(stage.uv.y())) write_number(out, stage.uv.y());
      out << ',';
      write_number(out, stage.depth);
      out << ',' << stage.center_valid << ',' << stage.valid << ",\""
          << stage.rejection_reason << "\",";
      write_number(out, stage.current);
      out << ',';
      write_number(out, stage.residual);
      (void)names[i];
    }
    out << ",\"" << row.after_state << "\"," << row.before_patch_valid
        << ",\"" << row.before_patch_rejection_reason << "\","
        << row.after_patch_valid << ",\""
        << row.after_patch_rejection_reason << "\"\n";
  };

  photo_samples << std::setprecision(17) << sample_header;
  for (const auto& row : result.photometric_sample_audit) {
    write_sample(photo_samples, row, false);
  }
  holdout_samples << std::setprecision(17) << sample_header;
  for (const auto& patch : result.holdout.patches) {
    for (const auto& before_row : patch.before_samples) {
      PhotometricSampleRecord merged = before_row;
      for (const auto& after_row : patch.after_samples) {
        if (after_row.sample_index == before_row.sample_index) {
          merged.after = after_row.after;
          merged.after_patch_valid = after_row.after_patch_valid;
          merged.after_patch_rejection_reason =
              after_row.after_patch_rejection_reason;
          merged.after_state = after_row.after_state;
          break;
        }
      }
      write_sample(holdout_samples, merged, true);
    }
  }

  summary.flush();
  states.flush();
  observations.flush();
  photometry.flush();
  holdout.flush();
  photo_samples.flush();
  holdout_samples.flush();
  if (!summary.good() || !states.good() || !observations.good() ||
      !photometry.good() || !holdout.good() || !photo_samples.good() ||
      !holdout_samples.good()) {
    error = "failed while writing audit CSV files";
    return false;
  }
  return true;
}

}  // namespace superlivo_b_lite
