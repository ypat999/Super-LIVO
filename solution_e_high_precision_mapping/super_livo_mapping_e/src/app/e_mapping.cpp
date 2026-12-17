#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <nlohmann/json.hpp>

#include "super_livo_mapping_e/calibration/calibration_refiner.hpp"
#include "super_livo_mapping_e/common/se3.hpp"
#include "super_livo_mapping_e/data/dataset_reader.hpp"
#include "super_livo_mapping_e/data/synthetic_dataset.hpp"
#include "super_livo_mapping_e/evaluation/experiment.hpp"
#include "super_livo_mapping_e/frontend/metric_depth_prior.hpp"
#include "super_livo_mapping_e/frontend/visual_tracker.hpp"
#include "super_livo_mapping_e/map/local_plane_map.hpp"
#include "super_livo_mapping_e/optimizer/frozen_ba_input.hpp"
#include "super_livo_mapping_e/optimizer/local_bundle_adjuster.hpp"
#include "super_livo_mapping_e/optimizer/pose_graph_optimizer.hpp"
#include "super_livo_mapping_e/reconstruction/color_provenance.hpp"
#include "super_livo_mapping_e/reconstruction/multi_view_color.hpp"
#include "super_livo_mapping_e/reconstruction/optimized_deskew.hpp"
#include "super_livo_mapping_e/trajectory/trajectory_evaluator.hpp"

namespace fs = std::filesystem;
using namespace super_livo_mapping_e;

namespace {

struct Cli {
  std::string command;
  std::string bag;
  std::string config;
  std::string calibration;
  std::string trajectory;
  std::string reference_trajectory;
  bool reference_trajectory_lidar_origin{false};
  std::string output = "/home/ywj/slam_data/output/e_20261214";
  std::string dataset = "synthetic";
  std::string run = "r1";
  std::string initial_trajectory;
  std::string optimized_trajectory;
  std::string optimized_pcd;
  std::string scan_id_map;
  std::string frozen_input;
  std::string save_frozen;
  std::string variants;
  std::string keyframe_times;
  std::string holdout_times;
  std::string scan_id;
  int max_scans{15};
  int keyframes{8};
  int max_iterations{0};
  int min_train_observations{0};
  double lidar_sigma_scale{0.0};
  double reprojection_sigma{0.0};
  double start{0.0};
  double duration{20.0};
  double perturb_trans{0.03};
  double perturb_rot_deg{0.5};
  bool load_images{false};
  bool no_visual{false};
  bool no_lidar{false};
  bool visual{false};
  bool photometric{false};
  bool metric_depth_prior{false};
  bool imu{false};
  bool color{false};
  bool no_export_pcd{false};
  bool no_undistort{false};
  bool frozen_ablation{false};
  bool freeze_landmarks{false};
  bool freeze_poses{false};
  bool continuous_lidar{false};
  int min_visual_kf_obs{0};
  int min_lidar_kf_obs{0};
  double initial_pose_prior_sigma{0.0};
  bool snap_keyframes_to_images{false};
  bool tum_lidar_origin{false};
};

void usage() {
  std::cout <<
      "Usage: e_mapping <audit|optimize|reconstruct|synthetic> [options]\n"
      "  --bag PATH             rosbag2 directory\n"
      "  --config PATH          mapping_e YAML\n"
      "  --calibration PATH     FL2-style calibration YAML\n"
      "  --trajectory PATH      initial TUM (IMU origin by default)\n"
      "  --tum-lidar-origin     input TUM stores LiDAR-origin poses\n"
      "  --reference-trajectory PATH  independent map-building TUM; query poses stay --trajectory\n"
      "  --reference-tum-lidar-origin  reference TUM stores LiDAR-origin poses\n"
      "  --output ROOT          output root\n"
      "  --dataset NAME         dataset name for run directory\n"
      "  --run ID               run identifier\n"
      "  --max-scans N          deterministic first N scans (0=all)\n"
      "  --keyframes N          keyframe count / synthetic frames\n"
      "  --keyframe-times PATH  optional explicit KF timestamps, one per line\n"
      "  --holdout-times PATH   optional explicit evaluation-only image timestamps\n"
      "  --start S --duration S relative bag time window\n"
      "  --perturb-trans M --perturb-rot-deg DEG  synthetic recovery perturbation\n"
      "  --load-images          decode images for coloring/photometric diagnostics\n"
      "  --no-visual --no-lidar factor ablations\n"
      "  --color                multi-view color if images loaded\n"
      "  --no-export-pcd         diagnostics only; default exports full PCD maps\n"
      "  --frozen-ablation       run lidar/visual/IMU switches on one frozen observation set\n"
      "  --frozen-input PATH     replay a saved BaInput snapshot without bag/KLT/plane association\n"
      "  --save-frozen PATH      save complete front-end BaInput for later deterministic replay\n"
      "  --variants LIST         comma list: lidar,visual,lidar_visual,lidar_visual_imu,default\n"
      "  --metric-depth-prior    enable saved one-dimensional LiDAR depth priors\n"
      "  --freeze-landmarks      keep initial visual landmark positions\n"
      "  --freeze-poses          keep all keyframe poses at initial values\n"
      "  --continuous-lidar      interpolate KF corrections at point timestamps (experimental)\n"
      "  --min-visual-kf-obs N   skip visual factors for KFs with fewer accepted train obs\n"
      "  --min-lidar-kf-obs N    hold KFs with fewer LiDAR train obs at their initial pose\n"
      "  --initial-pose-prior-sigma M  weak prior around supplied KF positions; 0 disables (experimental)\n"
      "  --min-train-observations N  short tracks excluded from BA only; evaluation unchanged\n"
      "  --initial PATH --optimized PATH  reconstruct-only TUM inputs\n"
      "  --optimized-pcd PATH      replace optimized XYZ by exact source-ID match\n"
      "  --scan-id-map PATH        optional JSON {\"global_scan_id\": local_scan_id}\n";
}

Cli parse(int argc, char** argv) {
  Cli c;
  if (argc > 1) c.command = argv[1];
  auto need = [&](int& i) -> std::string {
    if (i + 1 >= argc) throw std::runtime_error("Missing value for " + std::string(argv[i]));
    return argv[++i];
  };
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--bag") c.bag = need(i);
    else if (a == "--config") c.config = need(i);
    else if (a == "--calibration") c.calibration = need(i);
    else if (a == "--trajectory") c.trajectory = need(i);
    else if (a == "--reference-trajectory") c.reference_trajectory = need(i);
    else if (a == "--output") c.output = need(i);
    else if (a == "--dataset") c.dataset = need(i);
    else if (a == "--run") c.run = need(i);
    else if (a == "--max-scans") c.max_scans = std::stoi(need(i));
    else if (a == "--keyframes") c.keyframes = std::stoi(need(i));
    else if (a == "--max-iterations") c.max_iterations = std::stoi(need(i));
    else if (a == "--min-train-observations") c.min_train_observations = std::stoi(need(i));
    else if (a == "--lidar-sigma-scale") c.lidar_sigma_scale = std::stod(need(i));
    else if (a == "--reprojection-sigma") c.reprojection_sigma = std::stod(need(i));
    else if (a == "--keyframe-times") c.keyframe_times = need(i);
    else if (a == "--holdout-times") c.holdout_times = need(i);
    else if (a == "--start") c.start = std::stod(need(i));
    else if (a == "--duration") c.duration = std::stod(need(i));
    else if (a == "--perturb-trans") c.perturb_trans = std::stod(need(i));
    else if (a == "--perturb-rot-deg") c.perturb_rot_deg = std::stod(need(i));
    else if (a == "--initial") c.initial_trajectory = need(i);
    else if (a == "--optimized") c.optimized_trajectory = need(i);
    else if (a == "--optimized-pcd") c.optimized_pcd = need(i);
    else if (a == "--scan-id-map") c.scan_id_map = need(i);
    else if (a == "--frozen-input") c.frozen_input = need(i);
    else if (a == "--save-frozen") c.save_frozen = need(i);
    else if (a == "--variants") c.variants = need(i);
    else if (a == "--scan-id") c.scan_id = need(i);
    else if (a == "--load-images") c.load_images = true;
    else if (a == "--no-visual") c.no_visual = true;
    else if (a == "--no-lidar") c.no_lidar = true;
    else if (a == "--visual") c.visual = true;
    else if (a == "--photometric") c.photometric = true;
    else if (a == "--metric-depth-prior") c.metric_depth_prior = true;
    else if (a == "--imu") c.imu = true;
    else if (a == "--color") c.color = true;
    else if (a == "--no-export-pcd") c.no_export_pcd = true;
    else if (a == "--frozen-ablation") c.frozen_ablation = true;
    else if (a == "--freeze-landmarks") c.freeze_landmarks = true;
    else if (a == "--freeze-poses") c.freeze_poses = true;
    else if (a == "--continuous-lidar") c.continuous_lidar = true;
    else if (a == "--min-visual-kf-obs") c.min_visual_kf_obs = std::max(0, std::stoi(need(i)));
    else if (a == "--min-lidar-kf-obs") c.min_lidar_kf_obs = std::max(0, std::stoi(need(i)));
    else if (a == "--initial-pose-prior-sigma") c.initial_pose_prior_sigma = std::max(0.0, std::stod(need(i)));
    else if (a == "--no-undistort") c.no_undistort = true;
    else if (a == "--snap-keyframes-to-images") c.snap_keyframes_to_images = true;
    else if (a == "--tum-lidar-origin") c.tum_lidar_origin = true;
    else if (a == "--reference-tum-lidar-origin") c.reference_trajectory_lidar_origin = true;
    else if (a == "--help" || a == "-h") usage();
    else throw std::runtime_error("Unknown option: " + a);
  }
  return c;
}

void applyCliOverrides(const Cli& cli, MappingConfig* config) {
  if (!cli.calibration.empty()) config->calibration_yaml = cli.calibration;
  if (cli.no_visual) config->optimization.use_visual = false;
  if (cli.no_lidar) config->optimization.use_lidar = false;
  if (cli.visual) config->optimization.use_visual = true;
  if (cli.photometric) {
    config->optimization.use_visual = true;
    config->optimization.use_photometric = true;
  }
  if (cli.imu) config->optimization.use_imu = true;
  config->optimization.num_threads = 1;
  if (cli.max_iterations > 0) config->optimization.max_iterations = cli.max_iterations;
  if (cli.lidar_sigma_scale > 0.0)
    config->optimization.lidar_sigma_scale = cli.lidar_sigma_scale;
  if (cli.reprojection_sigma > 0.0)
    config->optimization.reprojection_sigma_px = cli.reprojection_sigma;
  if (cli.metric_depth_prior) {
    config->optimization.use_visual = true;
    config->optimization.use_metric_depth_prior = true;
  }
  if (cli.freeze_landmarks) config->optimization.optimize_visual_landmarks = false;
  if (cli.freeze_poses) config->optimization.fix_keyframe_poses = true;
  if (cli.continuous_lidar) config->optimization.continuous_lidar_correction = true;
  if (cli.min_visual_kf_obs > 0)
    config->optimization.min_visual_kf_observations = cli.min_visual_kf_obs;
  if (cli.min_lidar_kf_obs > 0)
    config->optimization.min_lidar_kf_observations = cli.min_lidar_kf_obs;
  if (cli.initial_pose_prior_sigma > 0.0)
    config->optimization.initial_pose_prior_sigma_m = cli.initial_pose_prior_sigma;
  config->reconstruction.color = cli.color;
}

MappingConfig configFromCli(const Cli& cli) {
  MappingConfig config = loadConfig(cli.config);
  applyCliOverrides(cli, &config);
  return config;
}

DatasetReadOptions readOptions(const Cli& cli) {
  DatasetReadOptions o;
  o.load_images = cli.load_images || cli.color || cli.visual || cli.frozen_ablation;
  o.max_scans = cli.max_scans > 0 ? static_cast<std::size_t>(cli.max_scans) : 0;
  o.start_s = cli.start;
  o.duration_s = cli.duration;
  o.enable_time_filter = cli.duration > 0.0;
  return o;
}

void exportCloudsPrepared(const std::string& run_dir, const Dataset& dataset,
                          const TrajectoryEvaluator& initial,
                          const TrajectoryEvaluator& optimized,
                          const Calibration& cal, const MappingConfig& config,
                          bool do_color, ReconstructReport initial_report,
                          ReconstructReport optimized_report,
                          std::vector<WorldPoint> initial_points,
                          std::vector<WorldPoint> optimized_points,
                          const std::string& geometry_source,
                          const ExternalPcdApplyReport* external_report = nullptr) {
  const std::string maps = run_dir + "/maps";
  fs::create_directories(maps);
  if (do_color && !dataset.cameras.empty()) {
    TrajectoryEvaluator opt_copy = optimized;
    ColorPassOptions primary_pass;
    primary_pass.requested_time_window_only =
        config.reconstruction.color_fill_candidate_time_window_s > 0.0;
    ColorReport cr = colorizePoints(&optimized_points, dataset.cameras, opt_copy, cal,
                                    config.reconstruction, nullptr, primary_pass);
    const ColorReport primary_cr = cr;
    ColorReport fill_cr;
    std::uint64_t filled_from_wide_window = 0;
    if (config.reconstruction.color_fill_candidate_time_window_s > 0.0 &&
        config.reconstruction.color_fill_candidate_time_window_s !=
            config.reconstruction.color_candidate_time_window_s) {
      std::vector<std::size_t> missing_indices;
      missing_indices.reserve(optimized_points.size() - primary_cr.colored);
      std::vector<WorldPoint> missing;
      missing.reserve(optimized_points.size() - primary_cr.colored);
      for (std::size_t i = 0; i < optimized_points.size(); ++i) {
        if (!optimized_points[i].has_color) {
          missing_indices.push_back(i);
          missing.push_back(optimized_points[i]);
        }
      }
      ReconstructionConfig fill_config = config.reconstruction;
      fill_config.color_candidate_time_window_s =
          config.reconstruction.color_fill_candidate_time_window_s;
      fill_cr = colorizePoints(&missing, dataset.cameras, opt_copy, cal, fill_config,
                               &optimized_points);
      for (std::size_t i = 0; i < missing.size(); ++i) {
        if (!missing[i].has_color) continue;
        WorldPoint& destination = optimized_points[missing_indices[i]];
        destination.r = missing[i].r;
        destination.g = missing[i].g;
        destination.b = missing[i].b;
        destination.has_color = true;
        destination.selected_camera_index = missing[i].selected_camera_index;
        destination.selected_frame_id = missing[i].selected_frame_id;
        destination.selected_image_stamp = missing[i].selected_image_stamp;
        destination.selected_u = missing[i].selected_u;
        destination.selected_v = missing[i].selected_v;
        destination.selected_depth_m = missing[i].selected_depth_m;
        destination.selected_score = missing[i].selected_score;
        destination.selection_path = missing[i].selection_path;
        ++filled_from_wide_window;
      }
      cr.points = optimized_points.size();
      cr.colored = primary_cr.colored + filled_from_wide_window;
      cr.candidates = primary_cr.candidates + fill_cr.candidates;
      cr.rejected_outside = primary_cr.rejected_outside + fill_cr.rejected_outside;
      cr.rejected_depth = primary_cr.rejected_depth + fill_cr.rejected_depth;
      cr.rejected_occlusion = primary_cr.rejected_occlusion + fill_cr.rejected_occlusion;
      cr.rejected_edge = primary_cr.rejected_edge + fill_cr.rejected_edge;
      cr.rejected_quality = primary_cr.rejected_quality + fill_cr.rejected_quality;
      cr.rejected_overexposure = primary_cr.rejected_overexposure + fill_cr.rejected_overexposure;
      cr.rejected_underexposure = primary_cr.rejected_underexposure + fill_cr.rejected_underexposure;
      cr.occlusion_supported_candidate_views =
          primary_cr.occlusion_supported_candidate_views + fill_cr.occlusion_supported_candidate_views;
      cr.occlusion_unsupported_candidate_views =
          primary_cr.occlusion_unsupported_candidate_views + fill_cr.occlusion_unsupported_candidate_views;
      cr.highlight_fallback_colored =
          primary_cr.highlight_fallback_colored + fill_cr.highlight_fallback_colored;
      cr.fallback_edge_colored = primary_cr.fallback_edge_colored + fill_cr.fallback_edge_colored;
      cr.fallback_overexposed_colored =
          primary_cr.fallback_overexposed_colored + fill_cr.fallback_overexposed_colored;
      cr.fallback_underexposed_colored =
          primary_cr.fallback_underexposed_colored + fill_cr.fallback_underexposed_colored;
      cr.consensus_medoid_colored =
          primary_cr.consensus_medoid_colored + fill_cr.consensus_medoid_colored;
      cr.conflict_eligible_points =
          primary_cr.conflict_eligible_points + fill_cr.conflict_eligible_points;
      cr.conflict_triggered_points =
          primary_cr.conflict_triggered_points + fill_cr.conflict_triggered_points;
      cr.conflict_corrected_points =
          primary_cr.conflict_corrected_points + fill_cr.conflict_corrected_points;
    }
    nlohmann::json j;
    j["points"] = cr.points;
    j["colored"] = cr.colored;
    j["candidates"] = cr.candidates;
    j["mean_views"] = cr.mean_views;
    j["rejected_outside_or_behind_candidate_views"] = cr.rejected_outside;
    j["rejected_depth_candidate_views"] = cr.rejected_depth;
    j["rejected_occlusion_candidate_views"] = cr.rejected_occlusion;
    j["occlusion_supported_candidate_views"] = cr.occlusion_supported_candidate_views;
    j["occlusion_unsupported_candidate_views"] = cr.occlusion_unsupported_candidate_views;
    j["rejected_edge_candidate_views"] = cr.rejected_edge;
    j["rejected_incidence_candidate_views"] = cr.rejected_quality;
    j["rejected_overexposure_candidate_views"] = cr.rejected_overexposure;
    j["rejected_underexposure_candidate_views"] = cr.rejected_underexposure;
    const ColorReport& final_uncolored_report = filled_from_wide_window > 0 ||
        config.reconstruction.color_fill_candidate_time_window_s > 0.0 ? fill_cr : cr;
    j["uncolored_final_points"] = {
        {"no_posed_image_in_time_window", final_uncolored_report.uncolored_no_pose_or_image},
        {"behind_or_invalid_projection_only", final_uncolored_report.uncolored_behind_or_invalid_projection},
        {"outside_without_depth_or_incidence_rejection", final_uncolored_report.uncolored_outside_no_depth},
        {"depth_rejected_without_incidence_rejection", final_uncolored_report.uncolored_depth_no_in_frame},
        {"in_frame_incidence_rejected", final_uncolored_report.uncolored_in_frame_incidence}};
    j["primary_colored"] = primary_cr.colored;
    j["primary_mean_views"] = primary_cr.mean_views;
    j["wide_window_fill_candidates"] =
        config.reconstruction.color_fill_candidate_time_window_s;
    j["newly_colored_by_fill_pass"] = filled_from_wide_window;
    j["final_uncolored"] = cr.points - cr.colored;
    j["fill_pass_input_uncolored"] = fill_cr.points;
    j["fill_pass_colored"] = fill_cr.colored;
    j["fill_pass_candidates"] = fill_cr.candidates;
    j["fill_pass_mean_views"] = fill_cr.mean_views;
    j["highlight_or_edge_fallback_colored"] = cr.highlight_fallback_colored;
    j["fallback_edge_colored"] = cr.fallback_edge_colored;
    j["fallback_overexposed_colored"] = cr.fallback_overexposed_colored;
    j["fallback_underexposed_colored"] = cr.fallback_underexposed_colored;
    j["consensus_medoid_selected"] = cr.consensus_medoid_colored;
    j["conflict_eligible_points"] = cr.conflict_eligible_points;
    j["conflict_triggered_points"] = cr.conflict_triggered_points;
    j["conflict_corrected_points"] = cr.conflict_corrected_points;
    j["mean_best_to_channel_median_rgb_distance_primary"] =
        primary_cr.mean_best_median_distance_rgb;
    j["mean_best_to_channel_median_rgb_distance_fill"] =
        fill_cr.mean_best_median_distance_rgb;
    j["selection_mode"] = config.reconstruction.color_selection;
    j["max_normal_views"] = config.reconstruction.color_max_views;
    j["consensus_min_views"] = config.reconstruction.color_consensus_min_views;
    j["conflict_distance_rgb"] = config.reconstruction.color_conflict_distance_rgb;
    j["incidence_min_cos"] = config.reconstruction.color_incidence_min_cos;
    j["selection"] = "normal views only for primary selection; medoid_conflict preserves the best real view unless the best-to-median RGB distance exceeds the configured gate with enough views; rejected views are fallback-only";
    j["candidate_time_window_s"] = config.reconstruction.color_candidate_time_window_s;
    j["image_pre_context_s"] = config.reconstruction.color_image_pre_context_s;
    j["image_post_context_s"] = config.reconstruction.color_image_post_context_s;
    j["loaded_images"] = dataset.cameras.size();
    j["candidate_selection"] = config.reconstruction.color_candidate_time_window_s > 0.0
                                   ? "images within point timestamp +/- configured window"
                                   : "all loaded images";
    j["occlusion_verified"] = false;
    j["occlusion_experimental_enabled"] =
        config.reconstruction.color_occlusion_check &&
        config.reconstruction.color_occlusion_margin_m > 0.0;
    j["occlusion_margin_m"] = config.reconstruction.color_occlusion_margin_m;
    j["occlusion_local_window_s"] = config.reconstruction.color_occlusion_local_window_s;
    j["occlusion_note"] = j["occlusion_experimental_enabled"].get<bool>()
        ? "Experimental local-time LiDAR 3x3 minimum-depth rejection; unsupported pixels are retained. Not global occlusion truth, especially for moving/transparent objects"
        : "No geometric visibility rejection; image gradient rejection is not occlusion checking";
    writeJson(run_dir + "/evaluation/color_metrics.json", j.dump(2) + "\n");
  }
  std::string err;
  const std::string initial_path = maps + "/initial_geometry.pcd";
  const std::string optimized_path = maps + "/optimized_geometry.pcd";
  const std::string colored_path = maps + "/colored_map.pcd";
  if (!writeSourcePcd(initial_path, initial_points, false, &err)) throw std::runtime_error(err);
  if (!writeSourcePcd(optimized_path, optimized_points, false, &err)) throw std::runtime_error(err);
  if (do_color && !optimized_points.empty()) {
    if (!writeSourcePcd(colored_path, optimized_points, true, &err)) throw std::runtime_error(err);
    const auto provenance = writeColorProvenance(
        maps + "/color_provenance.bin", maps + "/color_provenance.json",
        optimized_points, dataset.cameras);
    writeJson(run_dir + "/evaluation/color_provenance_summary.json",
              nlohmann::json{{"schema", "super_livo_mapping_e/color_provenance/v1"},
                             {"records", provenance.records},
                             {"colored", provenance.colored},
                             {"missing_or_inconsistent_view", provenance.missing_view},
                             {"binary", maps + "/color_provenance.bin"},
                             {"metadata", maps + "/color_provenance.json"}}.dump(2) + "\n");
  }
  nlohmann::json j;
  j["initial"] = {{"input_points", initial_report.input_points},
                  {"output_points", initial_report.output_points},
                  {"skipped_missing_pose", initial_report.skipped_missing_pose},
                  {"skipped_before_start", initial_report.skipped_before_start},
                  {"skipped_after_end", initial_report.skipped_after_end},
                  {"skipped_gap", initial_report.skipped_gap},
                  {"skipped_nonfinite", initial_report.skipped_nonfinite},
                  {"skipped_range", initial_report.skipped_range},
                  {"trajectory_version", initial_report.trajectory_version},
                  {"validation", validateSourcePcd(initial_path).ok}};
  j["optimized"] = {{"input_points", optimized_report.input_points},
                    {"output_points", optimized_report.output_points},
                    {"skipped_missing_pose", optimized_report.skipped_missing_pose},
                    {"skipped_before_start", optimized_report.skipped_before_start},
                    {"skipped_after_end", optimized_report.skipped_after_end},
                    {"skipped_gap", optimized_report.skipped_gap},
                    {"skipped_nonfinite", optimized_report.skipped_nonfinite},
                    {"skipped_range", optimized_report.skipped_range},
                    {"trajectory_version", optimized_report.trajectory_version},
                    {"validation", validateSourcePcd(optimized_path).ok}};
  const auto delta = compareSourcePointPositions(initial_points, optimized_points);
  j["same_source_displacement"] = {
      {"initial_points", delta.initial_points},
      {"optimized_points", delta.optimized_points},
      {"common_points", delta.common_points},
      {"initial_only", delta.initial_only},
      {"optimized_only", delta.optimized_only},
      {"timestamp_mismatches", delta.timestamp_mismatches},
      {"same_source_set", delta.same_source_set},
      {"mean_m", delta.displacement_mean_m},
      {"rmse_m", delta.displacement_rmse_m},
      {"median_m", delta.displacement_median_m},
      {"p95_m", delta.displacement_p95_m},
      {"p99_m", delta.displacement_p99_m},
      {"max_m", delta.displacement_max_m},
      {"interpretation", "World-position change from applied trajectory corrections; not accuracy"},
  };
  j["geometry_source"] = geometry_source;
  if (external_report != nullptr) {
    j["external_optimized_pcd"] = {
        {"path", external_report->path},
        {"source_points", external_report->source_points},
        {"external_points", external_report->external_points},
        {"matched_points", external_report->matched_points},
        {"remapped_scan_id_rows", external_report->remapped_scan_ids},
        {"scan_id_remap_enabled", external_report->scan_id_remap_enabled},
        {"timestamp_tolerance_s", external_report->timestamp_tolerance_s},
        {"matching_keys", {"scan_id", "point_id", "timestamp"}},
        {"all_or_nothing_validation", true},
        {"xyz_precision", "binary float32 source values copied to float32 PCD output"},
    };
  }
  j["output_contract"] = {{"rgb_voxel_size", 0.0}, {"voxel_downsample", 0.0},
                          {"spatial_dedup", false}};
  writeJson(run_dir + "/evaluation/pcd_validation.json", j.dump(2) + "\n");
  std::cout << "PCD initial=" << initial_path << " points=" << initial_points.size() << "\n"
            << "PCD optimized=" << optimized_path << " points=" << optimized_points.size() << "\n";
}

void exportClouds(const std::string& run_dir, const Dataset& dataset,
                  const TrajectoryEvaluator& initial,
                  const TrajectoryEvaluator& optimized,
                  const Calibration& cal, const MappingConfig& config,
                  bool do_color) {
  ReconstructReport initial_report, optimized_report;
  auto initial_points = reconstructWorldPoints(dataset.scans, initial, cal,
                                                config.reconstruction, &initial_report);
  auto optimized_points = reconstructWorldPoints(dataset.scans, optimized, cal,
                                                  config.reconstruction, &optimized_report);
  exportCloudsPrepared(run_dir, dataset, initial, optimized, cal, config, do_color,
                       initial_report, optimized_report, std::move(initial_points),
                       std::move(optimized_points), "trajectory reconstruction");
}

ExternalPcdApplyReport exportCloudsExternalPcd(
    const std::string& run_dir, const Dataset& dataset,
    const TrajectoryEvaluator& initial, const TrajectoryEvaluator& optimized,
    const Calibration& cal, const MappingConfig& config, bool do_color,
    const std::string& external_pcd,
    const std::unordered_map<std::uint32_t, std::uint32_t>& scan_id_map) {
  ReconstructReport initial_report, optimized_report;
  auto initial_points = reconstructWorldPoints(dataset.scans, initial, cal,
                                                config.reconstruction, &initial_report);
  auto optimized_points = reconstructWorldPoints(dataset.scans, optimized, cal,
                                                  config.reconstruction, &optimized_report);
  ExternalPcdApplyReport external_report =
      applyExternalSourcePcd(external_pcd, &optimized_points, scan_id_map);
  exportCloudsPrepared(run_dir, dataset, initial, optimized, cal, config, do_color,
                       initial_report, optimized_report, std::move(initial_points),
                       std::move(optimized_points), external_pcd, &external_report);
  return external_report;
}

std::unordered_map<std::uint32_t, std::uint32_t> readScanIdMap(const std::string& path) {
  if (path.empty()) return {};
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open --scan-id-map: " + path);
  const nlohmann::json json = nlohmann::json::parse(input);
  const nlohmann::json* mapping = &json;
  if (json.is_object() && json.contains("scan_id_map")) mapping = &json["scan_id_map"];
  if (!mapping->is_object())
    throw std::runtime_error("--scan-id-map must be a JSON object of global_id: local_id");
  std::unordered_map<std::uint32_t, std::uint32_t> result;
  for (auto it = mapping->begin(); it != mapping->end(); ++it) {
    const long long global_id = std::stoll(it.key());
    if (!it.value().is_number_integer() || global_id < 0 || global_id > 0xffffffffLL)
      throw std::runtime_error("invalid global scan ID in --scan-id-map: " + it.key());
    const long long local_id = it.value().get<long long>();
    if (local_id < 0 || local_id > 0xffffffffLL)
      throw std::runtime_error("invalid local scan ID in --scan-id-map: " + it.key());
    if (!result.emplace(static_cast<std::uint32_t>(global_id),
                        static_cast<std::uint32_t>(local_id)).second)
      throw std::runtime_error("duplicate global scan ID in --scan-id-map: " + it.key());
  }
  return result;
}

int runAudit(const Cli& cli, const MappingConfig& config) {
  if (cli.bag.empty()) throw std::runtime_error("audit requires --bag");
  const std::string run = createRunDirectory(cli.output, cli.dataset, "e00_data_audit", cli.run);
  makeRunManifest(run, "RUNNING", "e00_data_audit", config);
  BagReadResult result = readRosbag(cli.bag, config, readOptions(cli));
  writeAudit(result, run + "/input_audit");
  makeRunManifest(run, result.all_topics_found ? "OK" : "INCOMPLETE", "e00_data_audit", config,
                  {cli.bag + "/metadata.yaml"});
  std::cout << "Audit written: " << run << "\n"
            << "messages=" << result.bag_messages << " scans=" << result.dataset.scans.size()
            << " imu=" << result.dataset.imu.size()
            << " cameras=" << result.dataset.cameras.size()
            << " issues=" << result.issues.size() << "\n";
  return result.all_topics_found ? 0 : 3;
}

BaInput buildBaInput(const Dataset& dataset, const std::vector<KeyFrameState>& states,
                     const TrajectoryEvaluator& dense_trajectory,
                     const Calibration& cal, const MappingConfig& config,
                     nlohmann::json* diagnostics = nullptr,
                     const TrajectoryEvaluator* map_trajectory = nullptr) {
  BaInput input;
  nlohmann::json scan_diagnostics = nlohmann::json::array();
  input.states = states;
  if (dataset.scans.empty() || states.empty()) return input;
  const TrajectoryEvaluator& trajectory = dense_trajectory;
  const TrajectoryEvaluator& reference_trajectory =
      map_trajectory == nullptr ? dense_trajectory : *map_trajectory;
  LocalPlaneMap map;
  map.setVoxelSize(0.20);
  // Build references from all scans at initial poses by default. For a strict
  // scan-level generalization split, only training scans enter the map; held-
  // out scans can then be evaluated without contributing planes either.
  const int train_parity = config.optimization.lidar_train_scan_parity;
  const int reference_parity = config.optimization.lidar_reference_scan_parity;
  const auto nearestKf = [&](const RawScan& scan) {
    return std::min_element(states.begin(), states.end(),
        [&](const KeyFrameState& a, const KeyFrameState& b) {
          return std::abs(a.stamp - scan.header_stamp) < std::abs(b.stamp - scan.header_stamp);
        });
  };
  for (const RawScan& scan : dataset.scans) {
    const int required_reference_parity =
        reference_parity == 0 || reference_parity == 1 ? reference_parity : train_parity;
    if (required_reference_parity == 0 || required_reference_parity == 1) {
      if (static_cast<int>(scan.scan_id % 2) != required_reference_parity) continue;
    }
    Pose3d T_wi;
    if (reference_trajectory.query(scan.header_stamp, &T_wi) == TrajectoryQueryStatus::kOk) {
      const auto nearest = nearestKf(scan);
      const KfId reference_kf = nearest == states.end() ? -1 : nearest->id;
      map.addScan(scan, reference_trajectory, cal.T_il, config.time, reference_kf);
    }
  }
  PlaneAssociationOptions po;
  po.voxel_size = map.voxelSize();
  po.min_reference_points = config.optimization.plane_min_points;
  po.max_point_to_plane_m = config.optimization.plane_max_distance_m;
  po.sigma_scale = std::max(1e-3, config.optimization.lidar_sigma_scale);
  po.point_stride = std::max(1, config.optimization.lidar_point_stride);
  po.neighborhood_voxels = config.optimization.plane_neighborhood_voxels;
  po.max_reference_points = config.optimization.plane_neighborhood_voxels > 0
                                 ? std::max(0, config.optimization.plane_neighbors)
                                 : 0;
  po.min_range_m = config.optimization.plane_min_range_m;
  po.exclude_same_keyframe_references =
      config.optimization.plane_exclude_same_kf_references;
  po.max_range_m = config.reconstruction.max_range_m;
  for (const RawScan& scan : dataset.scans) {
    auto nearest = nearestKf(scan);
    if (nearest == states.end() || std::abs(nearest->stamp - scan.header_stamp) > 0.6) continue;
    PlaneAssociationStats stats;
    auto obs = map.associate({scan}, trajectory, cal.T_il, config.time, nearest->id,
                             po, &stats);
    bool train_scan = train_parity != 0 && train_parity != 1
                          ? true
                          : static_cast<int>(scan.scan_id % 2) == train_parity;
    if (config.optimization.lidar_train_only_keyframe_span && states.size() >= 2) {
      train_scan = train_scan && scan.header_stamp >= states.front().stamp &&
                   scan.header_stamp <= states.back().stamp;
    }
    for (auto& o : obs) o.train = train_scan;
    const Pose3d T_wk = nearest->T_wi;
    for (auto& o : obs) {
      if (!o.has_reference_motion) {
        o.p_i_reference = T_wk.inverse() * trajectory.queryOrIdentity(o.point_stamp) *
                          (cal.T_il * o.p_l);
        o.has_reference_motion = true;
      } else {
        // LocalPlaneMap stored T_w_header^-1 p_w using its own scan header.
        // Re-express the point in the assigned keyframe, not necessarily the
        // scan header frame.
        const Pose3d T_wi_point = trajectory.queryOrIdentity(o.point_stamp);
        o.p_i_reference = T_wk.inverse() * T_wi_point * (cal.T_il * o.p_l);
      }
    }
    input.lidar_observations.insert(input.lidar_observations.end(), obs.begin(), obs.end());
    scan_diagnostics.push_back(nlohmann::json{
        {"scan_id", scan.scan_id}, {"header_stamp", scan.header_stamp},
        {"train", train_scan},
        {"reference_map_eligible", train_scan},
        {"assigned_kf", nearest->id},
        {"abs_header_to_kf_s", std::abs(nearest->stamp - scan.header_stamp)},
        {"candidate_points", stats.candidate_points},
        {"associated", stats.associated},
        {"rejected_nonfinite", stats.rejected_nonfinite},
        {"rejected_range", stats.rejected_range},
        {"rejected_neighbors", stats.rejected_neighbors},
        {"rejected_curvature", stats.rejected_curvature},
        {"rejected_distance", stats.rejected_distance},
        {"association_options", {
            {"point_stride", po.point_stride},
            {"neighborhood_voxels_effective", po.neighborhood_voxels},
            {"plane_neighbors_knn", po.max_reference_points},
            {"plane_neighbors_legacy_config_ignored", false},
            {"plane_min_range_m", po.min_range_m},
            {"min_reference_points", po.min_reference_points},
            {"exclude_same_keyframe_references", po.exclude_same_keyframe_references},
            {"max_point_to_plane_m", po.max_point_to_plane_m},
            {"min_range_m", po.min_range_m},
            {"max_range_m", po.max_range_m},
        }},
    });
  }
  if (diagnostics != nullptr) {
    (*diagnostics)["scans"] = std::move(scan_diagnostics);
    (*diagnostics)["scan_count"] = scan_diagnostics.size();
    (*diagnostics)["train_scan_parity"] = train_parity;
    (*diagnostics)["reference_map_semantics"] =
        train_parity == 0 || train_parity == 1
            ? "only training-parity scans contribute reference points; held-out scans are train=false"
            : po.exclude_same_keyframe_references
                ? "all scans contribute; each query excludes its own scan and assigned KF"
                : "all scans contribute reference points; each query excludes only its own scan";
  }
  return input;
}

int runSynthetic(const Cli& cli, const MappingConfig& config) {
  SyntheticOptions so;
  so.frames = std::max(3, cli.keyframes);
  so.visual_points = 60;
  SyntheticScene scene = makeSyntheticScene(so);
  Calibration cal;
  cal.camera = scene.camera;
  cal.updateDerived();
  MappingConfig cfg = config;
  cfg.optimization.use_visual = true;
  cfg.optimization.use_lidar = true;
  cfg.optimization.use_imu = false;  // synthetic IMU is tested separately
  cfg.optimization.max_iterations = 40;

  std::vector<KeyFrameState> perturbed = scene.truth;
  for (std::size_t k = 1; k < perturbed.size(); ++k) {
    const double a = static_cast<double>(k) / static_cast<double>(perturbed.size() - 1);
    const Vector3d dp = Vector3d(0.4, -0.25, 0.7) * cli.perturb_trans * a;
    const Vector3d dr = Vector3d(0.2, -0.1, 0.35) * cli.perturb_rot_deg * M_PI / 180.0 * a;
    perturbed[k].T_wi = applyWorldPerturbation(perturbed[k].T_wi,
        (Eigen::Matrix<double, 6, 1>() << dr, dp).finished());
  }
  BaInput initial;
  initial.states = perturbed;
  initial.landmarks = scene.landmarks;
  // Synthetic observations are exact in the camera frame, with identity T_ic.
  // Build simple planar lidar observations directly in each keyframe frame.
  for (std::size_t k = 1; k < perturbed.size(); ++k) {
    for (int j = 0; j < 100; ++j) {
      const double x = -2.0 + 4.0 * (j % 10) / 9.0;
      const double y = -1.5 + 3.0 * (j / 10) / 9.0;
      LidarObservation obs;
      obs.kf = perturbed[k].id;
      obs.p_l = Vector3d(x, y, 6.0);  // wall in IMU frame only at zero pose
      // Use truth to express the same world point and freeze it in the KF.
      obs.p_i_reference = scene.truth[k].T_wi.inverse() * Vector3d(x, y, 6.0);
      obs.has_reference_motion = true;
      obs.plane_normal = Vector3d(0, 0, -1);
      obs.plane_point = Vector3d(0, 0, 6);
      obs.sigma = 0.01;
      initial.lidar_observations.push_back(obs);
    }
  }
  BaInput optimized = initial;
  LocalBundleAdjuster adjuster;
  BaReport report = adjuster.optimize(cfg, cal, &optimized);
  const std::string run = createRunDirectory(cli.output, "synthetic", "e02_pose_recovery", cli.run);
  writeBaOutputs(run, initial, optimized, report, cal);
  if (!writeTum(run + "/trajectory/truth.tum", scene.truth) ||
      !writeTum(run + "/trajectory/initial.tum", initial.states) ||
      !writeTum(run + "/trajectory/optimized.tum", optimized.states)) {
    throw std::runtime_error("failed to write synthetic truth/initial/optimized TUM");
  }

  nlohmann::json metrics;
  double initial_rmse = 0, final_rmse = 0;
  double initial_rot_sq = 0, final_rot_sq = 0;
  nlohmann::json per_frame = nlohmann::json::array();
  for (std::size_t k = 0; k < scene.truth.size(); ++k) {
    const Vector3d initial_error =
        initial.states[k].T_wi.translation() - scene.truth[k].T_wi.translation();
    const Vector3d final_error =
        optimized.states[k].T_wi.translation() - scene.truth[k].T_wi.translation();
    const double initial_rot = Eigen::AngleAxisd(
        initial.states[k].T_wi.linear().transpose() * scene.truth[k].T_wi.linear()).angle();
    const double final_rot = Eigen::AngleAxisd(
        optimized.states[k].T_wi.linear().transpose() * scene.truth[k].T_wi.linear()).angle();
    initial_rmse += initial_error.squaredNorm();
    final_rmse += final_error.squaredNorm();
    initial_rot_sq += initial_rot * initial_rot;
    final_rot_sq += final_rot * final_rot;
    per_frame.push_back({
        {"kf", k}, {"fixed", k == 0},
        {"initial_position_error_m", initial_error.norm()},
        {"optimized_position_error_m", final_error.norm()},
        {"initial_rotation_error_deg", initial_rot * 180.0 / M_PI},
        {"optimized_rotation_error_deg", final_rot * 180.0 / M_PI},
        {"optimized_position_error_xyz_m",
         {final_error.x(), final_error.y(), final_error.z()}},
    });
  }
  initial_rmse = std::sqrt(initial_rmse / scene.truth.size());
  final_rmse = std::sqrt(final_rmse / scene.truth.size());
  metrics["initial_position_rmse"] = initial_rmse;
  metrics["optimized_position_rmse"] = final_rmse;
  metrics["initial_rotation_rmse_deg"] = std::sqrt(initial_rot_sq / scene.truth.size()) * 180.0 / M_PI;
  metrics["optimized_rotation_rmse_deg"] = std::sqrt(final_rot_sq / scene.truth.size()) * 180.0 / M_PI;
  metrics["per_keyframe"] = std::move(per_frame);
  metrics["observability_warning"] =
      "One planar wall and monocular landmarks do not observe all 6-DoF/layout directions. "
      "Overall RMSE can retain unobserved gauge or tangential error even when cost is ~0. "
      "Use per-axis/per-frame and independent held-out tests; no full-state recovery claim.";
  metrics["report_ok"] = report.ok;
  metrics["lidar_residuals"] = report.lidar_residuals;
  metrics["visual_residuals"] = report.visual_residuals;
  metrics["imu_residuals"] = report.imu_residuals;
  metrics["optimization"] = {
      {"iterations", report.iterations}, {"initial_cost", report.initial_cost},
      {"final_cost", report.final_cost},
      {"final_gradient_norm", report.final_gradient_norm},
      {"imu_initialization", report.imu_initialization},
      {"imu_bias_linearization", report.imu_bias_linearization},
  };
  writeJson(run + "/evaluation/recovery.json", metrics.dump(2) + "\n");
  makeRunManifest(run, report.ok ? "OK" : "FAILED", "e02_pose_recovery", cfg);
  std::cout << "Synthetic BA ok=" << report.ok << " initial_rmse=" << initial_rmse
            << " final_rmse=" << final_rmse << " run=" << run << "\n";

  TrajectoryEvaluator initial_traj(initial.states), optimized_traj(optimized.states);
  // Reuse raw scans; their exact world wall points were generated at truth.
  exportClouds(run, scene.dataset, initial_traj, optimized_traj, cal, cfg, false);
  return report.ok && final_rmse < initial_rmse ? 0 : 4;
}

struct VisualAttachmentStats {
  std::size_t images_total{0};
  std::size_t images_tracked{0};
  std::size_t keyframe_images{0};
  std::size_t holdout_frames{0};
  std::size_t holdout_tracks{0};
  std::size_t triangulated_landmarks{0};
  std::size_t candidate_training_observations{0};
  std::size_t training_observations{0};
  std::size_t ba_training_observations{0};
  std::size_t holdout_observations{0};
  std::size_t holdout_inside_training_span{0};
  std::size_t holdout_outside_training_span{0};
  std::size_t rejected_short_track{0};
  std::size_t rejected_triangulation{0};
  std::size_t rejected_reference_error{0};
  std::map<KfId, std::size_t> candidate_by_kf;
  std::map<KfId, std::size_t> rejected_short_track_by_kf;
  std::map<KfId, std::size_t> rejected_triangulation_by_kf;
  std::map<KfId, std::size_t> rejected_reference_error_by_kf;
  std::map<KfId, std::size_t> accepted_by_kf;
  std::size_t ba_landmarks{0};
  std::size_t excluded_ill_conditioned_landmarks{0};
  std::size_t excluded_ill_conditioned_observations{0};
  double max_landmark_depth_sigma_m{0.0};
};

struct HeldOutFrame {
  Timestamp stamp{0.0};
  std::vector<VisualTrack> tracks;
};

void attachVisualObservations(BaInput* input, const Dataset& data,
                              const Calibration& cal, bool enabled,
                              bool enable_photometric = false,
                              VisualAttachmentStats* stats = nullptr,
                              double max_landmark_depth_sigma_m = 0.0,
                              const std::vector<Timestamp>& explicit_holdout_times = {}) {
  if (!enabled || input == nullptr || !cal.camera.valid()) return;
  VisualAttachmentStats local_stats;
  local_stats.max_landmark_depth_sigma_m = max_landmark_depth_sigma_m;
  local_stats.images_total = data.cameras.size();
  VisualTracker tracker;
  std::unordered_map<KfId, const CameraFrame*> keyframe_images;
  std::unordered_map<KfId, Timestamp> keyframe_stamps;
  std::unordered_set<KfId> recorded_keyframes;

  // Select two non-BA evaluation images per adjacent keyframe interval. They
  // are processed by KLT (which uses the image sequence) but never recorded as
  // keyframe observations for triangulation or optimization.
  std::vector<Timestamp> holdout_times = explicit_holdout_times;
  if (explicit_holdout_times.empty() && input->states.size() >= 2) {
    std::unordered_set<Timestamp> selected_times;
    for (std::size_t k = 1; k < input->states.size(); ++k) {
      const double a = input->states[k - 1].stamp;
      const double b = input->states[k].stamp;
      if (!(b > a)) continue;
      for (double fraction : {1.0 / 3.0, 2.0 / 3.0}) {
        const double target = a + (b - a) * fraction;
        const CameraFrame* nearest = nullptr;
        double best_dt = std::numeric_limits<double>::infinity();
        for (const auto& camera : data.cameras) {
          if (camera.image.empty() || camera.stamp <= a + 1e-6 ||
              camera.stamp >= b - 1e-6 || selected_times.count(camera.stamp)) {
            continue;
          }
          const double dt = std::abs(camera.stamp - target);
          if (dt < best_dt) {
            best_dt = dt;
            nearest = &camera;
          }
        }
        // A 1 s KF interval normally has ~10 images. Reject only genuinely
        // absent midpoint candidates, not frames merely 0.33 s from a KF.
        if (nearest != nullptr && best_dt <= 0.12) {
          holdout_times.push_back(nearest->stamp);
          selected_times.insert(nearest->stamp);
        }
      }
    }
  }

  std::vector<HeldOutFrame> held_frames;
  // KLT must see the complete image sequence. Only frames whose timestamps
  // were explicitly assigned to BA states are recorded as keyframes.
  for (const auto& camera : data.cameras) {
    if (camera.image.empty()) continue;
    ++local_stats.images_tracked;
    KfId kf = kInvalidId;
    for (const auto& s : input->states) {
      if (recorded_keyframes.count(s.id) == 0 &&
          std::abs(camera.stamp - s.stamp) <= 1e-6) {
        kf = s.id;
        break;
      }
    }
    const bool is_kf = kf != kInvalidId;
    const auto result = tracker.track(camera, kf, is_kf);
    if (!result.ok) continue;
    if (is_kf) {
      keyframe_images[kf] = &camera;
      keyframe_stamps[kf] = camera.stamp;
      recorded_keyframes.insert(kf);
      ++local_stats.keyframe_images;
    }
    for (double t : holdout_times) {
      if (!is_kf && std::abs(camera.stamp - t) <= 0.055) {
        HeldOutFrame held;
        held.stamp = camera.stamp;
        held.tracks = result.tracks;
        held_frames.push_back(std::move(held));
        ++local_stats.holdout_frames;
        local_stats.holdout_tracks += result.tracks.size();
        break;
      }
    }
  }

  std::unordered_map<LandmarkId, VisualLandmark> landmarks;
  for (const auto& history : tracker.keyframeHistory()) {
    for (const auto& obs : history.second) ++local_stats.candidate_by_kf[obs.kf];
    if (history.second.size() < 2) {
      ++local_stats.rejected_short_track;
      for (const auto& obs : history.second) ++local_stats.rejected_short_track_by_kf[obs.kf];
      continue;
    }
    VisualLandmark lm;
    lm.id = history.first;
    lm.observations = history.second;
    for (auto& obs : lm.observations) {
      obs.train = true;
      obs.held_out_frame = false;
      if (!obs.has_stamp) {
        const auto it = keyframe_stamps.find(obs.kf);
        if (it != keyframe_stamps.end()) {
          obs.stamp = it->second;
          obs.has_stamp = true;
        }
      }
      ++local_stats.candidate_training_observations;
    }
    Vector3d p_w;
    double error = 0.0;
    if (!triangulateLandmark(input->states, cal.T_ic, cal.camera, lm.observations,
                             &p_w, &error) || !p_w.allFinite() || error > 3.0 ||
        (p_w - input->states.front().T_wi.translation()).norm() > 80.0) {
      ++local_stats.rejected_triangulation;
      for (const auto& obs : lm.observations) ++local_stats.rejected_triangulation_by_kf[obs.kf];
      continue;
    }
    lm.p_w = p_w;
    bool geometry_ok = true;
    std::vector<Pose3d> observation_poses;
    observation_poses.reserve(lm.observations.size());
    for (const auto& obs : lm.observations) {
      const auto pose = std::find_if(input->states.begin(), input->states.end(),
          [&](const KeyFrameState& s) { return s.id == obs.kf; });
      if (pose == input->states.end()) { geometry_ok = false; break; }
      const double e = evaluateReprojection(pose->T_wi, cal.T_ic, cal.camera, p_w, obs.uv);
      if (!std::isfinite(e) || e > 10.0) { geometry_ok = false; break; }
      observation_poses.push_back(pose->T_wi);
    }
    if (!geometry_ok) {
      ++local_stats.rejected_reference_error;
      for (const auto& obs : lm.observations) ++local_stats.rejected_reference_error_by_kf[obs.kf];
      continue;
    }
    TriangulationGeometry triangulation_geometry;
    if (analyzeTriangulationGeometry(observation_poses, cal.T_ic, cal.camera, p_w,
                                     &triangulation_geometry)) {
      lm.depth_sigma_1px_m = triangulation_geometry.depth_sigma_1px_m;
      lm.triangulation_baseline_m = triangulation_geometry.baseline_m;
      lm.triangulation_angle_deg = triangulation_geometry.angle_deg;
    } else if (max_landmark_depth_sigma_m > 0.0) {
      lm.depth_sigma_1px_m = std::numeric_limits<double>::infinity();
    }
    if (max_landmark_depth_sigma_m > 0.0 &&
        (!std::isfinite(lm.depth_sigma_1px_m) ||
         lm.depth_sigma_1px_m > max_landmark_depth_sigma_m)) {
      lm.participate_in_ba = false;
      ++local_stats.excluded_ill_conditioned_landmarks;
      local_stats.excluded_ill_conditioned_observations += lm.observations.size();
    } else {
      ++local_stats.ba_landmarks;
    }
    if (enable_photometric && lm.participate_in_ba) {
      const auto& reference = lm.observations.front();
      const auto ref_image = keyframe_images.find(reference.kf);
      if (ref_image != keyframe_images.end() && !ref_image->second->image.empty()) {
        cv::Mat gray;
        cv::cvtColor(ref_image->second->image, gray, cv::COLOR_BGR2GRAY);
        for (const auto& target : lm.observations) {
          if (target.kf == reference.kf) continue;
          const auto target_image = keyframe_images.find(target.kf);
          if (target_image == keyframe_images.end()) continue;
          PhotometricObservation po;
          po.reference_kf = reference.kf;
          po.target_kf = target.kf;
          po.landmark_id = lm.id;
          po.reference_center = reference.uv;
          po.train = true;
          for (int row = 0; row < 8; ++row) {
            for (int col = 0; col < 8; ++col) {
              // Match LocalBA's continuous reference-pixel coordinates exactly.
              // Rounding the center here shifts the entire patch by ~0.5 px.
              const double u = reference.uv.x() + col - 3.5;
              const double v = reference.uv.y() + row - 3.5;
              if (u >= 0.0 && v >= 0.0 && u < gray.cols - 1 && v < gray.rows - 1) {
                const int x0 = static_cast<int>(std::floor(u));
                const int y0 = static_cast<int>(std::floor(v));
                const double wx = u - x0, wy = v - y0;
                const double i00 = gray.at<std::uint8_t>(y0, x0);
                const double i10 = gray.at<std::uint8_t>(y0, x0 + 1);
                const double i01 = gray.at<std::uint8_t>(y0 + 1, x0);
                const double i11 = gray.at<std::uint8_t>(y0 + 1, x0 + 1);
                po.reference_gray[row * 8 + col] =
                    (1 - wx) * (1 - wy) * i00 + wx * (1 - wy) * i10 +
                    (1 - wx) * wy * i01 + wx * wy * i11;
              }
            }
          }
          cv::cvtColor(target_image->second->image, po.target_image, cv::COLOR_BGR2GRAY);
          input->photometric_observations.push_back(std::move(po));
        }
      }
    }
    for (const auto& obs : lm.observations) {
      const auto pose = std::find_if(input->states.begin(), input->states.end(),
          [&](const KeyFrameState& s) { return s.id == obs.kf; });
      if (pose != input->states.end() && obs.train) {
        ++local_stats.training_observations;
        ++local_stats.accepted_by_kf[obs.kf];
        if (lm.participate_in_ba) ++local_stats.ba_training_observations;
      }
    }
    landmarks[lm.id] = lm;
  }

  // Attach holdout observations only after training triangulation and all
  // training decisions are complete. LocalBA ignores train=false factors.
  for (std::size_t h = 0; h < held_frames.size(); ++h) {
    const auto& held = held_frames[h];
    for (const auto& track : held.tracks) {
      const auto it = landmarks.find(track.id);
      if (it == landmarks.end()) continue;
      VisualObservation obs;
      obs.kf = static_cast<KfId>(-1000000 - static_cast<std::int64_t>(h));
      obs.uv = track.uv;
      obs.train = false;
      obs.weight = 1.0;
      obs.stamp = held.stamp;
      obs.has_stamp = true;
      obs.held_out_frame = true;
      obs.track_age = track.age;
      it->second.observations.push_back(obs);
      ++local_stats.holdout_observations;
    }
  }

  input->landmarks.clear();
  for (auto& item : landmarks) input->landmarks.push_back(std::move(item.second));
  std::sort(input->landmarks.begin(), input->landmarks.end(),
            [](const VisualLandmark& a, const VisualLandmark& b) { return a.id < b.id; });
  local_stats.triangulated_landmarks = input->landmarks.size();
  if (stats != nullptr) *stats = local_stats;
}

struct ReprojectionSummaries {
  struct Sum {
    double sq{0.0};
    std::vector<double> errors;
    std::uint64_t pose_query_failed{0};
    std::uint64_t projection_invalid{0};
  };
  std::map<std::string, Sum> initial;
  std::map<std::string, Sum> optimized;
  std::map<std::string, Sum> optimized_pose_initial_landmark;
  std::map<std::string, Sum> radial_initial;
  std::map<std::string, Sum> radial_optimized;
  std::map<std::string, Sum> age_initial;
  std::map<std::string, Sum> age_optimized;
};

nlohmann::json countsByKfJson(const std::map<KfId, std::size_t>& counts) {
  nlohmann::json j = nlohmann::json::object();
  for (const auto& [kf, count] : counts) j[std::to_string(kf)] = count;
  return j;
}

nlohmann::json visualAttachmentJson(const VisualAttachmentStats& a) {
  return {
      {"images_total", a.images_total}, {"images_tracked", a.images_tracked},
      {"keyframe_images", a.keyframe_images}, {"holdout_frames", a.holdout_frames},
      {"holdout_tracks", a.holdout_tracks},
      {"triangulated_landmarks", a.triangulated_landmarks},
      {"candidate_training_observations", a.candidate_training_observations},
      {"training_observations", a.training_observations},
      {"ba_training_observations", a.ba_training_observations},
      {"ba_landmarks", a.ba_landmarks},
      {"max_landmark_depth_sigma_m", a.max_landmark_depth_sigma_m},
      {"excluded_ill_conditioned_landmarks", a.excluded_ill_conditioned_landmarks},
      {"excluded_ill_conditioned_observations", a.excluded_ill_conditioned_observations},
      {"exclusion_semantics", "Excluded landmarks keep initial p_w and all evaluation observations; no visual/photometric BA factors"},
      {"holdout_observations", a.holdout_observations},
      {"holdout_inside_training_span", a.holdout_inside_training_span},
      {"holdout_outside_training_span", a.holdout_outside_training_span},
      {"rejected_short_track", a.rejected_short_track},
      {"rejected_triangulation", a.rejected_triangulation},
      {"rejected_reference_error", a.rejected_reference_error},
      {"per_kf", {
          {"candidate", countsByKfJson(a.candidate_by_kf)},
          {"accepted", countsByKfJson(a.accepted_by_kf)},
          {"rejected_short_track_observations", countsByKfJson(a.rejected_short_track_by_kf)},
          {"rejected_triangulation_observations", countsByKfJson(a.rejected_triangulation_by_kf)},
          {"rejected_reference_error_observations", countsByKfJson(a.rejected_reference_error_by_kf)}}},
  };
}

VisualAttachmentStats visualAttachmentFromJson(const nlohmann::json& j) {
  VisualAttachmentStats a;
  if (!j.is_object()) return a;
  const auto get = [&](const char* key, auto* value) {
    if (j.contains(key) && !j[key].is_null())
      *value = j[key].get<std::remove_pointer_t<decltype(value)>>();
  };
  get("images_total", &a.images_total);
  get("images_tracked", &a.images_tracked);
  get("keyframe_images", &a.keyframe_images);
  get("holdout_frames", &a.holdout_frames);
  get("holdout_tracks", &a.holdout_tracks);
  get("triangulated_landmarks", &a.triangulated_landmarks);
  get("candidate_training_observations", &a.candidate_training_observations);
  get("training_observations", &a.training_observations);
  get("ba_training_observations", &a.ba_training_observations);
  get("ba_landmarks", &a.ba_landmarks);
  get("max_landmark_depth_sigma_m", &a.max_landmark_depth_sigma_m);
  get("excluded_ill_conditioned_landmarks", &a.excluded_ill_conditioned_landmarks);
  get("excluded_ill_conditioned_observations", &a.excluded_ill_conditioned_observations);
  get("holdout_observations", &a.holdout_observations);
  get("holdout_inside_training_span", &a.holdout_inside_training_span);
  get("holdout_outside_training_span", &a.holdout_outside_training_span);
  get("rejected_short_track", &a.rejected_short_track);
  get("rejected_triangulation", &a.rejected_triangulation);
  get("rejected_reference_error", &a.rejected_reference_error);
  if (const auto& per_kf = j["per_kf"]; per_kf.is_object()) {
    const auto read_counts = [&](const char* key, auto* target) {
      if (!per_kf.contains(key) || !per_kf[key].is_object()) return;
      for (auto it = per_kf[key].begin(); it != per_kf[key].end(); ++it) {
        try {
          (*target)[static_cast<KfId>(std::stoll(it.key()))] = it.value().get<std::size_t>();
        } catch (const std::exception&) {
          // Diagnostics only; ignore malformed legacy/unknown keys.
        }
      }
    };
    read_counts("candidate", &a.candidate_by_kf);
    read_counts("accepted", &a.accepted_by_kf);
    read_counts("rejected_short_track_observations", &a.rejected_short_track_by_kf);
    read_counts("rejected_triangulation_observations", &a.rejected_triangulation_by_kf);
    read_counts("rejected_reference_error_observations", &a.rejected_reference_error_by_kf);
  }
  return a;
}

void writeVisualEvaluation(const std::string& run_dir, const BaInput& initial,
                           const BaInput& optimized, const Calibration& cal,
                           const TrajectoryEvaluator& initial_dense,
                           const TrajectoryEvaluator& optimized_dense,
                           const VisualAttachmentStats& attachment) {
  const std::string path = run_dir + "/evaluation/reprojection_observations.csv";
  std::ofstream out(path);
  out << "landmark_id,kf,stamp,u,v,train,held_out_frame,holdout_span,track_age,"
         "initial_error_px,optimized_error_px,opt_pose_initial_lm_error_px,"
         "initial_pred_u,initial_pred_v,optimized_pred_u,optimized_pred_v,"
         "initial_residual_u,initial_residual_v,optimized_residual_u,optimized_residual_v,"
         "initial_query,optimized_query\n";
  std::unordered_map<KfId, Pose3d> initial_poses, optimized_poses;
  for (const auto& s : initial.states) initial_poses[s.id] = s.T_wi;
  for (const auto& s : optimized.states) optimized_poses[s.id] = s.T_wi;
  ReprojectionSummaries sums;
  VisualAttachmentStats evaluated_attachment = attachment;
  double global_train_min_stamp = std::numeric_limits<double>::infinity();
  double global_train_max_stamp = -std::numeric_limits<double>::infinity();
  for (const auto& state : initial.states) {
    global_train_min_stamp = std::min(global_train_min_stamp, state.stamp);
    global_train_max_stamp = std::max(global_train_max_stamp, state.stamp);
  }
  const bool has_global_train_span = std::isfinite(global_train_min_stamp) &&
                                     std::isfinite(global_train_max_stamp);

  const auto pose_for = [&](const VisualObservation& obs,
                            const TrajectoryEvaluator& dense,
                            const std::unordered_map<KfId, Pose3d>& keyframes,
                            Pose3d* pose) -> std::string {
    if (obs.has_stamp && obs.held_out_frame) {
      const auto status = dense.query(obs.stamp, pose);
      return toString(status);
    }
    const auto it = keyframes.find(obs.kf);
    if (it == keyframes.end()) return "missing_keyframe";
    *pose = it->second;
    return "ok";
  };
  const auto add = [](ReprojectionSummaries::Sum* sum, double error,
                      const std::string& query) {
    if (query != "ok") { ++sum->pose_query_failed; return; }
    if (!std::isfinite(error)) { ++sum->projection_invalid; return; }
    sum->sq += error * error;
    sum->errors.push_back(error);
  };

  for (std::size_t li = 0; li < initial.landmarks.size() && li < optimized.landmarks.size(); ++li) {
    const auto& a = initial.landmarks[li];
    const auto& b = optimized.landmarks[li];
    for (const auto& obs : a.observations) {
      const std::string split = obs.held_out_frame ? "holdout_frame" : "train_keyframe";
      std::string span = "training";
      if (obs.held_out_frame && has_global_train_span) {
        const bool inside = obs.stamp >= global_train_min_stamp &&
                            obs.stamp <= global_train_max_stamp;
        span = inside ? "inside_training_span" : "outside_training_span";
        if (inside) ++evaluated_attachment.holdout_inside_training_span;
        else ++evaluated_attachment.holdout_outside_training_span;
      }
      Pose3d T0, T1;
      const std::string q0 = pose_for(obs, initial_dense, initial_poses, &T0);
      const std::string q1 = pose_for(obs, optimized_dense, optimized_poses, &T1);
      Vector2d residual_a = Vector2d::Constant(kNaN);
      Vector2d residual_b = Vector2d::Constant(kNaN);
      const double ea = q0 == "ok" ? evaluateReprojection(T0, cal.T_ic, cal.camera, a.p_w, obs.uv,
                                                          &residual_a)
                                   : kNaN;
      const double eb = q1 == "ok" ? evaluateReprojection(T1, cal.T_ic, cal.camera, b.p_w, obs.uv,
                                                          &residual_b)
                                   : kNaN;
      const double ec = q1 == "ok" ? evaluateReprojection(T1, cal.T_ic, cal.camera, a.p_w, obs.uv)
                                   : kNaN;
      const Vector2d pred_a = obs.uv + residual_a;
      const Vector2d pred_b = obs.uv + residual_b;
      const double radius_norm = std::hypot((obs.uv.x() - cal.camera.cx) / cal.camera.fx,
                                             (obs.uv.y() - cal.camera.cy) / cal.camera.fy);
      const std::string radial = radius_norm < 0.35 ? "r_norm_lt_035"
                                 : radius_norm < 0.65 ? "r_norm_035_065" : "r_norm_ge_065";
      const std::string age = obs.track_age <= 10 ? "age_le_10"
                              : obs.track_age <= 30 ? "age_11_30"
                              : obs.track_age <= 60 ? "age_31_60" : "age_gt_60";
      out << a.id << ',' << obs.kf << ',' << std::setprecision(17) << obs.stamp << ','
          << obs.uv.x() << ',' << obs.uv.y() << ','
          << (obs.train ? 1 : 0) << ',' << (obs.held_out_frame ? 1 : 0) << ',' << span << ','
          << obs.track_age << ',' << ea << ',' << eb << ',' << ec << ','
          << pred_a.x() << ',' << pred_a.y() << ',' << pred_b.x() << ',' << pred_b.y() << ','
          << residual_a.x() << ',' << residual_a.y() << ','
          << residual_b.x() << ',' << residual_b.y() << ',' << q0 << ',' << q1 << '\n';
      add(&sums.initial[split], ea, q0);
      add(&sums.optimized[split], eb, q1);
      add(&sums.optimized_pose_initial_landmark[split], ec, q1);
      if (obs.held_out_frame) {
        add(&sums.initial[span], ea, q0);
        add(&sums.optimized[span], eb, q1);
        add(&sums.radial_initial[radial], ea, q0);
        add(&sums.radial_optimized[radial], eb, q1);
        add(&sums.age_initial[age], ea, q0);
        add(&sums.age_optimized[age], eb, q1);
      }
    }
  }

  nlohmann::json j;
  const auto publish = [&](const char* name, const std::map<std::string, ReprojectionSummaries::Sum>& groups) {
    for (const auto& [split, sum] : groups) {
      auto& target = j[name][split];
      target["valid_observations"] = sum.errors.size();
      target["pose_query_failed"] = sum.pose_query_failed;
      target["projection_invalid"] = sum.projection_invalid;
      if (sum.errors.empty()) {
        target["rmse_px"] = nullptr;
        target["median_px"] = nullptr;
        target["p95_px"] = nullptr;
        continue;
      }
      auto values = sum.errors;
      std::sort(values.begin(), values.end());
      const auto percentile = [&](double q) {
        const double pos = q * static_cast<double>(values.size() - 1);
        const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
        const std::size_t hi = static_cast<std::size_t>(std::ceil(pos));
        return values[lo] + (values[hi] - values[lo]) * (pos - lo);
      };
      target["rmse_px"] = std::sqrt(sum.sq / values.size());
      target["median_px"] = percentile(0.5);
      target["p95_px"] = percentile(0.95);
    }
  };
  publish("initial", sums.initial);
  publish("optimized", sums.optimized);
  publish("optimized_pose_initial_landmark", sums.optimized_pose_initial_landmark);
  publish("holdout_by_radius_initial", sums.radial_initial);
  publish("holdout_by_radius_optimized", sums.radial_optimized);
  publish("holdout_by_track_age_initial", sums.age_initial);
  publish("holdout_by_track_age_optimized", sums.age_optimized);
  j["design"] = {
      {"train_keyframe", "KLT observations at BA keyframes; triangulated and used by BA"},
      {"holdout_frame", "Non-BA images at 1/3 and 2/3 of each keyframe interval; excluded from triangulation and BA"},
      {"independence", "Not an independent dataset: KLT sees intervening frames and landmarks come from training views"},
      {"optimized_pose_initial_landmark", "Uses optimized poses but pre-BA landmark positions to separate pose and landmark updates"},
  };
  j["attachment"] = {
      {"images_total", attachment.images_total},
      {"images_tracked", attachment.images_tracked},
      {"keyframe_images", attachment.keyframe_images},
      {"holdout_frames", attachment.holdout_frames},
      {"holdout_tracks", attachment.holdout_tracks},
      {"triangulated_landmarks", attachment.triangulated_landmarks},
      {"candidate_training_observations", attachment.candidate_training_observations},
      {"training_observations", attachment.training_observations},
      {"ba_training_observations", attachment.ba_training_observations},
      {"ba_landmarks", attachment.ba_landmarks},
      {"max_landmark_depth_sigma_m", attachment.max_landmark_depth_sigma_m},
      {"excluded_ill_conditioned_landmarks", attachment.excluded_ill_conditioned_landmarks},
      {"excluded_ill_conditioned_observations", attachment.excluded_ill_conditioned_observations},
      {"exclusion_semantics", "Excluded landmarks keep initial p_w and all evaluation observations; no visual/photometric BA factors"},
      {"holdout_observations", attachment.holdout_observations},
      {"holdout_inside_training_span", evaluated_attachment.holdout_inside_training_span},
      {"holdout_outside_training_span", evaluated_attachment.holdout_outside_training_span},
      {"rejected_short_track", attachment.rejected_short_track},
      {"rejected_triangulation", attachment.rejected_triangulation},
      {"rejected_reference_error", attachment.rejected_reference_error},
  };
  writeJson(run_dir + "/evaluation/reprojection_metrics.json", j.dump(2) + "\n");
}

void writeLidarTimeAssignmentDiagnostics(
    const std::string& run_dir, const BaInput& initial, const BaInput& optimized,
    const Calibration& cal, bool continuous_lidar_enabled);

struct AblationVariant {
  std::string name;
  bool lidar;
  bool visual;
  bool imu;
};

std::vector<AblationVariant> selectVariants(const Cli& cli, const MappingConfig& config) {
  std::vector<AblationVariant> result;
  auto add = [&](const std::string& name) {
    if (name == "lidar") result.push_back({name, true, false, false});
    else if (name == "visual") result.push_back({name, false, true, false});
    else if (name == "lidar_visual") result.push_back({name, true, true, false});
    else if (name == "lidar_visual_imu") result.push_back({name, true, true, true});
    else if (name == "default") result.push_back({name, config.optimization.use_lidar,
                                                 config.optimization.use_visual,
                                                 config.optimization.use_imu});
    else throw std::runtime_error("unknown --variants entry: " + name);
  };
  if (!cli.variants.empty()) {
    std::stringstream ss(cli.variants);
    std::string item;
    while (std::getline(ss, item, ',')) {
      item.erase(item.begin(), std::find_if(item.begin(), item.end(),
                  [](unsigned char c) { return !std::isspace(c); }));
      item.erase(std::find_if(item.rbegin(), item.rend(),
                  [](unsigned char c) { return !std::isspace(c); }).base(), item.end());
      if (!item.empty()) add(item);
    }
  } else if (cli.frozen_ablation) {
    result = {{"lidar", true, false, false}, {"visual", false, true, false},
              {"lidar_visual", true, true, false},
              {"lidar_visual_imu", true, true, true}};
  } else {
    add("default");
  }
  if (result.empty()) throw std::runtime_error("--variants produced an empty list");
  return result;
}

void writeRunValidity(const std::string& run, const std::string& run_name,
                      const MappingConfig& config, const BaReport& report);

int runFrozenReplay(const Cli& cli) {
  FrozenBaSnapshot snapshot;
  std::string error;
  if (!loadFrozenBaSnapshot(cli.frozen_input, &snapshot, &error))
    throw std::runtime_error(error);
  MappingConfig config = snapshot.config;
  applyCliOverrides(cli, &config);
  if (cli.frozen_ablation) config.optimization.use_visual = true;
  const Calibration cal = snapshot.calibration;
  BaInput initial = snapshot.input;
  for (std::size_t k = 1; k < initial.states.size(); ++k) {
    const double dt = initial.states[k].stamp - initial.states[k - 1].stamp;
    if (dt <= 1e-6) continue;
    const Vector3d velocity = (initial.states[k].T_wi.translation() -
                                initial.states[k - 1].T_wi.translation()) / dt;
    initial.states[k].v = velocity;
    if (k == 1) initial.states[0].v = velocity;
  }
  int short_track_excluded_landmarks = 0;
  int short_track_excluded_observations = 0;
  if (cli.min_train_observations > 1) {
    for (auto& lm : initial.landmarks) {
      const int training = static_cast<int>(std::count_if(
          lm.observations.begin(), lm.observations.end(),
          [](const VisualObservation& o) { return o.train && !o.held_out_frame; }));
      if (training < cli.min_train_observations) {
        if (lm.participate_in_ba) ++short_track_excluded_landmarks;
        lm.participate_in_ba = false;
        short_track_excluded_observations += training;
      }
    }
  }
  if (config.optimization.initial_pose_prior_sigma_m > 0.0) {
    initial.add_weak_pose_prior = true;
    initial.pose_prior_translation_sigma =
        config.optimization.initial_pose_prior_sigma_m;
    initial.pose_prior_rotation_sigma = 0.02;
  }
  const auto variants = selectVariants(cli, config);
  if (cli.frozen_ablation || variants.size() > 1) {
    if (initial.states.size() < 2) throw std::runtime_error("frozen ablation needs two states");
    initial.states[0].fixed = true;
    initial.states[1].fixed = true;
  }
  const VisualAttachmentStats visual_stats = visualAttachmentFromJson(
      snapshot.metadata.value("visual_attachment", nlohmann::json::object()));
  nlohmann::json frozen_depth_association = snapshot.metadata.value(
      "metric_depth_association", nlohmann::json::object());
  if (!frozen_depth_association.is_object()) frozen_depth_association = nlohmann::json::object();
  frozen_depth_association["mode"] = "frozen_snapshot_existing_priors_only";
  frozen_depth_association["raw_bag_reaccessed"] = false;
  frozen_depth_association["p_w_modified_at_replay"] = false;
  const TrajectoryEvaluator initial_dense(snapshot.dense_initial);
  nlohmann::json ablation_summary = nlohmann::json::array();
  int aggregate_return = 0;
  for (const auto& variant : variants) {
    MappingConfig variant_config = config;
    variant_config.optimization.use_lidar = variant.lidar;
    variant_config.optimization.use_visual = variant.visual;
    variant_config.optimization.use_imu = variant.imu;
    variant_config.optimization.use_photometric =
        cli.photometric && variant_config.optimization.use_visual;
    if (variants.size() > 1 || cli.frozen_ablation)
      variant_config.optimization.fix_first_pose = false;
    BaInput optimized = initial;
    LocalBundleAdjuster ba;
    BaReport report = ba.optimize(variant_config, cal, &optimized);
    const std::string run = createRunDirectory(
        cli.output, cli.dataset, "e04_geometry_ba", cli.run + "_" + variant.name);
    writeBaOutputs(run, initial, optimized, report, cal);
    const auto optimized_dense_states = applyKeyframeCorrections(
        snapshot.dense_initial, initial.states, optimized.states);
    const TrajectoryEvaluator optimized_dense(optimized_dense_states);
    writeVisualEvaluation(run, initial, optimized, cal, initial_dense, optimized_dense, visual_stats);
    writeLidarTimeAssignmentDiagnostics(run, initial, optimized, cal,
                                        report.continuous_lidar_enabled);
    if (variant_config.optimization.use_metric_depth_prior) {
      nlohmann::json depth_diagnostics = frozen_depth_association;
      depth_diagnostics["actual_ceres_residuals_this_variant"] = report.metric_depth_residuals;
      depth_diagnostics["snapshot_enabled_prior_count"] = std::count_if(
          initial.landmarks.begin(), initial.landmarks.end(),
          [](const VisualLandmark& lm) { return lm.has_metric_depth_prior; });
      depth_diagnostics["warning_zero_residuals"] =
          report.metric_depth_residuals == 0
              ? "Depth-prior mode was requested but zero factors entered Ceres; "
                "the frozen snapshot may contain no priors. Use a fresh bag run or a seeded snapshot."
              : std::string();
      writeJson(run + "/evaluation/metric_depth_association.json",
                depth_diagnostics.dump(2) + "\n");
    }
    if (snapshot.metadata.contains("lidar_association"))
      writeJson(run + "/evaluation/lidar_association.json",
                snapshot.metadata["lidar_association"].dump(2) + "\n");
    writeCalibrationReport(run + "/optimization/calibration_report.json",
                           refineCalibration(variant_config, cal, optimized));
    writeTum(run + "/trajectory/initial_dense.tum", snapshot.dense_initial);
    writeTum(run + "/trajectory/optimized_dense.tum", optimized_dense_states);
    nlohmann::json context;
    context["mode"] = "frozen_ba_input_replay";
    context["frozen_input"] = cli.frozen_input;
    context["source_metadata"] = snapshot.metadata;
    context["factor_switches"] = {
        {"lidar", variant.lidar}, {"visual", variant.visual}, {"imu", variant.imu},
        {"photometric", variant_config.optimization.use_photometric},
        {"metric_depth_prior", variant_config.optimization.use_metric_depth_prior},
        {"optimize_visual_landmarks", variant_config.optimization.optimize_visual_landmarks},
        {"max_iterations", variant_config.optimization.max_iterations},
        {"lidar_sigma_scale", variant_config.optimization.lidar_sigma_scale},
        {"reprojection_sigma_px", variant_config.optimization.reprojection_sigma_px},
        {"min_train_observations", cli.min_train_observations},
        {"short_track_excluded_landmarks", short_track_excluded_landmarks},
        {"short_track_excluded_training_observations", short_track_excluded_observations}};
    context["frozen_ablation"] = {
        {"enabled", cli.frozen_ablation || variants.size() > 1},
        {"variant", variant.name}, {"shared_observations_across_variants", true},
        {"fixed_state_ids", nlohmann::json({initial.states[0].id, initial.states[1].id})},
        {"weak_pose_prior", initial.add_weak_pose_prior}};
    context["pcd_export"] = {
        {"requested", false}, {"reason", "numeric frozen replay has no raw scans; run reconstruct separately"},
        {"voxel_downsample", 0.0}, {"spatial_dedup", false}, {"rgb_voxel_size", 0.0}};
    writeJson(run + "/evaluation/run_context.json", context.dump(2) + "\n");
    const bool improved = report.final_cost < report.initial_cost;
    makeRunManifest(run, improved ? (report.ok ? "OK" : "COST_IMPROVED_NOT_CONVERGED")
                                  : "FAILED", "e04_geometry_ba_frozen_replay", variant_config,
                    {cli.frozen_input, cli.variants, cli.keyframe_times, cli.holdout_times});
    nlohmann::json visual_summary = nlohmann::json::object();
    const std::string visual_path = run + "/evaluation/reprojection_metrics.json";
    if (fs::exists(visual_path)) visual_summary = nlohmann::json::parse(std::ifstream(visual_path));
    ablation_summary.push_back({
        {"variant", variant.name}, {"run", run}, {"ok", report.ok},
        {"iterations", report.iterations}, {"initial_cost", report.initial_cost},
        {"final_cost", report.final_cost}, {"improved", improved},
        {"lidar_residuals", report.lidar_residuals},
        {"continuous_lidar_residuals", report.continuous_lidar_residuals},
        {"visual_residuals", report.visual_residuals},
        {"metric_depth_residuals", report.metric_depth_residuals},
        {"imu_residuals", report.imu_residuals},
        {"imu_intervals", report.imu_intervals},
        {"imu_initialization", report.imu_initialization},
        {"imu_bias_linearization", report.imu_bias_linearization},
        {"covariance", report.covariance},
        {"metric_depth_association", frozen_depth_association},
        {"holdout", visual_summary.value("optimized", nlohmann::json::object()).value(
            "holdout_frame", nlohmann::json::object())},
        {"training", visual_summary.value("optimized", nlohmann::json::object()).value(
            "train_keyframe", nlohmann::json::object())},
        {"optimized_pose_initial_landmark", visual_summary.value(
            "optimized_pose_initial_landmark", nlohmann::json::object()).value(
            "holdout_frame", nlohmann::json::object())},
        {"attachment", visualAttachmentJson(visual_stats)}});
    if (!improved) aggregate_return = 5;
    std::cout << "Frozen replay variant=" << variant.name << " ok=" << report.ok
              << " cost=" << report.initial_cost << " -> " << report.final_cost
              << " run=" << run << "\n";
    writeRunValidity(run, variant.name, variant_config, report);
  }
  const std::string summary_dir = cli.output + "/" + cli.dataset + "/e04_geometry_ba";
  fs::create_directories(summary_dir);
  nlohmann::json shared;
  shared["schema"] = "frozen_ba_replay_summary/v1";
  shared["frozen_input"] = cli.frozen_input;
  shared["counts"] = snapshot.input.landmarks.size() == 0 ? nlohmann::json::object() : nlohmann::json{
      {"states", initial.states.size()}, {"landmarks", initial.landmarks.size()},
      {"lidar_observations", initial.lidar_observations.size()},
      {"imu_samples", initial.imu_samples.size()}};
  shared["config"] = {
      {"max_iterations", config.optimization.max_iterations},
      {"lidar_sigma_scale", config.optimization.lidar_sigma_scale},
      {"reprojection_sigma_px", config.optimization.reprojection_sigma_px},
      {"use_metric_depth_prior", config.optimization.use_metric_depth_prior},
      {"optimize_visual_landmarks", config.optimization.optimize_visual_landmarks},
      {"min_train_observations", cli.min_train_observations},
      {"short_track_excluded_landmarks", short_track_excluded_landmarks},
      {"short_track_excluded_training_observations", short_track_excluded_observations}};
  shared["pcd_contract"] = {{"voxel_downsample", 0}, {"spatial_dedup", false},
                            {"rgb_voxel_size", 0}};
  shared["variants"] = std::move(ablation_summary);
  writeJson(summary_dir + "/" + cli.run + "_ablation_summary.json", shared.dump(2) + "\n");
  return aggregate_return;
}

void writeRunValidity(const std::string& run, const std::string& run_name,
                      const MappingConfig& config, const BaReport& report) {
  nlohmann::json validity;
  validity["schema"] = "e_run_validity/v1";
  validity["run"] = run_name;
  validity["solver"] = {{"converged", report.ok}, {"iterations", report.iterations},
                        {"cost_decreased", report.final_cost < report.initial_cost},
                        {"imu_enabled", config.optimization.use_imu},
                        {"imu_residuals", report.imu_residuals}};
  validity["covariance_computed"] = report.covariance.value("computed", false);
  validity["covariance_status"] = report.covariance.value("status", "not_requested");
  validity["metric_depth"] = {
      {"requested", config.optimization.use_metric_depth_prior},
      {"ceres_residuals", report.metric_depth_residuals},
      {"zero_factor_warning", config.optimization.use_metric_depth_prior &&
                                  report.metric_depth_residuals == 0}};
  validity["accuracy_acceptance_passed"] = false;
  validity["accuracy_reason"] =
      "No independent accuracy gate is computed by the optimizer; see external "
      "Leica/RTK/ATE reports. Cost decrease, repeatability and complete PCD rows "
      "do not establish accuracy improvement.";
  validity["pcd_contract"] = {{"rgb_voxel_size", 0.0}, {"voxel_downsample", 0.0},
                              {"spatial_dedup", false},
                              {"source_keys_preserved_by_export", true},
                              {"full_row_audit_required", true}};
  if (fs::exists(run + "/evaluation/reprojection_metrics.json")) {
    std::ifstream reproj_in(run + "/evaluation/reprojection_metrics.json");
    const auto reproj = nlohmann::json::parse(reproj_in);
    if (reproj.contains("optimized") && reproj["optimized"].is_object()) {
      const auto& holdout = reproj["optimized"].value(
          "holdout_frame", nlohmann::json::object());
      validity["holdout"] = {
          {"valid_observations", holdout.value("valid_observations", 0)},
          {"pose_query_failed", holdout.value("pose_query_failed", 0)},
          {"rmse_px", holdout.value("rmse_px", nlohmann::json())},
          {"independent_dataset", false}};
    } else {
      validity["holdout"] = {
          {"available", false},
          {"reason", "visual factors disabled or no reprojection evaluation"},
          {"independent_dataset", false}};
    }
  }
  if (fs::exists(run + "/evaluation/metric_depth_association.json")) {
    std::ifstream depth_in(run + "/evaluation/metric_depth_association.json");
    const auto depth = nlohmann::json::parse(depth_in);
    validity["metric_depth"]["association_counts"] = depth["counts"];
  }
  writeJson(run + "/evaluation/validity.json", validity.dump(2) + "\n");
}

int runOptimize(const Cli& cli, const MappingConfig& initial_config) {
  MappingConfig config = initial_config;
  if (cli.frozen_ablation) config.optimization.use_visual = true;
  if (cli.bag.empty() || cli.trajectory.empty())
    throw std::runtime_error("optimize requires --bag and --trajectory");
  Calibration cal = loadCalibration(config);
  std::cout << "Calibration camera valid=" << cal.camera.valid()
            << " fx=" << cal.camera.fx << " fy=" << cal.camera.fy
            << " cx=" << cal.camera.cx << " cy=" << cal.camera.cy
            << " size=" << cal.camera.width << "x" << cal.camera.height << "\n";
  DatasetReadOptions ro = readOptions(cli);
  ro.load_images = config.optimization.use_visual || cli.snap_keyframes_to_images;
  BagReadResult data = readRosbag(cli.bag, config, ro);
  const bool undistort_requested = config.undistort_images && !cli.no_undistort;
  const std::size_t undistorted_images = undistortDatasetImages(
      &data.dataset.cameras, &cal, undistort_requested);
  std::vector<KeyFrameState> trajectory;
  TumIoOptions tio;
  tio.T_il = cal.T_il;
  tio.input_is_lidar_origin = cli.tum_lidar_origin;
  TumReadReport tum_report;
  if (!readTum(cli.trajectory, &trajectory, &tum_report, tio) || trajectory.empty()) {
    throw std::runtime_error("Cannot read usable TUM: " + cli.trajectory +
                             " total_rows=" + std::to_string(tum_report.total_rows) +
                             " accepted=" + std::to_string(tum_report.accepted) +
                             " malformed=" + std::to_string(tum_report.malformed) +
                             " nonfinite=" + std::to_string(tum_report.nonfinite));
  }
  if (data.dataset.scans.empty()) {
    nlohmann::json diagnostic;
    diagnostic["bag_messages"] = data.bag_messages;
    diagnostic["issues"] = nlohmann::json::array();
    for (std::size_t i = 0; i < data.issues.size() && i < 12; ++i) {
      diagnostic["issues"].push_back({{"kind", data.issues[i].kind},
                                      {"detail", data.issues[i].detail},
                                      {"topic", data.issues[i].topic}});
    }
    diagnostic["topics"] = nlohmann::json::array();
    for (const auto& topic : data.topics) {
      diagnostic["topics"].push_back({{"topic", topic.topic}, {"type", topic.type},
                                       {"messages", topic.messages},
                                       {"first", topic.first_header_stamp},
                                       {"last", topic.last_header_stamp}});
    }
    throw std::runtime_error("No decoded LiDAR scans in requested optimize window: " +
                             diagnostic.dump());
  }
  if (trajectory.front().stamp > data.dataset.scans.back().header_stamp ||
      trajectory.back().stamp < data.dataset.scans.front().header_stamp)
    throw std::runtime_error("Trajectory and bag timestamps do not overlap; verify clock domain/offset");

  std::vector<double> explicit_keyframe_times;
  if (!cli.keyframe_times.empty()) {
    std::ifstream input(cli.keyframe_times);
    if (!input) throw std::runtime_error("Cannot open keyframe times: " + cli.keyframe_times);
    std::string line;
    int line_number = 0;
    while (std::getline(input, line)) {
      ++line_number;
      if (line.find_first_not_of(" \t\r\n") == std::string::npos) continue;
      try {
        std::size_t consumed = 0;
        const double t = std::stod(line, &consumed);
        if (!std::isfinite(t)) throw std::runtime_error("non-finite timestamp");
        const std::string remainder = line.substr(consumed);
        if (remainder.find_first_not_of(" \t\r\n") != std::string::npos)
          throw std::runtime_error("unexpected trailing text");
        explicit_keyframe_times.push_back(t);
      } catch (const std::exception&) {
        throw std::runtime_error("Invalid keyframe timestamp at line " +
                                 std::to_string(line_number) + ": " + line);
      }
    }
    if (explicit_keyframe_times.size() < 2)
      throw std::runtime_error("--keyframe-times requires at least two timestamps");
    for (std::size_t i = 1; i < explicit_keyframe_times.size(); ++i) {
      if (!(explicit_keyframe_times[i] > explicit_keyframe_times[i - 1]))
        throw std::runtime_error("--keyframe-times must be strictly increasing and unique");
    }
  }
  std::vector<KeyFrameState> selected;
  if (data.dataset.scans.empty()) {
    throw std::runtime_error(
        "No decoded LiDAR scans in the requested optimize window; cannot define bag time bounds");
  }
  const int requested_keyframes = explicit_keyframe_times.empty()
                                      ? std::max(2, cli.keyframes)
                                      : static_cast<int>(explicit_keyframe_times.size());
  int skipped_keyframes = 0;
  nlohmann::json keyframe_selection = nlohmann::json::array();
  const double bag_t0 = data.dataset.scans.front().header_stamp;
  const double bag_t1 = data.dataset.scans.back().header_stamp;
  if (cli.start > 0.0 && finite(data.relative_window_origin_s) &&
      std::abs(bag_t0 - (data.relative_window_origin_s + cli.start)) > 0.5) {
    throw std::runtime_error(
        "internal window-origin mismatch: first retained LiDAR header is not at "
        "relative requested start; origin=" +
        std::to_string(data.relative_window_origin_s) +
        " requested_start=" + std::to_string(data.requested_window_start_s) +
        " first_retained=" + std::to_string(bag_t0));
  }
  const double t0 = std::max(bag_t0, trajectory.front().stamp);
  const double t1 = std::min(bag_t1, trajectory.back().stamp);
  if (!(t1 > t0)) throw std::runtime_error("Bag and trajectory time ranges do not overlap");
  const int want = requested_keyframes;
  TrajectoryEvaluator dense_trajectory(trajectory);
  for (int k = 0; k < want; ++k) {
    const double t = explicit_keyframe_times.empty()
                         ? t0 + (t1 - t0) * k / (want - 1)
                         : explicit_keyframe_times[k];
    Pose3d T;
    const auto selection_query_status = dense_trajectory.query(t, &T);
    const bool outside_bag_window = t < bag_t0 || t > bag_t1;
    std::string rejection_reason = outside_bag_window
                                       ? "outside_bag_scan_window"
                                       : toString(selection_query_status);
    if (outside_bag_window || selection_query_status != TrajectoryQueryStatus::kOk) {
      ++skipped_keyframes;
      keyframe_selection.push_back(nlohmann::json{
          {"requested_index", k}, {"requested_stamp", t}, {"selected", false},
          {"reason", rejection_reason}});
      continue;
    }
    KeyFrameState s;
    s.id = k;
    s.stamp = t;
    s.T_wi = T;
    s.fixed = selected.empty();
    if (!selected.empty()) {
      const KeyFrameState& previous = selected.back();
      const double dt = t - previous.stamp;
      if (dt > 1e-6)
        s.v = (T.translation() - previous.T_wi.translation()) / dt;
    }
    selected.push_back(s);
    keyframe_selection.push_back(nlohmann::json{
        {"requested_index", k}, {"requested_stamp", t}, {"selected", true},
        {"initial_stamp", s.stamp}});
  }
  if (selected.size() < 2) throw std::runtime_error("Not enough keyframes inside trajectory coverage");

  std::vector<Timestamp> explicit_holdout_times;
  if (!cli.holdout_times.empty()) {
    std::ifstream input(cli.holdout_times);
    if (!input) throw std::runtime_error("Cannot open holdout times: " + cli.holdout_times);
    std::string line;
    while (std::getline(input, line)) {
      if (line.find_first_not_of(" \t\r\n") == std::string::npos) continue;
      std::size_t consumed = 0;
      const double t = std::stod(line, &consumed);
      if (!std::isfinite(t)) throw std::runtime_error("Non-finite holdout timestamp");
      if (line.substr(consumed).find_first_not_of(" \t\r\n") != std::string::npos)
        throw std::runtime_error("Unexpected trailing text in holdout times");
      explicit_holdout_times.push_back(t);
    }
    if (explicit_holdout_times.empty())
      throw std::runtime_error("--holdout-times requires at least one timestamp");
  }

  // Camera observations are measured at image timestamps, not at arbitrary
  // evenly spaced window times. Snap visual keyframes to a nearby loaded image
  // and re-query the dense trajectory. Unmatched states remain non-visual.
  int snapped_visual_keyframes = 0;
  if (config.optimization.use_visual || cli.snap_keyframes_to_images) {
    std::unordered_set<double> used_stamps;
    for (auto& s : selected) {
      const CameraFrame* nearest = nullptr;
      double best_dt = 0.06;
      for (const auto& camera : data.dataset.cameras) {
        if (camera.image.empty()) continue;
        const double dt = std::abs(camera.stamp - s.stamp);
        if (dt <= best_dt) {
          best_dt = dt;
          nearest = &camera;
        }
      }
      if (nearest == nullptr || !used_stamps.insert(nearest->stamp).second) continue;
      Pose3d T;
      if (dense_trajectory.query(nearest->stamp, &T) != TrajectoryQueryStatus::kOk) continue;
      s.stamp = nearest->stamp;
      s.T_wi = T;
      ++snapped_visual_keyframes;
    }
    // Recompute finite-difference velocities after the timestamp changes.
    // The first state is not left at zero: use the first forward interval,
    // while later states retain their incoming forward-difference estimate.
    for (std::size_t k = 1; k < selected.size(); ++k) {
      const double dt = selected[k].stamp - selected[k - 1].stamp;
      if (dt > 1e-6) {
        const Vector3d velocity = (selected[k].T_wi.translation() -
                                   selected[k - 1].T_wi.translation()) / dt;
        selected[k].v = velocity;
        if (k == 1) selected[0].v = velocity;
      }
    }
  }

  std::vector<KeyFrameState> aligned_reference_trajectory;
  TrajectoryEvaluator aligned_reference_evaluator;
  nlohmann::json reference_alignment = {{"enabled", false}};
  if (!cli.reference_trajectory.empty()) {
    if (config.optimization.use_visual || config.optimization.use_imu ||
        config.optimization.use_photometric || config.optimization.use_metric_depth_prior) {
      throw std::runtime_error(
          "--reference-trajectory is currently a LiDAR-only geometric experiment; "
          "disable visual/IMU/photometric/metric-depth factors");
    }
    TumIoOptions reference_io;
    reference_io.T_il = cal.T_il;
    reference_io.input_is_lidar_origin = cli.reference_trajectory_lidar_origin;
    TumReadReport reference_report;
    if (!readTum(cli.reference_trajectory, &aligned_reference_trajectory,
                 &reference_report, reference_io) ||
        aligned_reference_trajectory.empty()) {
      throw std::runtime_error("Cannot read reference TUM: " + cli.reference_trajectory);
    }
    const KeyframeTrajectoryAlignment alignment =
        alignReferenceTrajectoryToKeyframes(&aligned_reference_trajectory, selected);
    const Matrix3d& R = alignment.rotation;
    const Vector3d& t = alignment.translation;
    reference_alignment = {
        {"enabled", true},
        {"mode", "window_keyframe_position_scale_fixed_1_SE3"},
        {"source_path", cli.reference_trajectory},
        {"matched_keyframes", alignment.matched_keyframes},
        {"time_start_s", alignment.time_start_s},
        {"time_end_s", alignment.time_end_s},
        {"alignment_uses_leica", false},
        {"alignment_uses_attitude", false},
        {"query_keyframes_remain_super_lio", true},
        {"reference_used_for_map_only", true},
        {"fit_rmse_m", alignment.fit_rmse_m},
        {"fit_max_error_m", alignment.fit_max_error_m},
        {"R_row_major", {R(0,0), R(0,1), R(0,2), R(1,0), R(1,1), R(1,2),
                         R(2,0), R(2,1), R(2,2)}},
        {"t_m", {t.x(), t.y(), t.z()}},
    };
    reference_alignment["tum_read"] = {
        {"rows", reference_report.total_rows}, {"accepted", reference_report.accepted},
        {"malformed", reference_report.malformed}, {"nonfinite", reference_report.nonfinite},
        {"input_origin", cli.reference_trajectory_lidar_origin
                             ? "LiDAR_converted_to_IMU_using_T_il" : "IMU"}};
    aligned_reference_evaluator.setStates(aligned_reference_trajectory);
  }
  nlohmann::json lidar_association_diagnostics;
  BaInput initial = buildBaInput(data.dataset, selected, dense_trajectory, cal, config,
                                 &lidar_association_diagnostics,
                                 cli.reference_trajectory.empty()
                                     ? nullptr : &aligned_reference_evaluator);
  initial.imu_samples = data.dataset.imu;
  VisualAttachmentStats visual_stats;
  attachVisualObservations(&initial, data.dataset, cal, config.optimization.use_visual,
                           config.optimization.use_photometric, &visual_stats,
                           config.optimization.max_landmark_depth_sigma_m,
                           explicit_holdout_times);
  MetricDepthPriorReport metric_depth_report;
  bool metric_depth_association_attempted = false;
  if (config.optimization.use_visual && config.optimization.use_metric_depth_prior) {
    metric_depth_association_attempted = true;
    // Reuse the configured valid-source range for observation association.
    // This is not a PCD voxel/dedup operation: rejected source points never
    // enter the depth index but remain untouched in reconstruction export.
    MetricDepthPriorOptions depth_options;
    depth_options.min_lidar_range_m = config.reconstruction.min_range_m;
    depth_options.max_lidar_range_m = config.reconstruction.max_range_m;
    metric_depth_report = attachMetricDepthPriors(
        &initial, data.dataset, dense_trajectory, cal, depth_options);
    std::cout << "Metric-depth priors attached=" << metric_depth_report.attached_priors
              << " accepted_ba=" << metric_depth_report.accepted_landmarks
              << " source_points=" << metric_depth_report.source_points << "\n";
  }
  std::cout << "Associated lidar observations=" << initial.lidar_observations.size()
            << " (use_lidar=" << config.optimization.use_lidar << ")"
            << " keyframes=" << initial.states.size()
            << " requested=" << requested_keyframes
            << " skipped_unavailable=" << skipped_keyframes << "\n";
  int short_track_excluded_landmarks = 0;
  int short_track_excluded_observations = 0;
  if (cli.min_train_observations > 1) {
    for (auto& lm : initial.landmarks) {
      const int training = static_cast<int>(std::count_if(
          lm.observations.begin(), lm.observations.end(),
          [](const VisualObservation& o) { return o.train && !o.held_out_frame; }));
      if (training < cli.min_train_observations) {
        if (lm.participate_in_ba) ++short_track_excluded_landmarks;
        lm.participate_in_ba = false;
        short_track_excluded_observations += training;
      }
    }
  }
  MappingConfig cfg = config;
  if (cli.imu) cfg.optimization.use_imu = true;
  if (initial.lidar_observations.empty() && cfg.optimization.use_lidar)
    throw std::runtime_error("No associated leave-one-scan-out lidar observations; inspect trajectory/time/plane gates");
  // Weak priors are used only for the underconstrained real-data diagnostic;
  // they are not independent sensor measurements and must not be interpreted
  // as extra LIO information in accuracy claims.
  initial.add_weak_pose_prior = !cli.frozen_ablation &&
                                config.optimization.use_visual &&
                                !config.optimization.use_lidar;
  initial.pose_prior_translation_sigma = 0.2;
  initial.pose_prior_rotation_sigma = 0.02;
  if (config.optimization.initial_pose_prior_sigma_m > 0.0) {
    initial.add_weak_pose_prior = true;
    initial.pose_prior_translation_sigma =
        config.optimization.initial_pose_prior_sigma_m;
  }
  const auto variants = selectVariants(cli, cfg);
  if (cli.frozen_ablation && initial.states.size() >= 2) {
    initial.states[0].fixed = true;
    initial.states[1].fixed = true;
  }
  // Initialize all KF velocities from the supplied trajectory, including the
  // first state. Previously this recomputation ran only after visual snapping,
  // so --no-visual + --imu left the fixed first velocity at zero even when the
  // platform was moving. These are initial values only, not extra measurements.
  for (std::size_t k = 1; k < initial.states.size(); ++k) {
    const double dt = initial.states[k].stamp - initial.states[k - 1].stamp;
    if (dt <= 1e-6) continue;
    const Vector3d velocity = (initial.states[k].T_wi.translation() -
                                initial.states[k - 1].T_wi.translation()) / dt;
    initial.states[k].v = velocity;
    if (k == 1) initial.states[0].v = velocity;
  }
  if (!cli.save_frozen.empty()) {
    FrozenBaSnapshot snapshot;
    snapshot.input = initial;
    snapshot.dense_initial = trajectory;
    snapshot.calibration = cal;
    snapshot.config = cfg;
    snapshot.metadata = {
        {"source", "fresh_bag_frontend"}, {"bag", cli.bag},
        {"initial_tum", cli.trajectory},
        {"reference_trajectory", reference_alignment},
        {"window", {{"start_s", cli.start}, {"duration_s", cli.duration},
                    {"bag_t0", bag_t0}, {"bag_t1", bag_t1}}},
        {"requested_keyframes", requested_keyframes},
        {"snapped_visual_keyframes", snapped_visual_keyframes},
        {"visual_attachment", visualAttachmentJson(visual_stats)},
        {"metric_depth_association", metric_depth_association_attempted
            ? metricDepthPriorJson(metric_depth_report)
            : nlohmann::json{{"attempted", false}}},
        {"lidar_association", lidar_association_diagnostics},
    };
    std::string snapshot_error;
    if (!saveFrozenBaSnapshot(cli.save_frozen, snapshot, &snapshot_error))
      throw std::runtime_error("Failed to save --save-frozen: " + snapshot_error);
    std::cout << "Frozen BA input saved: " << cli.save_frozen << "\n";
  }
  nlohmann::json ablation_summary = nlohmann::json::array();
  int aggregate_return = 0;
  for (std::size_t variant_index = 0; variant_index < variants.size(); ++variant_index) {
    const auto& variant = variants[variant_index];
    MappingConfig variant_config = cfg;
    variant_config.optimization.use_lidar = variant.lidar;
    variant_config.optimization.use_visual = variant.visual;
    variant_config.optimization.use_imu = variant.imu;
    // Photometric residuals are opt-in; the four numerical ablation variants
    // otherwise retain their original visual-only/LiDAR/IMU semantics.
    variant_config.optimization.use_photometric =
        cli.photometric && variant_config.optimization.use_visual;
    if (cli.frozen_ablation || variants.size() > 1) {
      // Two fixed metric poses remove the monocular similarity gauge without
      // adding a trajectory prior or changing the frozen observations.
      variant_config.optimization.fix_first_pose = false;
    }
    BaInput optimized = initial;
    LocalBundleAdjuster ba;
    BaReport report = ba.optimize(variant_config, cal, &optimized);
    const std::string run = createRunDirectory(
        cli.output, cli.dataset, "e04_geometry_ba",
        cli.frozen_ablation ? cli.run + "_" + variant.name : cli.run);
  writeBaOutputs(run, initial, optimized, report, cal);
  const auto optimized_dense_states = applyKeyframeCorrections(trajectory, initial.states,
                                                                optimized.states);
  const TrajectoryEvaluator initial_dense(trajectory);
  const TrajectoryEvaluator optimized_dense(optimized_dense_states);
  writeVisualEvaluation(run, initial, optimized, cal, initial_dense, optimized_dense, visual_stats);
  writeLidarTimeAssignmentDiagnostics(run, initial, optimized, cal,
                                      report.continuous_lidar_enabled);
  writeJson(run + "/evaluation/lidar_association.json", lidar_association_diagnostics.dump(2) + "\n");
  writeJson(run + "/evaluation/reference_trajectory_alignment.json",
            reference_alignment.dump(2) + "\n");
  if (metric_depth_association_attempted) {
    nlohmann::json depth_diagnostics = metricDepthPriorJson(metric_depth_report);
    depth_diagnostics["actual_ceres_residuals_this_variant"] = report.metric_depth_residuals;
    depth_diagnostics["warning_zero_residuals"] =
        variant_config.optimization.use_visual &&
        variant_config.optimization.use_metric_depth_prior &&
        report.metric_depth_residuals == 0
            ? "Depth-prior mode was requested but zero factors entered Ceres; inspect association counts."
            : std::string();
    writeJson(run + "/evaluation/metric_depth_association.json",
              depth_diagnostics.dump(2) + "\n");
  }
  writeCalibrationReport(run + "/optimization/calibration_report.json",
                         refineCalibration(cfg, cal, optimized));
  writeTum(run + "/trajectory/initial_dense.tum", trajectory);
  writeTum(run + "/trajectory/optimized_dense.tum", optimized_dense_states);
  nlohmann::json context;
  context["bag"] = cli.bag;
  context["initial_tum"] = cli.trajectory;
  context["reference_trajectory"] = reference_alignment;
  context["window"] = {{"start_s", cli.start}, {"duration_s", cli.duration},
                       {"relative_origin_s", data.relative_window_origin_s},
                       {"requested_absolute_start_s", data.requested_window_start_s},
                       {"bag_t0", bag_t0}, {"bag_t1", bag_t1},
                       {"selection_t0", t0}, {"selection_t1", t1}};
  context["keyframes"] = {
      {"requested", requested_keyframes}, {"accepted", selected.size()},
      {"skipped_unavailable", skipped_keyframes},
      {"snap_to_images_requested",
          config.optimization.use_visual || cli.snap_keyframes_to_images},
      {"explicit_times_file", cli.keyframe_times},
      {"explicit_holdout_times_file", cli.holdout_times},
      {"snapped_to_images", snapped_visual_keyframes},
      {"initial_stamps", nlohmann::json::array()},
      {"selected_stamps", nlohmann::json::array()},
  };
  for (const auto& s : initial.states) context["keyframes"]["initial_stamps"].push_back(s.stamp);
  for (const auto& s : optimized.states) context["keyframes"]["selected_stamps"].push_back(s.stamp);
  context["frozen_ablation"] = {
      {"enabled", cli.frozen_ablation},
      {"variant", variant.name},
      {"shared_observations_across_variants", cli.frozen_ablation},
      {"fixed_state_ids", cli.frozen_ablation ? nlohmann::json({initial.states[0].id, initial.states[1].id})
                                              : nlohmann::json::array()},
      {"weak_pose_prior", initial.add_weak_pose_prior},
  };
  context["tum_read"] = {
      {"rows", tum_report.total_rows}, {"accepted", tum_report.accepted},
      {"malformed", tum_report.malformed}, {"nonfinite", tum_report.nonfinite},
      {"duplicates", tum_report.duplicates}, {"dense_states", trajectory.size()},
      {"input_origin", cli.tum_lidar_origin ? "LiDAR_converted_to_IMU_using_T_il" : "IMU"},
  };
  context["keyframe_selection"] = {
      {"requested", requested_keyframes}, {"selected", selected.size()},
      {"skipped", skipped_keyframes}, {"window_t0", t0}, {"window_t1", t1},
      {"max_interpolation_gap_s", 0.25},
      {"explicit_times", !explicit_keyframe_times.empty()},
      {"note", explicit_keyframe_times.empty()
                   ? "Snap-to-images may change selected stamps after initial selection; inspect trajectory/initial.tum for final states."
                   : "Explicit timestamps are final and are not snapped to images."},
      {"requests", std::move(keyframe_selection)}};
  context["visual_attachment"] = visualAttachmentJson(visual_stats);
  context["camera_preprocessing"] = {
      {"undistort_images_requested", undistort_requested},
      {"config_undistort_images", config.undistort_images},
      {"cli_no_undistort", cli.no_undistort},
      {"images_remapped", undistorted_images},
      {"images_undistorted", cal.camera.images_undistorted},
      {"distortion_order", "OpenCV k1,k2,p1,p2[,k3]"},
      {"distortion", cal.camera.distortion},
      {"projection_model", "pinhole_after_one_remap"},
  };
  context["factor_switches"] = {{"lidar", variant_config.optimization.use_lidar},
                                {"visual", variant_config.optimization.use_visual},
                                {"metric_depth_prior", variant_config.optimization.use_metric_depth_prior},
                                {"photometric", variant_config.optimization.use_photometric},
                                {"imu", variant_config.optimization.use_imu},
                                {"fix_keyframe_poses", cfg.optimization.fix_keyframe_poses},
                                {"optimize_visual_landmarks", cfg.optimization.optimize_visual_landmarks},
                                {"continuous_lidar_correction", cfg.optimization.continuous_lidar_correction},
                                {"plane_neighborhood_voxels", cfg.optimization.plane_neighborhood_voxels},
                                {"plane_min_range_m", cfg.optimization.plane_min_range_m},
                                {"plane_exclude_same_kf_references", cfg.optimization.plane_exclude_same_kf_references},
                                {"lidar_translation_only", cfg.optimization.lidar_translation_only},
                                {"min_visual_kf_observations", cfg.optimization.min_visual_kf_observations},
                                {"min_lidar_kf_observations", cfg.optimization.min_lidar_kf_observations},
                                {"lidar_train_scan_parity", cfg.optimization.lidar_train_scan_parity},
                                {"lidar_reference_scan_parity", cfg.optimization.lidar_reference_scan_parity},
                                {"lidar_train_only_keyframe_span", cfg.optimization.lidar_train_only_keyframe_span},
                                {"initial_pose_prior_sigma_m", cfg.optimization.initial_pose_prior_sigma_m},
                                {"min_train_observations", cli.min_train_observations},
                                {"short_track_excluded_landmarks", short_track_excluded_landmarks},
                                {"short_track_excluded_training_observations", short_track_excluded_observations},
                                {"weak_pose_prior", initial.add_weak_pose_prior}};
  context["configuration"] = {
      {"config_path", cli.config},
      {"calibration_yaml", cfg.calibration_yaml},
      {"extrinsic_yaml", cfg.extrinsic_yaml},
      {"image_offset_s", cfg.time.image_offset_s},
      {"imu_acc_scale", cfg.time.imu_acc_scale},
      {"max_landmark_depth_sigma_m", cfg.optimization.max_landmark_depth_sigma_m},
      {"reprojection_sigma_px", cfg.optimization.reprojection_sigma_px},
      {"huber_reprojection_px", cfg.optimization.huber_reprojection_px},
      {"huber_lidar_sigma_m", cfg.optimization.huber_lidar_sigma},
      {"lidar_huber_semantics",
       "metric plane-residual threshold in meters; normalized delta = "
       "huber_lidar_sigma_m / (obs.sigma * max(obs.weight, 1e-6))"},
      {"lidar_sigma_scale", cfg.optimization.lidar_sigma_scale},
      {"max_scans", cli.max_scans},
  };
  context["pcd_export"] = {{"requested", !cli.no_export_pcd},
                           {"reason", cli.no_export_pcd ? "diagnostic_only" : "default_full_export"},
                           {"voxel_downsample", 0.0}, {"spatial_dedup", false}};
  writeJson(run + "/evaluation/run_context.json", context.dump(2) + "\n");
  if (!cli.no_export_pcd) {
    exportClouds(run, data.dataset, initial_dense, optimized_dense, cal,
                 variant_config, false);
  }
  const bool improved = report.final_cost < report.initial_cost;
  makeRunManifest(run, improved ? (report.ok ? "OK" : "COST_IMPROVED_NOT_CONVERGED")
                                : "FAILED", "e04_geometry_ba", variant_config,
                  {cli.bag + "/metadata.yaml", cli.trajectory, cli.reference_trajectory,
                   cli.keyframe_times, cli.holdout_times, cli.frozen_input});
  nlohmann::json visual_summary = nlohmann::json::object();
  const std::string visual_path = run + "/evaluation/reprojection_metrics.json";
  if (fs::exists(visual_path)) {
    visual_summary = nlohmann::json::parse(std::ifstream(visual_path));
  }
  ablation_summary.push_back({
      {"variant", variant.name}, {"run", run}, {"ok", report.ok},
      {"iterations", report.iterations}, {"initial_cost", report.initial_cost},
      {"final_cost", report.final_cost}, {"improved", improved},
      {"lidar_residuals", report.lidar_residuals},
      {"visual_residuals", report.visual_residuals},
      {"metric_depth_residuals", report.metric_depth_residuals},
      {"imu_residuals", report.imu_residuals},
      {"imu_intervals", report.imu_intervals},
      {"imu_initialization", report.imu_initialization},
      {"imu_bias_linearization", report.imu_bias_linearization},
      {"covariance", report.covariance},
      {"holdout", visual_summary.value("optimized", nlohmann::json::object()).value(
          "holdout_frame", nlohmann::json::object())},
      {"training", visual_summary.value("optimized", nlohmann::json::object()).value(
          "train_keyframe", nlohmann::json::object())},
      {"attachment", visual_summary.value("attachment", nlohmann::json::object())},
      {"metric_depth_association", metric_depth_association_attempted
          ? metricDepthPriorJson(metric_depth_report, false)
          : nlohmann::json{{"attempted", false}}},
  });
  if (!improved) aggregate_return = 5;
  std::cout << "Optimization variant=" << variant.name << " ok=" << report.ok
            << " cost=" << report.initial_cost << " -> " << report.final_cost
            << " run=" << run << "\n";
  writeRunValidity(run, variant.name, variant_config, report);
  }
  if (cli.frozen_ablation) {
    const std::string summary_dir = cli.output + "/" + cli.dataset +
                                    "/e04_geometry_ba";
    fs::create_directories(summary_dir);
    nlohmann::json shared;
    shared["design"] = "One front-end attachment and one copied BaInput; only factor switches differ";
    shared["requested_keyframes"] = requested_keyframes;
    shared["accepted_keyframes"] = initial.states.size();
    shared["landmarks"] = initial.landmarks.size();
    shared["lidar_observations"] = initial.lidar_observations.size();
    shared["imu_samples"] = initial.imu_samples.size();
    shared["fixed_state_ids"] = {initial.states[0].id, initial.states[1].id};
    shared["pcd_contract"] = {{"voxel_downsample", 0}, {"spatial_dedup", false},
                             {"rgb_voxel_size", 0}};
    shared["variants"] = std::move(ablation_summary);
    writeJson(summary_dir + "/" + cli.run + "_ablation_summary.json", shared.dump(2) + "\n");
  }
  return aggregate_return;
}

void writeLidarTimeAssignmentDiagnostics(
    const std::string& run_dir, const BaInput& initial, const BaInput& optimized,
    const Calibration& cal, bool continuous_lidar_enabled) {
  std::unordered_map<KfId, const KeyFrameState*> initial_poses, optimized_poses;
  for (const auto& state : initial.states) initial_poses[state.id] = &state;
  for (const auto& state : optimized.states) optimized_poses[state.id] = &state;
  struct Bucket {
    std::uint64_t count{0};
    double initial_abs_sum{0.0};
    double optimized_abs_sum{0.0};
    double max_abs_dt{0.0};
  };
  // Edges in seconds from the assigned keyframe to the raw point measurement.
  const std::vector<double> edges = {0.05, 0.10, 0.20, 0.30, 0.45, 0.60};
  std::vector<Bucket> buckets(edges.size() + 1);
  Bucket all;
  for (std::size_t i = 0; i < initial.lidar_observations.size(); ++i) {
    const auto& a = initial.lidar_observations[i];
    const auto& b = optimized.lidar_observations[i];
    const auto kf = initial_poses.find(a.kf);
    if (kf == initial_poses.end()) continue;
    const double dt = std::abs(a.point_stamp - kf->second->stamp);
    std::size_t index = edges.size();
    for (std::size_t e = 0; e < edges.size(); ++e) {
      if (dt <= edges[e]) { index = e; break; }
    }
    const Vector3d p_i = a.has_reference_motion ? a.p_i_reference : cal.T_il * a.p_l;
    const double r0 = a.plane_normal.dot(kf->second->T_wi * p_i - a.plane_point);
    const auto kf1 = optimized_poses.find(a.kf);
    const Pose3d T1 = kf1 == optimized_poses.end() ? kf->second->T_wi : kf1->second->T_wi;
    const double r1 = b.plane_normal.dot(T1 * p_i - b.plane_point);
    for (Bucket* bucket : {&all, &buckets[index]}) {
      ++bucket->count;
      bucket->initial_abs_sum += std::abs(r0);
      bucket->optimized_abs_sum += std::abs(r1);
      bucket->max_abs_dt = std::max(bucket->max_abs_dt, dt);
    }
  }
  struct ContinuousBucket {
    std::uint64_t count{0};
    double initial_abs_sum{0.0}, optimized_abs_sum{0.0};
    double initial_sq_sum{0.0}, optimized_sq_sum{0.0};
  };
  ContinuousBucket continuous_all;
  std::map<int, ContinuousBucket> continuous_by_scan_parity;
  if (continuous_lidar_enabled) {
    const auto& states = initial.states;
    for (std::size_t i = 0; i < initial.lidar_observations.size(); ++i) {
      const auto& a = initial.lidar_observations[i];
      const auto assigned = initial_poses.find(a.kf);
      if (assigned == initial_poses.end()) continue;
      const Vector3d p_i = a.has_reference_motion ? a.p_i_reference : cal.T_il * a.p_l;
      const Vector3d p_w0 = assigned->second->T_wi * p_i;
      int ia = 0, ib = 0;
      double alpha = 0.0;
      auto upper = std::lower_bound(states.begin(), states.end(), a.point_stamp,
          [](const KeyFrameState& s, double t) { return s.stamp < t; });
      if (upper == states.begin()) ia = ib = 0;
      else if (upper == states.end()) ia = ib = static_cast<int>(states.size()) - 1;
      else {
        ib = static_cast<int>(upper - states.begin());
        ia = ib - 1;
        const double dt = states[ib].stamp - states[ia].stamp;
        if (dt > 1e-6) {
          alpha = std::clamp((a.point_stamp - states[ia].stamp) / dt, 0.0, 1.0);
          if (alpha <= 1e-9) ib = ia;
          else if (alpha >= 1.0 - 1e-9) { ia = ib; alpha = 0.0; }
        } else ia = ib;
      }
      const Vector3d qa0 = states[ia].T_wi.inverse() * p_w0;
      const Vector3d qb0 = states[ib].T_wi.inverse() * p_w0;
      const auto pose_world = [](const Pose3d& T, const Vector3d& q) { return T * q; };
      const Vector3d pw_i0 = (1.0 - alpha) * pose_world(states[ia].T_wi, qa0) +
                             alpha * pose_world(states[ib].T_wi, qb0);
      const auto oa = optimized_poses.find(states[ia].id);
      const auto ob = optimized_poses.find(states[ib].id);
      if (oa == optimized_poses.end() || ob == optimized_poses.end()) continue;
      const Vector3d pw_i1 = (1.0 - alpha) * pose_world(oa->second->T_wi, qa0) +
                             alpha * pose_world(ob->second->T_wi, qb0);
      const double r0 = a.plane_normal.dot(pw_i0 - a.plane_point);
      const double r1 = a.plane_normal.dot(pw_i1 - a.plane_point);
      for (ContinuousBucket* b : {&continuous_all,
                                  &continuous_by_scan_parity[static_cast<int>(a.scan_id % 2)]}) {
        ++b->count;
        b->initial_abs_sum += std::abs(r0);
        b->optimized_abs_sum += std::abs(r1);
        b->initial_sq_sum += r0 * r0;
        b->optimized_sq_sum += r1 * r1;
      }
    }
  }
  const auto continuous_json = [](const ContinuousBucket& b) {
    return nlohmann::json{
        {"count", b.count},
        {"initial_mean_abs_m", b.count ? b.initial_abs_sum / b.count : 0.0},
        {"optimized_mean_abs_m", b.count ? b.optimized_abs_sum / b.count : 0.0},
        {"initial_rms_m", b.count ? std::sqrt(b.initial_sq_sum / b.count) : 0.0},
        {"optimized_rms_m", b.count ? std::sqrt(b.optimized_sq_sum / b.count) : 0.0}};
  };
  nlohmann::json j;
  j["continuous_time_bracket"] = {
      {"enabled", continuous_lidar_enabled},
      {"model", "Same world-left correction blend as ContinuousLidarPlaneFactor; "
                "qa0/qb0 and alpha are recomputed from the initial keyframes."},
      {"overall", continuous_json(continuous_all)},
      {"by_scan_id_parity", nlohmann::json::object()}};
  for (const auto& [parity, bucket] : continuous_by_scan_parity)
    j["continuous_time_bracket"]["by_scan_id_parity"][std::to_string(parity)] =
        continuous_json(bucket);

  const auto bucket_json = [](const Bucket& bucket) {
    nlohmann::json j;
    j["count"] = bucket.count;
    j["mean_abs_initial_point_to_plane_m"] =
        bucket.count ? bucket.initial_abs_sum / bucket.count : 0.0;
    j["mean_abs_optimized_point_to_plane_m"] =
        bucket.count ? bucket.optimized_abs_sum / bucket.count : 0.0;
    j["max_abs_dt_s"] = bucket.max_abs_dt;
    return j;
  };
  j["model"] = "Legacy endpoint diagnostics use the assigned nearest keyframe for "
               "both initial and optimized poses. See continuous_time_bracket for "
               "the actual point-time correction model. p_i_reference retains "
               "frozen initial intra-scan deskew.";
  j["overall"] = bucket_json(all);
  j["by_abs_point_to_keyframe_dt_s"] = nlohmann::json::array();
  double lower = 0.0;
  for (std::size_t i = 0; i < buckets.size(); ++i) {
    nlohmann::json item = bucket_json(buckets[i]);
    item["lower_exclusive_s"] = lower;
    if (i < edges.size()) {
      item["upper_inclusive_s"] = edges[i];
      lower = edges[i];
    } else {
      item["upper_inclusive_s"] = nullptr;
    }
    j["by_abs_point_to_keyframe_dt_s"].push_back(std::move(item));
  }
  std::ofstream out(run_dir + "/evaluation/lidar_time_assignment.json");
  out << j.dump(2) << '\n';
}

int runReconstruct(const Cli& cli, const MappingConfig& config) {
  if (cli.bag.empty()) throw std::runtime_error("reconstruct requires --bag");
  Calibration cal = loadCalibration(config);
  DatasetReadOptions ro = readOptions(cli);
  ro.load_images = cli.color;
  if (cli.color) {
    // Color-only temporal context must not change scan selection or geometry.
    // A wider fill window needs matching extra images at the sequence edges.
    const double required_context = std::max(
        0.0, config.reconstruction.color_fill_candidate_time_window_s);
    ro.camera_pre_context_s = std::max(
        config.reconstruction.color_image_pre_context_s, required_context);
    ro.camera_post_context_s = std::max(
        config.reconstruction.color_image_post_context_s, required_context);
  }
  BagReadResult data = readRosbag(cli.bag, config, ro);
  const std::uint64_t decoded_lidar_points = std::accumulate(
      data.dataset.scans.begin(), data.dataset.scans.end(), std::uint64_t{0},
      [](std::uint64_t sum, const RawScan& scan) { return sum + scan.points.size(); });
  if (data.dataset.scans.empty() || decoded_lidar_points == 0) {
    throw std::runtime_error(
        "reconstruct decoded zero LiDAR scans/points in the requested time window; "
        "refusing to label an empty cloud as a successful reconstruction. "
        "Check ROS message type support and time filters.");
  }
  const bool undistort_requested = config.undistort_images && !cli.no_undistort;
  const std::size_t undistorted_images = undistortDatasetImages(
      &data.dataset.cameras, &cal, undistort_requested);
  std::vector<KeyFrameState> initial_states, optimized_states;
  TumIoOptions tio;
  tio.T_il = cal.T_il;
  tio.input_is_lidar_origin = cli.tum_lidar_origin;
  if (!cli.initial_trajectory.empty()) {
    if (!readTum(cli.initial_trajectory, &initial_states, nullptr, tio)) throw std::runtime_error("bad initial TUM");
  } else if (!cli.trajectory.empty()) {
    if (!readTum(cli.trajectory, &initial_states, nullptr, tio)) throw std::runtime_error("bad initial TUM");
  } else throw std::runtime_error("reconstruct needs --initial or --trajectory");
  if (!cli.optimized_trajectory.empty()) {
    if (!readTum(cli.optimized_trajectory, &optimized_states, nullptr, tio)) throw std::runtime_error("bad optimized TUM");
  } else optimized_states = initial_states;
  if (!cli.scan_id_map.empty() && cli.optimized_pcd.empty())
    throw std::runtime_error("--scan-id-map requires --optimized-pcd");
  const auto scan_id_map = readScanIdMap(cli.scan_id_map);
  const std::string run = createRunDirectory(cli.output, cli.dataset, "e09_reconstruction", cli.run);
  if (cli.optimized_pcd.empty()) {
    exportClouds(run, data.dataset, TrajectoryEvaluator(initial_states),
                 TrajectoryEvaluator(optimized_states), cal, config, cli.color);
  } else {
    exportCloudsExternalPcd(run, data.dataset, TrajectoryEvaluator(initial_states),
                            TrajectoryEvaluator(optimized_states), cal, config, cli.color,
                            cli.optimized_pcd, scan_id_map);
  }
  nlohmann::json context;
  context["initial_tum"] = cli.initial_trajectory.empty() ? cli.trajectory : cli.initial_trajectory;
  context["optimized_tum"] = cli.optimized_trajectory.empty()
                                 ? context["initial_tum"].get<std::string>()
                                 : cli.optimized_trajectory;
  context["camera_preprocessing"] = {
      {"undistort_images_requested", undistort_requested},
      {"config_undistort_images", config.undistort_images},
      {"cli_no_undistort", cli.no_undistort},
      {"images_remapped", undistorted_images},
      {"images_undistorted", cal.camera.images_undistorted},
      {"distortion", cal.camera.distortion},
  };
  context["pcd_export"] = {{"voxel_downsample", 0.0}, {"spatial_dedup", false},
                           {"rgb_voxel_size", 0.0}, {"keep_duplicate_source_points", true}};
  context["geometry_source"] = cli.optimized_pcd.empty()
      ? "reconstructed from initial/optimized trajectories"
      : cli.optimized_pcd;
  context["scan_id_mapping"] = cli.scan_id_map.empty()
      ? nlohmann::json{{"mode", "identity"},
                       {"semantics", "external and reconstructed scan IDs must be identical"}}
      : nlohmann::json{{"mode", "explicit_global_to_local"},
                       {"path", cli.scan_id_map},
                       {"entries", scan_id_map.size()},
                       {"semantics", "JSON global/external scan ID to selected dataset local scan ID; no numeric offset guessing"}};
  context["trajectory_semantics"] = {
      {"input_origin", cli.tum_lidar_origin ? "LiDAR_converted_to_IMU_using_T_il" : "IMU"},
      {"initial", "Trajectory supplied by --initial/--trajectory"},
      {"optimized", cli.optimized_trajectory.empty()
                        ? "Same supplied trajectory as initial; no BA correction applied"
                        : "Trajectory supplied by --optimized; no E full-sequence BA implied"}};
  context["color"] = {
      {"enabled", cli.color},
      {"selection_mode", config.reconstruction.color_selection},
      {"max_normal_views", config.reconstruction.color_max_views},
      {"consensus_min_views", config.reconstruction.color_consensus_min_views},
      {"conflict_distance_rgb", config.reconstruction.color_conflict_distance_rgb},
      {"incidence_min_cos", config.reconstruction.color_incidence_min_cos},
      {"candidate_time_window_s", config.reconstruction.color_candidate_time_window_s},
      {"fill_candidate_time_window_s", config.reconstruction.color_fill_candidate_time_window_s},
      {"image_pre_context_s", config.reconstruction.color_image_pre_context_s},
      {"image_post_context_s", config.reconstruction.color_image_post_context_s},
      {"loaded_images", data.dataset.cameras.size()},
      {"occlusion_experimental_enabled",
       config.reconstruction.color_occlusion_check &&
           config.reconstruction.color_occlusion_margin_m > 0.0},
      {"occlusion_margin_m", config.reconstruction.color_occlusion_margin_m},
      {"occlusion_local_window_s", config.reconstruction.color_occlusion_local_window_s},
      {"occlusion_verified", false}};
  writeJson(run + "/evaluation/run_context.json", context.dump(2) + "\n");
  makeRunManifest(run, "OK", "e09_reconstruction", config,
                  {cli.bag + "/metadata.yaml", cli.trajectory, cli.initial_trajectory,
                   cli.optimized_trajectory, cli.optimized_pcd, cli.scan_id_map});
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Cli cli = parse(argc, argv);
    if (cli.command == "--help" || cli.command.empty()) { usage(); return 0; }
    MappingConfig config = configFromCli(cli);
    for (int i = 0; i < argc; ++i) config.command_line.emplace_back(argv[i]);
    if (!cli.calibration.empty()) config.calibration_yaml = cli.calibration;
    if (cli.command == "audit") return runAudit(cli, config);
    if (cli.command == "synthetic") return runSynthetic(cli, config);
    if (cli.command == "optimize") {
      if (!cli.frozen_input.empty()) return runFrozenReplay(cli);
      return runOptimize(cli, config);
    }
    if (cli.command == "reconstruct") return runReconstruct(cli, config);
    usage();
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "E_ERROR: " << e.what() << "\n";
    return 1;
  }
}
