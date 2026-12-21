#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "super_livo_visual_c/frontend/metric_tracking.hpp"
#include "super_livo_visual_c/frontend/pyramid.hpp"
#include "super_livo_visual_c/pipeline/visual_c_pipeline.hpp"

namespace superlivo_c {

class MetricFrontendTestAccess {
 public:
  static std::vector<std::int64_t> hideLeadingPoints(
      MetricFrontend& frontend, size_t count) {
    auto& points = frontend.points_;
    count = std::min(count, points.size());
    for (size_t i = 0; i < count; ++i) {
      auto hidden = std::make_shared<MetricFrontend::Host>();
      hidden->stamp = points[i].host->stamp;
      hidden->lio_generation = points[i].host->lio_generation;
      hidden->T_w_c = Eigen::Isometry3d::Identity();
      hidden->T_w_c.linear() =
          Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitY()).toRotationMatrix();
      points[i].host = hidden;
    }
    std::vector<std::int64_t> visible_ids;
    for (size_t i = count; i < points.size(); ++i) {
      visible_ids.push_back(points[i].id);
    }
    return visible_ids;
  }

  static std::vector<std::int64_t> pointIds(MetricFrontend& frontend) {
    std::vector<std::int64_t> ids;
    ids.reserve(frontend.points_.size());
    for (const auto& point : frontend.points_) ids.push_back(point.id);
    return ids;
  }

  static bool allPointsUseHostGeneration(MetricFrontend& frontend,
                                         std::uint64_t generation,
                                         double minimum_stamp) {
    if (frontend.points_.empty()) return false;
    for (const auto& point : frontend.points_) {
      if (!point.host || point.host->lio_generation != generation ||
          point.host->stamp < minimum_stamp) {
        return false;
      }
    }
    return true;
  }

  static void resetMapForTest(MetricFrontend& frontend) {
    frontend.resetMap(1, "test_id_allocation_setup");
  }

  static void invalidateFirstHostPyramid(MetricFrontend& frontend) {
    ASSERT_FALSE(frontend.hosts_.empty());
    frontend.hosts_.front()->pyr.reset();
  }

  static void ageFirstHost(MetricFrontend& frontend, double stamp) {
    ASSERT_FALSE(frontend.hosts_.empty());
    frontend.hosts_.front()->stamp = stamp;
  }

  static void moveFirstHost(MetricFrontend& frontend, double x) {
    ASSERT_FALSE(frontend.hosts_.empty());
    frontend.hosts_.front()->T_w_c.translation().x() = x;
  }

  static size_t usableReferences(MetricFrontend& frontend, double stamp,
                                 double current_x = 0.0) {
    Eigen::Isometry3d T_wc = Eigen::Isometry3d::Identity();
    T_wc.translation().x() = current_x;
    return frontend.selectHostReferences(stamp, T_wc, 1).size();
  }

  static void setNextPointId(MetricFrontend& frontend, std::int64_t id) {
    frontend.next_point_id_ = id;
  }

  static std::int64_t nextPointId(const MetricFrontend& frontend) {
    return frontend.next_point_id_;
  }

  static int leadingFailureTotal(MetricFrontend& frontend, size_t count) {
    int total = 0;
    for (size_t i = 0; i < std::min(count, frontend.points_.size()); ++i) {
      total += frontend.points_[i].consecutive_failures;
    }
    return total;
  }
};

}  // namespace superlivo_c

namespace {

using superlivo_c::MetricFrontend;
using superlivo_c::MetricFrameReport;
using superlivo_c::MetricPose;
using superlivo_c::MetricTrackingOptions;
using superlivo_c::Pinhole;
using superlivo_c::Pyramid;
using superlivo_c::PyramidPtr;
using superlivo_c::SelectorOptions;
using superlivo_c::StereoDepthOptions;
using superlivo_c::TrackerOptions;
using superlivo_c::KeyframeOptions;
using superlivo_c::ParamSource;
using superlivo_c::VisualCPipeline;
using superlivo_c::interpolateMetricPoseHistory;

class MemoryParams final : public ParamSource {
 public:
  std::unordered_map<std::string, bool> bools;
  std::unordered_map<std::string, int> ints;
  std::unordered_map<std::string, double> doubles;
  std::unordered_map<std::string, std::string> strings;

  bool getBool(const std::string& name, bool def) override {
    const auto it = bools.find(name);
    return it == bools.end() ? def : it->second;
  }
  int getInt(const std::string& name, int def) override {
    const auto it = ints.find(name);
    return it == ints.end() ? def : it->second;
  }
  double getDouble(const std::string& name, double def) override {
    const auto it = doubles.find(name);
    return it == doubles.end() ? def : it->second;
  }
  std::string getString(const std::string& name,
                        const std::string& def) override {
    const auto it = strings.find(name);
    return it == strings.end() ? def : it->second;
  }
  std::vector<double> getDoubleArray(
      const std::string& name, const std::vector<double>& def) override {
    const auto it = arrays.find(name);
    return it == arrays.end() ? def : it->second;
  }
  std::unordered_map<std::string, std::vector<double>> arrays;
};

cv::Mat makeMotionImage() {
  cv::Mat image(240, 320, CV_32FC1);
  for (int y = 0; y < image.rows; ++y) {
    for (int x = 0; x < image.cols; ++x) {
      const double v = 128.0 +
          18.0 * std::sin(2.0 * M_PI * x / 41.0) *
              std::cos(2.0 * M_PI * y / 37.0) +
          13.0 * std::sin(2.0 * M_PI * x / 23.0 + 0.7) *
              std::cos(2.0 * M_PI * y / 19.0 + 0.3) +
          8.0 * std::sin(2.0 * M_PI * x / 11.0 + 1.1);
      image.at<float>(y, x) = static_cast<float>(v);
    }
  }
  image.convertTo(image, CV_8U);
  return image;
}

cv::Mat translatedMotionImage(const cv::Mat& host_image, const Pinhole& cam,
                              double camera_x_m) {
  cv::Mat map1(host_image.size(), CV_32FC1);
  cv::Mat map2(host_image.size(), CV_32FC1);
  Eigen::Isometry3d T_w_c = Eigen::Isometry3d::Identity();
  T_w_c.translation().x() = camera_x_m;
  for (int y = 0; y < host_image.rows; ++y) {
    for (int x = 0; x < host_image.cols; ++x) {
      const Eigen::Vector3d d_cur =
          cam.unprojectNormalized(static_cast<double>(x),
                                  static_cast<double>(y));
      const Eigen::Vector3d p_cur = d_cur * (5.0 / d_cur.z());
      const Eigen::Vector2d uv_host = cam.project(T_w_c * p_cur);
      map1.at<float>(y, x) = static_cast<float>(uv_host.x());
      map2.at<float>(y, x) = static_cast<float>(uv_host.y());
    }
  }
  cv::Mat current;
  cv::remap(host_image, current, map1, map2, cv::INTER_LINEAR,
            cv::BORDER_REFLECT101);
  return current;
}

Eigen::Isometry3d poseAt(double x) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(x, 0.0, 0.0);
  return T;
}

TEST(MetricPoseHistory, InterpolatesInsideBracketsOnly) {
  const std::vector<std::pair<double, Eigen::Isometry3d>> history{
      {10.0, poseAt(0.0)}, {10.2, poseAt(2.0)}};
  Eigen::Isometry3d T;
  ASSERT_TRUE(interpolateMetricPoseHistory(history, 10.1, 0.3, T));
  EXPECT_NEAR(T.translation().x(), 1.0, 1e-12);
  EXPECT_TRUE(interpolateMetricPoseHistory(history, 10.0, 0.3, T));
  EXPECT_TRUE(interpolateMetricPoseHistory(history, 10.2, 0.3, T));
  EXPECT_FALSE(interpolateMetricPoseHistory(history, 9.999, 0.3, T));
  EXPECT_FALSE(interpolateMetricPoseHistory(history, 10.201, 0.3, T));
  EXPECT_FALSE(interpolateMetricPoseHistory(history, 10.1, 0.1, T));
  EXPECT_FALSE(interpolateMetricPoseHistory(history, 10.1, 0.0, T));
}

TEST(MetricPoseHistory, RejectsCorruptAndNonMonotonicHistory) {
  std::vector<std::pair<double, Eigen::Isometry3d>> history{
      {10.0, poseAt(0.0)}, {10.1, poseAt(1.0)}, {10.2, poseAt(2.0)}};
  Eigen::Isometry3d T;
  history[1].second.translation().y() =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(interpolateMetricPoseHistory(history, 10.05, 0.3, T));
  history[1].second = poseAt(1.0);
  history[2].first = 10.05;
  EXPECT_FALSE(interpolateMetricPoseHistory(history, 10.07, 0.3, T));
}

class MetricLifecycleTest : public ::testing::Test {
 protected:
  void SetUp() override {
    cam_ = Pinhole(200.0, 200.0, 160.0, 120.0, 320, 240, {});
    SelectorOptions selector;
    selector.min_gradient = 10.0f;
    selector.max_points = 300;
    metric_.use_external_depth = true;
    metric_.min_host_interval_s = 0.0;
    metric_.retire_after_consecutive_failures = 100;
    metric_.reset_after_consecutive_tracking_failures = 3;
    metric_.rotation_prior_weight = 0.0;
    frontend_ = std::make_unique<MetricFrontend>(
        cam_, Eigen::Isometry3d::Identity(), TrackerOptions(), selector,
        KeyframeOptions(), StereoDepthOptions(), metric_);
    frontend_->setPoseCallback([](double stamp, MetricPose& out) {
      out.stamp = stamp;
      out.generation = 1;
      out.T_w_i = Eigen::Isometry3d::Identity();
      out.T_i_c = Eigen::Isometry3d::Identity();
      return true;
    });
    frontend_->setDepthCallback([](double, const Eigen::Vector2d&, double& z,
                                   double& variance) {
      z = 5.0;
      variance = 0.01;
      return true;
    });
    cv::Mat texture(240, 320, CV_8UC1, cv::Scalar(40));
    for (int y = 8; y < texture.rows - 8; y += 12) {
      for (int x = 8; x < texture.cols - 8; x += 12) {
        cv::circle(texture, {x, y}, 3, 220, -1);
      }
    }
    textured_ = Pyramid::build(texture, 3);

    motion_image_ = makeMotionImage();
    cv::Mat blank(240, 320, CV_8UC1, cv::Scalar(40));
    blank_ = Pyramid::build(blank, 3);
  }

  PyramidPtr translatedTexture(double camera_x_m) const {
    return Pyramid::build(
        translatedMotionImage(motion_image_, cam_, camera_x_m), 3);
  }

  Pinhole cam_;
  MetricTrackingOptions metric_;
  std::unique_ptr<MetricFrontend> frontend_;
  cv::Mat motion_image_;
  PyramidPtr textured_;
  PyramidPtr blank_;
};

TEST_F(MetricLifecycleTest, SeedsWithoutLegacyBootstrap) {
  const MetricFrameReport first = frontend_->processFrame(10.0, textured_);
  ASSERT_TRUE(first.pose_valid);
  EXPECT_GT(first.new_points, 10);
  EXPECT_GT(frontend_->activePointCount(), 10u);
  EXPECT_EQ(first.map_generation, 1u);
  EXPECT_TRUE(first.T_i_c.matrix().isApprox(Eigen::Isometry3d::Identity().matrix()));
}

TEST_F(MetricLifecycleTest, PersistentFailureRebuildsGenerationAndReseeds) {
  ASSERT_GT(frontend_->processFrame(10.0, textured_).new_points, 10);
  const std::uint64_t seeded_generation = frontend_->mapGeneration();
  const auto old_ids =
      superlivo_c::MetricFrontendTestAccess::pointIds(*frontend_);
  ASSERT_FALSE(old_ids.empty());
  MetricFrameReport reset;
  bool saw_reset = false;
  for (int i = 1; i <= 4; ++i) {
    reset = frontend_->processFrame(10.0 + 0.1 * i, blank_);
    if (reset.map_reset) saw_reset = true;
  }
  EXPECT_TRUE(saw_reset);
  EXPECT_GT(frontend_->mapGeneration(), seeded_generation);
  EXPECT_EQ(reset.new_points, 0);
  EXPECT_EQ(reset.snapshot.observations.size(), 0u);
  const MetricFrameReport recovered =
      frontend_->processFrame(10.6, textured_);
  EXPECT_GT(recovered.new_points, 0);
  const auto new_ids =
      superlivo_c::MetricFrontendTestAccess::pointIds(*frontend_);
  ASSERT_FALSE(new_ids.empty());
  for (const auto id : new_ids) {
    EXPECT_EQ(std::find(old_ids.begin(), old_ids.end(), id), old_ids.end())
        << "map reset reused an old landmark ID";
  }
  for (const auto& obs : recovered.snapshot.observations) {
    EXPECT_GT(obs.generation, seeded_generation);
  }
}

TEST_F(MetricLifecycleTest, ConsecutiveResetsAdvanceGenerationAndNeverReuseIds) {
  ASSERT_GT(frontend_->processFrame(10.0, textured_).new_points, 10);
  std::vector<std::int64_t> all_old_ids =
      superlivo_c::MetricFrontendTestAccess::pointIds(*frontend_);
  std::uint64_t previous_generation = frontend_->mapGeneration();

  for (int round = 0; round < 2; ++round) {
    MetricFrameReport reset;
    bool saw_reset = false;
    for (int i = 1; i <= 4; ++i) {
      reset = frontend_->processFrame(11.0 + round + 0.1 * i, blank_);
      saw_reset = saw_reset || reset.map_reset;
    }
    ASSERT_TRUE(saw_reset);
    ASSERT_GT(frontend_->mapGeneration(), previous_generation);

    const MetricFrameReport recovered =
        frontend_->processFrame(11.6 + round, textured_);
    ASSERT_GT(recovered.new_points, 0);
    const auto current_ids =
        superlivo_c::MetricFrontendTestAccess::pointIds(*frontend_);
    ASSERT_FALSE(current_ids.empty());
    for (const auto id : current_ids) {
      EXPECT_EQ(std::find(all_old_ids.begin(), all_old_ids.end(), id),
                all_old_ids.end())
          << "reset round " << round << " reused landmark ID " << id;
      all_old_ids.push_back(id);
    }
    const MetricFrameReport tracked =
        frontend_->processFrame(11.7 + round, textured_);
    for (const auto& obs : tracked.snapshot.observations) {
      EXPECT_EQ(obs.generation, frontend_->mapGeneration());
    }
    previous_generation = frontend_->mapGeneration();
  }
}

TEST_F(MetricLifecycleTest, TwoCResetsThenLioResetKeepOneContinuousGenerationChain) {
  std::uint64_t lio_generation = 1;
  double camera_x = 0.0;
  double minimum_allowed_depth_stamp = 10.0;
  std::vector<double> depth_query_stamps;
  frontend_->setPoseCallback([&](double stamp, MetricPose& out) {
    out.stamp = stamp;
    out.generation = lio_generation;
    out.T_w_i = Eigen::Isometry3d::Identity();
    out.T_w_i.translation().x() = camera_x;
    out.T_i_c = Eigen::Isometry3d::Identity();
    return true;
  });
  frontend_->setDepthCallback([&](double stamp, const Eigen::Vector2d&, double& z,
                                  double& variance) {
    EXPECT_GE(stamp, minimum_allowed_depth_stamp);
    depth_query_stamps.push_back(stamp);
    z = 5.0;
    variance = 0.01;
    return true;
  });

  struct GenerationSnapshot {
    std::uint64_t map_generation;
    std::uint64_t lio_generation;
    double minimum_host_stamp;
    std::vector<superlivo_c::ReprojectionObservation> observations;
  };
  std::vector<GenerationSnapshot> chain;
  ASSERT_GT(frontend_->processFrame(10.0, textured_).new_points, 10);

  for (int round = 0; round < 2; ++round) {
    const double base = 11.0 + round;
    bool saw_reset = false;
    for (int i = 1; i <= 4; ++i) {
      const auto failed = frontend_->processFrame(base + 0.1 * i, blank_);
      saw_reset = saw_reset || failed.map_reset;
    }
    ASSERT_TRUE(saw_reset);
    camera_x += 0.05;
    const auto recovered =
        frontend_->processFrame(base + 0.6, translatedTexture(camera_x));
    ASSERT_GT(recovered.new_points, 0);
    camera_x += 0.05;
    const auto tracked =
        frontend_->processFrame(base + 0.7, translatedTexture(camera_x));
    ASSERT_FALSE(tracked.snapshot.observations.empty());
    ASSERT_EQ(tracked.snapshot.lio_generation, 1u);
    ASSERT_EQ(tracked.snapshot.generation, frontend_->mapGeneration());
    for (const auto& obs : tracked.snapshot.observations) {
      EXPECT_EQ(obs.generation, tracked.map_generation);
      EXPECT_GE(obs.host_stamp, base + 0.6);
      EXPECT_GT(obs.rho, 0.0);
      EXPECT_TRUE(std::isfinite(obs.rho));
      EXPECT_FALSE(obs.depth_source.empty());
    }
    chain.push_back({tracked.map_generation, tracked.lio_generation,
                     base + 0.6, tracked.snapshot.observations});
  }

  const auto previous_map_generation = frontend_->mapGeneration();
  lio_generation = 2;
  minimum_allowed_depth_stamp = 12.8;
  camera_x += 0.05;
  const auto lio_reset =
      frontend_->processFrame(12.8, translatedTexture(camera_x));
  ASSERT_TRUE(lio_reset.map_reset);
  ASSERT_EQ(lio_reset.lio_generation, 2u);
  ASSERT_GT(frontend_->mapGeneration(), previous_map_generation);
  EXPECT_TRUE(superlivo_c::MetricFrontendTestAccess::allPointsUseHostGeneration(
      *frontend_, 2, 12.8));
  camera_x += 0.05;
  frontend_->processFrame(12.9, translatedTexture(camera_x));
  camera_x += 0.05;
  const auto after_lio_reset =
      frontend_->processFrame(13.0, translatedTexture(camera_x));
  ASSERT_FALSE(after_lio_reset.snapshot.observations.empty());
  ASSERT_EQ(after_lio_reset.snapshot.lio_generation, 2u);
  ASSERT_EQ(after_lio_reset.snapshot.generation, frontend_->mapGeneration());
  EXPECT_TRUE(superlivo_c::MetricFrontendTestAccess::allPointsUseHostGeneration(
      *frontend_, 2, 12.8));
  for (const auto& obs : after_lio_reset.snapshot.observations) {
    EXPECT_EQ(obs.generation, after_lio_reset.map_generation);
    EXPECT_GE(obs.host_stamp, 12.8);
    for (const auto& old_generation : chain) {
      EXPECT_NE(obs.generation, old_generation.map_generation);
      EXPECT_GE(obs.host_stamp, old_generation.minimum_host_stamp);
      for (const auto& old_obs : old_generation.observations) {
        EXPECT_FALSE(obs.landmark_id == old_obs.landmark_id &&
                     obs.host_stamp == old_obs.host_stamp &&
                     obs.generation == old_obs.generation);
      }
    }
  }
}

TEST_F(MetricLifecycleTest, LandmarkIdExhaustionResetsMapBeforeSignedOverflow) {
  ASSERT_GT(frontend_->processFrame(10.0, textured_).new_points, 10);
  superlivo_c::MetricFrontendTestAccess::resetMapForTest(*frontend_);
  superlivo_c::MetricFrontendTestAccess::setNextPointId(
      *frontend_, std::numeric_limits<std::int64_t>::max() - 1);
  ASSERT_GT(frontend_->processFrame(10.05, textured_).new_points, 0);
  ASSERT_EQ(superlivo_c::MetricFrontendTestAccess::nextPointId(*frontend_),
            std::numeric_limits<std::int64_t>::max());
  const auto before_limit_generation = frontend_->mapGeneration();

  const auto exhausted = frontend_->processFrame(10.1, textured_);
  EXPECT_TRUE(exhausted.map_reset);
  EXPECT_GT(frontend_->mapGeneration(), before_limit_generation);
  EXPECT_GE(superlivo_c::MetricFrontendTestAccess::nextPointId(*frontend_), 0);
  EXPECT_LT(superlivo_c::MetricFrontendTestAccess::nextPointId(*frontend_), 1000);
  ASSERT_GT(exhausted.new_points, 0);
  EXPECT_TRUE(exhausted.snapshot.observations.empty());
  ASSERT_TRUE(superlivo_c::MetricFrontendTestAccess::allPointsUseHostGeneration(
      *frontend_, 1, 10.1));
  std::vector<std::int64_t> current_ids =
      superlivo_c::MetricFrontendTestAccess::pointIds(*frontend_);
  ASSERT_FALSE(current_ids.empty());
  std::sort(current_ids.begin(), current_ids.end());
  EXPECT_EQ(std::adjacent_find(current_ids.begin(), current_ids.end()),
            current_ids.end());
  for (const auto id : current_ids) {
    EXPECT_GE(id, 0);
    EXPECT_LT(id, 1000);
  }
}

TEST_F(MetricLifecycleTest, LioGenerationChangeRebuildsAndPublishesOnlyNewHosts) {
  std::uint64_t lio_generation = 1;
  frontend_->setPoseCallback([&lio_generation](double stamp, MetricPose& out) {
    out.stamp = stamp;
    out.generation = lio_generation;
    out.T_w_i = Eigen::Isometry3d::Identity();
    out.T_i_c = Eigen::Isometry3d::Identity();
    return true;
  });
  ASSERT_GT(frontend_->processFrame(10.0, textured_).new_points, 10);
  const auto old_ids =
      superlivo_c::MetricFrontendTestAccess::pointIds(*frontend_);
  const auto old_map_generation = frontend_->mapGeneration();

  lio_generation = 2;
  const MetricFrameReport changed = frontend_->processFrame(11.6, textured_);
  EXPECT_TRUE(changed.map_reset);
  EXPECT_EQ(changed.lio_generation, 2u);
  EXPECT_GT(frontend_->mapGeneration(), old_map_generation);
  for (const auto id :
       superlivo_c::MetricFrontendTestAccess::pointIds(*frontend_)) {
    EXPECT_EQ(std::find(old_ids.begin(), old_ids.end(), id), old_ids.end())
        << "LIO reset retained an old-generation landmark ID";
  }

  EXPECT_TRUE(superlivo_c::MetricFrontendTestAccess::allPointsUseHostGeneration(
      *frontend_, 2, 11.6));
  const MetricFrameReport tracked = frontend_->processFrame(11.7, textured_);
  EXPECT_EQ(tracked.lio_generation, 2u);
  EXPECT_EQ(tracked.map_generation, frontend_->mapGeneration());
  EXPECT_TRUE(superlivo_c::MetricFrontendTestAccess::allPointsUseHostGeneration(
      *frontend_, 2, 11.6));
  for (const auto& obs : tracked.snapshot.observations) {
    EXPECT_EQ(obs.generation, frontend_->mapGeneration());
    EXPECT_GE(obs.host_stamp, 11.6);
  }
  if (tracked.snapshot.metric_anchored) {
    EXPECT_EQ(tracked.snapshot.lio_generation, 2u);
  }
}

TEST_F(MetricLifecycleTest, ExtrinsicChangeStartsNewMapGeneration) {
  ASSERT_GT(frontend_->processFrame(10.0, textured_).new_points, 10);
  const auto old_ids =
      superlivo_c::MetricFrontendTestAccess::pointIds(*frontend_);
  const auto old_generation = frontend_->mapGeneration();
  Eigen::Isometry3d changed_ic = Eigen::Isometry3d::Identity();
  changed_ic.translation().x() = 0.01;
  frontend_->setPoseCallback([&changed_ic](double stamp, MetricPose& out) {
    out.stamp = stamp;
    out.generation = 1;
    out.T_w_i = Eigen::Isometry3d::Identity();
    out.T_i_c = changed_ic;
    return true;
  });
  const MetricFrameReport changed =
      frontend_->processFrame(10.1, textured_);
  EXPECT_TRUE(changed.map_reset);
  EXPECT_TRUE(changed.T_i_c.matrix().isApprox(changed_ic.matrix()));
  EXPECT_GT(frontend_->mapGeneration(), old_generation);
  for (const auto id :
       superlivo_c::MetricFrontendTestAccess::pointIds(*frontend_)) {
    EXPECT_EQ(std::find(old_ids.begin(), old_ids.end(), id), old_ids.end());
  }
}

TEST_F(MetricLifecycleTest, VisibilityFilterKeepsObservationIndicesAligned) {
  ASSERT_GT(frontend_->processFrame(10.0, textured_).new_points, 40);
  const size_t hidden_count = frontend_->activePointCount() / 2;
  superlivo_c::MetricFrontendTestAccess::hideLeadingPoints(
      *frontend_, hidden_count);

  const MetricFrameReport second = frontend_->processFrame(10.1, textured_);
  ASSERT_FALSE(second.map_reset);
  ASSERT_EQ(frontend_->activePointCount(),
            static_cast<size_t>(second.active_points));
  EXPECT_EQ(second.candidates,
            static_cast<int>(frontend_->activePointCount() - hidden_count));
  // Filtered points have no tracker result and must not receive the result
  // belonging to a later visible point. The old age-only index vector did so
  // as soon as visibility filtering skipped any candidate.
  EXPECT_EQ(superlivo_c::MetricFrontendTestAccess::leadingFailureTotal(
                *frontend_, hidden_count),
            0);
}

TEST_F(MetricLifecycleTest, InvalidExpiredBaselineAndInvisibleHostsAreExcluded) {
  ASSERT_GT(frontend_->processFrame(10.0, textured_).new_points, 10);
  ASSERT_EQ(superlivo_c::MetricFrontendTestAccess::usableReferences(
                *frontend_, 10.1, 0.0), 0u)
      << "same-position host is below min_ref_baseline_m";
  EXPECT_EQ(superlivo_c::MetricFrontendTestAccess::usableReferences(
                *frontend_, 10.1, 0.2), 1u);

  superlivo_c::MetricFrontendTestAccess::invalidateFirstHostPyramid(*frontend_);
  EXPECT_EQ(superlivo_c::MetricFrontendTestAccess::usableReferences(
                *frontend_, 10.1, 0.2), 0u);

  superlivo_c::MetricFrontendTestAccess::ageFirstHost(*frontend_, 1.0);
  EXPECT_EQ(superlivo_c::MetricFrontendTestAccess::usableReferences(
                *frontend_, 20.0, 0.2), 0u);
  const auto expired = frontend_->processFrame(20.0, textured_);
  EXPECT_EQ(expired.candidates, 0);
  EXPECT_TRUE(expired.snapshot.observations.empty());

  superlivo_c::MetricFrontendTestAccess::resetMapForTest(*frontend_);
  ASSERT_GT(frontend_->processFrame(21.0, textured_).new_points, 10);
  frontend_->setPoseCallback([](double stamp, MetricPose& out) {
    out.stamp = stamp;
    out.generation = 1;
    out.T_w_i = Eigen::Isometry3d::Identity();
    out.T_w_i.translation().x() = 100.0;
    out.T_i_c = Eigen::Isometry3d::Identity();
    return true;
  });
  EXPECT_EQ(superlivo_c::MetricFrontendTestAccess::usableReferences(
                *frontend_, 21.1, 100.0), 0u)
      << "baseline above max_ref_baseline_m";
  const auto too_far = frontend_->processFrame(21.1, textured_);
  EXPECT_EQ(too_far.candidates, 0);
  EXPECT_GT(too_far.stale_baseline, 0);
  EXPECT_TRUE(too_far.snapshot.observations.empty());
  frontend_->setPoseCallback([](double stamp, MetricPose& out) {
    out.stamp = stamp;
    out.generation = 1;
    out.T_w_i = Eigen::Isometry3d::Identity();
    out.T_i_c = Eigen::Isometry3d::Identity();
    return true;
  });

  superlivo_c::MetricFrontendTestAccess::resetMapForTest(*frontend_);
  ASSERT_GT(frontend_->processFrame(22.0, textured_).new_points, 10);
  superlivo_c::MetricFrontendTestAccess::hideLeadingPoints(
      *frontend_, frontend_->activePointCount());
  const auto invisible = frontend_->processFrame(22.1, textured_);
  EXPECT_EQ(invisible.candidates, 0);
  EXPECT_GT(invisible.out_of_view, 0);
  EXPECT_TRUE(invisible.snapshot.observations.empty());

  const auto recovered = frontend_->processFrame(22.2, textured_);
  EXPECT_TRUE(recovered.pose_valid);
  EXPECT_EQ(recovered.lio_generation, 1u);
  EXPECT_EQ(recovered.map_generation, frontend_->mapGeneration());
}

TEST(MetricPipelineTest, DefaultModeNeverCallsMetricCallbacks) {
  unsetenv("VC_LIO_METRIC");
  MemoryParams params;
  params.doubles["cam_width"] = 320;
  params.doubles["cam_height"] = 240;
  params.doubles["cam_fx"] = 260.0;
  params.doubles["cam_fy"] = 260.0;
  params.doubles["cam_cx"] = 160.0;
  params.doubles["cam_cy"] = 120.0;
  params.strings["odom.tum_save_dir"] = "";
  VisualCPipeline pipeline(params);
  int pose_calls = 0;
  int depth_calls = 0;
  pipeline.setMetricPoseCallback(
      [&](double, superlivo_c::MetricPose&) { ++pose_calls; return true; });
  pipeline.setExternalDepthCallback(
      [&](double, const Eigen::Vector2d&, double&, double&) {
        ++depth_calls;
        return true;
      });
  cv::Mat image(240, 320, CV_8UC1, cv::Scalar(80));
  pipeline.submitImage(image, 10.0);
  pipeline.flush();
  EXPECT_EQ(pose_calls, 0);
  EXPECT_EQ(depth_calls, 0);
}

TEST(MetricPipelineTest, MissingPoseBlocksFactorsAndRecoveryPublishes) {
  unsetenv("VC_LIO_METRIC");
  MemoryParams params;
  params.bools["depth.lio_metric"] = true;
  params.bools["depth.use_external_metric"] = true;
  params.doubles["frontend.min_gradient"] = 10.0;
  params.ints["frontend.max_active_points"] = 300;
  params.doubles["depth.lio_metric_min_host_interval_s"] = 0.0;
  params.doubles["scale"] = 1.0;
  params.doubles["cam_width"] = 320;
  params.doubles["cam_height"] = 240;
  params.doubles["cam_fx"] = 200.0;
  params.doubles["cam_fy"] = 200.0;
  params.doubles["cam_cx"] = 160.0;
  params.doubles["cam_cy"] = 120.0;
  params.strings["odom.tum_save_dir"] = "";
  VisualCPipeline pipeline(params);

  std::atomic<bool> pose_available{false};
  std::atomic<double> camera_x{0.0};
  std::atomic<int> pose_calls{0};
  std::atomic<int> depth_calls{0};
  std::vector<superlivo_c::FactorSnapshot> snapshots;
  std::mutex snapshots_mutex;
  pipeline.setMetricPoseCallback([&](double stamp,
                                     superlivo_c::MetricPose& out) {
    ++pose_calls;
    if (!pose_available.load()) return false;
    out.stamp = stamp;
    out.generation = 1;
    out.T_w_i = Eigen::Isometry3d::Identity();
    out.T_w_i.translation().x() = camera_x.load();
    out.T_i_c = Eigen::Isometry3d::Identity();
    return true;
  });
  pipeline.setExternalDepthCallback(
      [&](double, const Eigen::Vector2d&, double& z, double& variance) {
        ++depth_calls;
        z = 5.0;
        variance = 0.01;
        return true;
      });
  pipeline.setFactorCallback([&](const superlivo_c::FactorSnapshot& snapshot) {
    std::lock_guard<std::mutex> lock(snapshots_mutex);
    snapshots.push_back(snapshot);
  });

  cv::Mat image(240, 320, CV_8UC1, cv::Scalar(80));
  for (int i = 0; i < 3; ++i) pipeline.submitImage(image, 10.0 + 0.1 * i);
  pipeline.flush();
  EXPECT_GT(pose_calls.load(), 0);
  EXPECT_EQ(depth_calls.load(), 0);
  EXPECT_TRUE(snapshots.empty());

  pose_available = true;
  const cv::Mat motion_image = makeMotionImage();
  const Pinhole metric_cam(200.0, 200.0, 160.0, 120.0, 320, 240, {});
  for (int i = 3; i < 12; ++i) {
    camera_x = 0.05 * (i - 3);
    pipeline.submitImage(
        translatedMotionImage(motion_image, metric_cam, camera_x.load()),
        10.0 + 0.1 * i);
  }
  pipeline.flush();
  EXPECT_GT(depth_calls.load(), 0);
  std::lock_guard<std::mutex> lock(snapshots_mutex);
  ASSERT_FALSE(snapshots.empty());
  for (const auto& snapshot : snapshots) {
    EXPECT_EQ(snapshot.lio_generation, 1u);
    EXPECT_GT(snapshot.generation, 0u);
  }
}

TEST_F(MetricLifecycleTest, ExpiredHostPointsAreNotTrackedOrPublished) {
  ASSERT_GT(frontend_->processFrame(10.0, textured_).new_points, 10);
  const MetricFrameReport late =
      frontend_->processFrame(30.0, textured_);
  EXPECT_EQ(late.candidates, 0);
  EXPECT_EQ(late.snapshot.observations.size(), 0u);
  EXPECT_GT(late.new_points, 0);
  EXPECT_GT(frontend_->activePointCount(), 0u);
}

}  // namespace
