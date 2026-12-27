// FL2 修正帧桥：只改写 LioFrame 的 T_wl/T_wi/propagated 位姿。
// 单线程 executor 下所有缓存无锁；禁止把过期 factor 钳到新帧。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "super_livo_visual_a/combo/fl2_pose_bridge_msg.hpp"

namespace {

using superlivo_a::combo::Fl2BridgeOptions;
using superlivo_a::combo::Fl2BridgeOutcome;
using superlivo_a::combo::Fl2BridgeResult;
using superlivo_a::combo::Fl2FrameStampSource;
using superlivo_a::combo::Fl2LioFrameMsg;
using superlivo_a::combo::Fl2PoseBridge;
using superlivo_a::combo::Fl2VisualFactorMsg;
using superlivo_a::combo::PoseFactor;
using superlivo_a::combo::PoseFrame;

constexpr double kDefaultMatchWaitS = 0.20;
constexpr std::size_t kRecentFrameCapacity = 64;
constexpr std::size_t kPendingFactorCapacity = 64;

std::string csvField(std::string value) {
  if (value.find_first_of(",\"\n\r") == std::string::npos) return value;
  std::string escaped = "\"";
  for (char c : value) {
    if (c == '"') escaped += "\"\"";
    else escaped += c;
  }
  escaped += '"';
  return escaped;
}

class Fl2PoseBridgeNode : public rclcpp::Node {
 public:
  Fl2PoseBridgeNode() : Node("a_fl2_pose_bridge") {
    input_topic_ = declare_parameter<std::string>("input_frame_topic",
                                                   "/lio/fl2/frame");
    output_topic_ = declare_parameter<std::string>(
        "output_frame_topic", "/lio/fl2/frame_corrected");
    factor_topic_ = declare_parameter<std::string>("factor_topic",
                                                    "/lio/visual_factor");
    options_.enabled = declare_parameter<bool>("enabled", false);
    options_.publish_unmatched =
        declare_parameter<bool>("publish_unmatched", true);
    options_.max_factor_age_s =
        declare_parameter<double>("max_factor_age_s", 0.20);
    options_.max_future_s = declare_parameter<double>("max_future_s", 0.0);
    options_.match_tolerance_s =
        declare_parameter<double>("match_tolerance_s", 0.05);
    options_.max_translation_m =
        declare_parameter<double>("max_translation_m", 0.05);
    options_.max_rotation_rad = declare_parameter<double>(
        "max_rotation_rad", 0.03490658503988659);
    options_.max_sequence_history = static_cast<std::size_t>(
        declare_parameter<int>("max_sequence_history", 2048));
    match_wait_s_ = declare_parameter<double>("match_wait_s",
                                               kDefaultMatchWaitS);
    const int cache_size = declare_parameter<int>("frame_cache_size", 32);
    if (cache_size > 0) frame_cache_size_ = static_cast<std::size_t>(cache_size);

    const std::string stamp_source =
        declare_parameter<std::string>("frame_stamp_source", "image_time");
    if (stamp_source == "image_time") {
      options_.frame_stamp_source = Fl2FrameStampSource::kImageTime;
    } else if (stamp_source == "scan_end_or_header") {
      options_.frame_stamp_source = Fl2FrameStampSource::kScanEndOrHeader;
    } else if (stamp_source == "scan_end") {
      options_.frame_stamp_source = Fl2FrameStampSource::kScanEnd;
    } else if (stamp_source == "header") {
      options_.frame_stamp_source = Fl2FrameStampSource::kHeader;
    } else if (stamp_source == "header_or_scan_end") {
      options_.frame_stamp_source = Fl2FrameStampSource::kHeaderOrScanEnd;
    } else {
      throw std::runtime_error("unknown frame_stamp_source=" + stamp_source);
    }

    const std::vector<double> til = declare_parameter<std::vector<double>>(
        "T_il", std::vector<double>());
    if (!til.empty()) {
      if (til.size() != 16) {
        throw std::runtime_error("T_il must contain exactly 16 row-major values");
      }
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) T.matrix()(r, c) = til[r * 4 + c];
      }
      if (!superlivo_a::combo::isFiniteRigidTransform(T)) {
        throw std::runtime_error("T_il is not a finite rigid transform");
      }
      options_.extrinsic_override = T;
    }
    if (!(match_wait_s_ >= 0.0) || !std::isfinite(match_wait_s_)) {
      throw std::runtime_error("match_wait_s must be finite and nonnegative");
    }
    bridge_ = std::make_unique<Fl2PoseBridge>(options_);

    const std::string trace_path =
        declare_parameter<std::string>("factor_trace_csv", "");
    if (!trace_path.empty()) {
      trace_.open(trace_path, std::ios::out | std::ios::trunc);
      if (trace_) {
        trace_ << "host_stamp,factor_stamp,frame_sequence,factor_sequence,"
                  "result,translation_m,rotation_rad,factor_source,detail\n";
        trace_.flush();
      } else {
        RCLCPP_ERROR(get_logger(), "[a-fl2-bridge] cannot open trace: %s",
                     trace_path.c_str());
      }
    }

    const auto qos = rclcpp::QoS(20).best_effort().durability_volatile();
    frame_sub_ = create_subscription<Fl2LioFrameMsg>(
        input_topic_, qos,
        [this](Fl2LioFrameMsg::ConstSharedPtr msg) { onFrame(msg); });
    factor_sub_ = create_subscription<Fl2VisualFactorMsg>(
        factor_topic_, qos,
        [this](Fl2VisualFactorMsg::ConstSharedPtr msg) { onFactor(msg); });
    frame_pub_ = create_publisher<Fl2LioFrameMsg>(
        output_topic_, rclcpp::QoS(20).best_effort().durability_volatile());
    timer_ = create_wall_timer(std::chrono::milliseconds(20),
                               [this]() { releaseTimedOut(); });

    RCLCPP_INFO(
        get_logger(),
        "[a-fl2-bridge] %s -> %s; factors=%s enabled=%d publish_unmatched=%d "
        "stamp=%s tol=%.4f max_age=%.3f future=%.3f wait=%.3f dp<=%.4f "
        "dr<=%.5f",
        input_topic_.c_str(), output_topic_.c_str(), factor_topic_.c_str(),
        options_.enabled ? 1 : 0, options_.publish_unmatched ? 1 : 0,
        stamp_source.c_str(), options_.match_tolerance_s,
        options_.max_factor_age_s, options_.max_future_s, match_wait_s_,
        options_.max_translation_m, options_.max_rotation_rad);
    if (!options_.enabled) {
      RCLCPP_WARN(get_logger(),
                  "[a-fl2-bridge] disabled: every frame is forwarded unchanged");
    }
  }

  void shutdown() {
    if (shutdown_) return;
    shutdown_ = true;
    if (timer_) timer_->cancel();
    closeAll("shutdown_unmatched");
    for (auto& factor : factors_) {
      traceFactor(&factor.pose, nullptr, 0.0,
                  Fl2BridgeResult::kNoMatchingFactor, "shutdown_unmatched");
    }
    factors_.clear();
    if (trace_) trace_.flush();
  }

  void report() const {
    const auto& s = bridge_->stats();
    RCLCPP_INFO(
        get_logger(),
        "[a-fl2-bridge] exit frames_in=%lu frames_out=%lu dropped=%lu "
        "factors_in=%lu ignored_non_pose=%lu applied=%lu rejected=%lu no_match=%lu duplicate=%lu "
        "future=%lu stale=%lu late=%lu disabled=%lu",
        static_cast<unsigned long>(frames_in_),
        static_cast<unsigned long>(frames_out_),
        static_cast<unsigned long>(frames_dropped_),
        static_cast<unsigned long>(factors_in_),
        static_cast<unsigned long>(ignored_non_pose_),
        static_cast<unsigned long>(s.applied()),
        static_cast<unsigned long>(s.rejected()),
        static_cast<unsigned long>(
            s.count(Fl2BridgeResult::kNoMatchingFactor)),
        static_cast<unsigned long>(
            s.count(Fl2BridgeResult::kDuplicateSequence)),
        static_cast<unsigned long>(s.count(Fl2BridgeResult::kFutureFactor)),
        static_cast<unsigned long>(s.count(Fl2BridgeResult::kStaleFactor)),
        static_cast<unsigned long>(s.count(Fl2BridgeResult::kLateFactor)),
        static_cast<unsigned long>(s.count(Fl2BridgeResult::kDisabled)));
    for (std::size_t i = 0;
         i < static_cast<std::size_t>(Fl2BridgeResult::kResultCount); ++i) {
      const auto result = static_cast<Fl2BridgeResult>(i);
      const auto count = s.count(result);
      if (count > 0) {
        RCLCPP_INFO(get_logger(), "[a-fl2-bridge] result %s=%lu",
                    superlivo_a::combo::fl2BridgeResultName(result),
                    static_cast<unsigned long>(count));
      }
    }
  }

 private:
  using Clock = std::chrono::steady_clock;

  struct FrameEntry {
    Fl2LioFrameMsg::ConstSharedPtr msg;
    PoseFrame pose;
    double stamp{0.0};
    std::uint64_t sequence{0};
    bool open{false};
    Clock::time_point arrival;
  };

  struct FactorEntry {
    Fl2VisualFactorMsg::ConstSharedPtr msg;
    PoseFactor pose;
    Clock::time_point arrival;
  };

  void onFrame(const Fl2LioFrameMsg::ConstSharedPtr& msg) {
    ++frames_in_;
    const auto now = Clock::now();
    PoseFrame pose = superlivo_a::combo::toFl2PoseFrame(*msg);

    if (!options_.enabled) {
      PoseFrame unchanged;
      (void)bridge_->passthrough(pose, unchanged, Fl2BridgeResult::kDisabled);
      publishRaw(msg);
      return;
    }

    double stamp = 0.0;
    Fl2BridgeResult invalid = Fl2BridgeResult::kNoMatchingFactor;
    if (msg->schema_version < superlivo_a::combo::kFl2MinFrameSchemaVersion ||
        msg->schema_version > superlivo_a::combo::kFl2FrameSchemaVersion) {
      invalid = Fl2BridgeResult::kBadFrameSchema;
    } else if (!superlivo_a::combo::selectFl2FrameStamp(
                   pose, options_.frame_stamp_source, stamp)) {
      invalid = Fl2BridgeResult::kNonFiniteFrameStamp;
    } else if (!superlivo_a::combo::isFiniteRigidTransform(pose.T_wi) ||
               !superlivo_a::combo::isFiniteRigidTransform(pose.T_wl) ||
               !superlivo_a::combo::isFiniteRigidTransform(
                   pose.T_wl_propagated)) {
      invalid = Fl2BridgeResult::kNonFiniteFramePose;
    } else if ((!pose.has_extrinsic_il && !options_.extrinsic_override) ||
               !superlivo_a::combo::isFiniteRigidTransform(
                   options_.extrinsic_override ? *options_.extrinsic_override
                                               : pose.T_il)) {
      invalid = Fl2BridgeResult::kInvalidExtrinsic;
    }

    if (!recent_frames_.empty() && stamp + 1.0 < recent_frames_.back().stamp) {
      closeAll("clock_reset");
      recent_frames_.clear();
      factors_.clear();
      RCLCPP_WARN(get_logger(),
                  "[a-fl2-bridge] frame clock jumped backwards; caches cleared");
    }

    FrameEntry entry;
    entry.msg = msg;
    entry.pose = pose;
    entry.stamp = stamp;
    entry.sequence = msg->sequence;
    entry.arrival = now;
    entry.open = invalid == Fl2BridgeResult::kNoMatchingFactor;

    if (!entry.open) {
      PoseFrame unchanged;
      const auto outcome = bridge_->passthrough(pose, unchanged, invalid);
      traceFactor(nullptr, msg.get(), stamp, invalid, outcome.detail);
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "[a-fl2-bridge] reject frame seq=%lu: %s; forwarding unchanged",
          static_cast<unsigned long>(msg->sequence),
          superlivo_a::combo::fl2BridgeResultName(invalid));
      publishOrDrop(msg, false);
      return;
    }

    recent_frames_.push_back(std::move(entry));
    const std::size_t capacity =
        std::min(kRecentFrameCapacity, frame_cache_size_);
    while (recent_frames_.size() > capacity) {
      if (recent_frames_.front().open) {
        closeFrame(recent_frames_.front(), nullptr, nullptr,
                   Fl2BridgeResult::kCacheOverflow);
      }
      recent_frames_.pop_front();
    }
    drainFactors();
    releaseTimedOut();
  }

  void onFactor(const Fl2VisualFactorMsg::ConstSharedPtr& msg) {
    ++factors_in_;
    bridge_->noteFactorReceived();
    if (!options_.enabled) return;
    // The A image host publishes both m-dimensional and 6D factors on the
    // same topic. FL2 consumes only the latter; ignore observations here
    // instead of letting an unsupported kind close a matching frame.
    if (msg->kind != Fl2VisualFactorMsg::KIND_POSE_6D) {
      ++ignored_non_pose_;
      return;
    }
    factors_.push_back(
        {msg, superlivo_a::combo::toFl2PoseFactor(*msg), Clock::now()});
    while (factors_.size() > kPendingFactorCapacity) {
      traceFactor(&factors_.front().pose, nullptr, 0.0,
                  Fl2BridgeResult::kCacheOverflow, "factor_queue_full");
      factors_.pop_front();
    }
    drainFactors();
  }

  void drainFactors() {
    if (factors_.empty() || recent_frames_.empty()) return;
    // 每次最多消费一个终态因子，然后重新选择最近帧，避免迭代器失效。
    for (std::size_t pass = 0; pass < factors_.size() + 1; ++pass) {
      bool removed = false;
      for (auto it = factors_.begin(); it != factors_.end(); ++it) {
        const bool remove = tryFactor(*it);
        if (remove) {
          factors_.erase(it);
          removed = true;
          break;
        }
      }
      if (!removed) break;
    }
  }

  bool tryFactor(FactorEntry& factor) {
    if (recent_frames_.empty()) return false;
    auto best = recent_frames_.begin();
    double best_dt = std::abs(factor.pose.stamp - best->stamp);
    for (auto it = std::next(best); it != recent_frames_.end(); ++it) {
      const double dt = std::abs(factor.pose.stamp - it->stamp);
      if (dt < best_dt) {
        best = it;
        best_dt = dt;
      }
    }

    if (!std::isfinite(factor.pose.stamp) ||
        best_dt > options_.match_tolerance_s) {
      const double newest = recent_frames_.back().stamp;
      // 比最新帧还新的因子可能是提前到达，留给后续帧；其余在已有时间
      // 覆盖范围内找不到匹配的因子立即终结，不允许夹到相邻旧帧。
      if (std::isfinite(factor.pose.stamp) && factor.pose.stamp > newest) {
        return false;
      }
      factorLost(factor, best->sequence, best->stamp,
                 Fl2BridgeResult::kNoMatchingFactor,
                 "no frame within match_tolerance_s");
      return true;
    }

    if (!best->open) {
      factorLost(factor, best->sequence, best->stamp,
                 Fl2BridgeResult::kLateFactor,
                 "nearest frame was already forwarded unmatched");
      return true;
    }

    PoseFrame corrected;
    const Fl2BridgeOutcome outcome = bridge_->correct(
        best->pose, factor.pose, best->stamp, corrected);
    if (outcome.result == Fl2BridgeResult::kFutureFactor) return false;

    if (outcome.applied()) {
      Fl2LioFrameMsg out = *best->msg;
      superlivo_a::combo::writeFl2CorrectedPoses(corrected, out);
      frame_pub_->publish(out);
      ++frames_out_;
      best->open = false;
      traceFactor(&factor.pose, best->msg.get(), best->stamp, outcome.result,
                  outcome.detail, outcome.translation_m,
                  outcome.rotation_rad);
      best->msg.reset();
    } else {
      traceFactor(&factor.pose, best->msg.get(), best->stamp, outcome.result,
                  outcome.detail, outcome.translation_m,
                  outcome.rotation_rad);
      closeFrame(*best, nullptr, nullptr, outcome.result);
    }

    if (!outcome.applied()) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "[a-fl2-bridge] factor seq=%lu rejected: %s; frame seq=%lu unchanged",
          static_cast<unsigned long>(factor.pose.sequence),
          superlivo_a::combo::fl2BridgeResultName(outcome.result),
          static_cast<unsigned long>(best->sequence));
    } else {
      RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "[a-fl2-bridge] applied factor seq=%lu -> frame seq=%lu "
          "dt=%.6f dp=%.4f dr=%.5f",
          static_cast<unsigned long>(factor.pose.sequence),
          static_cast<unsigned long>(best->sequence),
          factor.pose.stamp - best->stamp, outcome.translation_m,
          outcome.rotation_rad);
    }
    return true;
  }

  void factorLost(const FactorEntry& factor, std::uint64_t frame_sequence,
                  double frame_stamp, Fl2BridgeResult result,
                  const std::string& detail) {
    bridge_->noteResult(result);
    traceFactor(&factor.pose, nullptr, frame_stamp, result, detail);
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "[a-fl2-bridge] factor seq=%lu stamp=%.6f rejected: %s near frame=%lu",
        static_cast<unsigned long>(factor.pose.sequence), factor.pose.stamp,
        superlivo_a::combo::fl2BridgeResultName(result),
        static_cast<unsigned long>(frame_sequence));
  }

  void releaseTimedOut() {
    if (!options_.enabled || shutdown_) return;
    const auto now = Clock::now();
    for (auto& frame : recent_frames_) {
      if (frame.open &&
          std::chrono::duration<double>(now - frame.arrival).count() >=
              match_wait_s_) {
        closeFrame(frame, nullptr, nullptr,
                   Fl2BridgeResult::kNoMatchingFactor);
      }
    }
    for (auto it = factors_.begin(); it != factors_.end();) {
      if (std::chrono::duration<double>(now - it->arrival).count() >=
          match_wait_s_) {
        factorLost(*it, 0, 0.0, Fl2BridgeResult::kNoMatchingFactor,
                    "factor wait timed out without matching frame");
        it = factors_.erase(it);
      } else {
        ++it;
      }
    }
  }

  void closeAll(const std::string& detail) {
    for (auto& frame : recent_frames_) {
      if (frame.open) {
        closeFrame(frame, nullptr, nullptr,
                   Fl2BridgeResult::kNoMatchingFactor);
      }
    }
  }

  void closeFrame(FrameEntry& frame, const PoseFrame* corrected,
                  const Fl2BridgeOutcome* outcome, Fl2BridgeResult result) {
    if (!frame.open) return;
    const bool applied = outcome && outcome->applied() && corrected;
    if (applied) {
      Fl2LioFrameMsg out = *frame.msg;
      superlivo_a::combo::writeFl2CorrectedPoses(*corrected, out);
      frame_pub_->publish(out);
      ++frames_out_;
    } else {
      PoseFrame unchanged;
      if (!outcome) {
        // 无 factor 的超时/溢出路径尚未经过核心统计；核心已返回拒绝结果
        // 的路径不能再记一次。
        (void)bridge_->passthrough(frame.pose, unchanged, result);
      }
      if (frame.msg) {
        traceFactor(nullptr, frame.msg.get(), frame.stamp, result,
                    outcome ? outcome->detail : "unmatched passthrough");
      }
      publishOrDrop(frame.msg, true);
    }
    frame.open = false;
    frame.msg.reset();
  }

  void publishOrDrop(const Fl2LioFrameMsg::ConstSharedPtr& msg,
                     bool unmatched) {
    if (!msg) return;
    if (unmatched && options_.enabled && !options_.publish_unmatched) {
      ++frames_dropped_;
      return;
    }
    frame_pub_->publish(*msg);
    ++frames_out_;
  }

  void publishRaw(const Fl2LioFrameMsg::ConstSharedPtr& msg) {
    publishOrDrop(msg, false);
  }

  void traceFactor(const PoseFactor* factor, const Fl2LioFrameMsg* frame,
                   double host_stamp, Fl2BridgeResult result,
                   const std::string& detail, double translation = 0.0,
                   double rotation = 0.0) {
    if (!trace_) return;
    trace_ << std::setprecision(17) << host_stamp << ','
           << (factor ? factor->stamp : 0.0) << ','
           << (frame ? frame->sequence : 0) << ','
           << (factor ? factor->sequence : 0) << ','
           << superlivo_a::combo::fl2BridgeResultName(result) << ','
           << translation << ',' << rotation << ','
           << csvField(factor ? factor->source : std::string()) << ','
           << csvField(detail) << '\n';
    trace_.flush();
  }

  void traceFactor(const Fl2VisualFactorMsg& factor,
                   const Fl2LioFrameMsg* frame, double host_stamp,
                   Fl2BridgeResult result, const std::string& detail) {
    PoseFactor pose;
    pose.stamp = factor.stamp;
    pose.sequence = factor.sequence;
    pose.source = factor.source;
    traceFactor(&pose, frame, host_stamp, result, detail);
  }

  std::string input_topic_, output_topic_, factor_topic_;
  Fl2BridgeOptions options_;
  double match_wait_s_{kDefaultMatchWaitS};
  std::size_t frame_cache_size_{32};
  // bridge_ 在构造函数体内按最终 options_ 初始化。
  std::unique_ptr<Fl2PoseBridge> bridge_;
  rclcpp::Subscription<Fl2LioFrameMsg>::SharedPtr frame_sub_;
  rclcpp::Subscription<Fl2VisualFactorMsg>::SharedPtr factor_sub_;
  rclcpp::Publisher<Fl2LioFrameMsg>::SharedPtr frame_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::deque<FrameEntry> recent_frames_;
  std::deque<FactorEntry> factors_;
  std::ofstream trace_;
  std::uint64_t frames_in_{0}, frames_out_{0}, frames_dropped_{0};
  std::uint64_t factors_in_{0}, ignored_non_pose_{0};
  bool shutdown_{false};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Fl2PoseBridgeNode>();
  rclcpp::spin(node);
  node->shutdown();
  node->report();
  rclcpp::shutdown();
  return 0;
}
