#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

namespace superlivo_a::combo {

// Supported wire versions: LioFrame v1..v3, VisualFactor v2..v3.
// v3 appends explicit pose/image times and depth evidence; old messages remain
// accepted by the compatibility selection logic.
constexpr std::uint32_t kFl2FrameSchemaVersion = 3;
constexpr std::uint32_t kFl2FactorSchemaVersion = 3;
constexpr std::uint32_t kFl2MinFrameSchemaVersion = 1;
constexpr std::uint32_t kFl2MinFactorSchemaVersion = 2;
constexpr std::uint8_t kFl2KindPose6D = 0;
constexpr const char* kFl2LidarBodyFrame = "lidar";
constexpr const char* kFl2LeftConvention = "T_target=T_delta*T_current";

enum class Fl2FrameStampSource {
  kScanEndOrHeader,
  kScanEnd,
  kHeader,
  kHeaderOrScanEnd,
  kImageTime,
};

struct Fl2BridgeOptions {
  bool enabled{false};
  bool publish_unmatched{true};
  double max_factor_age_s{0.20};
  // 默认完全不允许因子位于目标帧之前（未来）。需要时钟容差时显式调大。
  double max_future_s{0.0};
  double match_tolerance_s{0.05};
  double max_translation_m{0.05};
  double max_rotation_rad{0.03490658503988659};  // 2 degrees
  std::size_t max_sequence_history{2048};
  // v3 frames carry an explicit image-cut state for FL2. Super-LIO sources
  // select scan_end/header explicitly at their call sites.
  Fl2FrameStampSource frame_stamp_source{Fl2FrameStampSource::kImageTime};
  // 仅当 ROS 参数显式给出 16 个有限元素时才有值；绝不能把默认单位阵
  // 当作“已提供外参”。设置后优先于帧内 extrinsic_il。
  std::optional<Eigen::Isometry3d> extrinsic_override;
};

// 只包含桥需要解释的字段。其余 ROS 消息字段由消息适配层整条复制，
// 因而不会在纯逻辑重编码时丢失。
struct PoseFrame {
  std::uint32_t schema_version{kFl2FrameSchemaVersion};
  std::uint64_t sequence{0};
  std::string source;

  double header_stamp{0.0};
  double scan_beg_time{0.0};
  double scan_end_time{0.0};
  double image_time{0.0};
  double img_time_offset{0.0};
  double lidar_time_offset{0.0};

  bool has_extrinsic_il{false};
  bool has_propagated_state{true};
  bool has_full_state{false};
  std::uint32_t covariance_dim{0};
  std::string state_kind;
  double inv_expo_time{0.0};
  std::vector<double> covariance;

  Eigen::Isometry3d T_il{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d T_wi{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d T_wl{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d T_wl_propagated{Eigen::Isometry3d::Identity()};

  // 这些字段仅用于纯逻辑测试确认非位姿状态被复制；ROS 消息适配层
  // 直接复制原消息，保留的字段远多于这里列出的内容。
  Eigen::Vector3d velocity_w{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity_body{Eigen::Vector3d::Zero()};
  Eigen::Vector3d bias_gyro{Eigen::Vector3d::Zero()};
  Eigen::Vector3d bias_accel{Eigen::Vector3d::Zero()};
  Eigen::Vector3d gravity_world{Eigen::Vector3d::Zero()};
};

struct PoseFactor {
  std::uint32_t schema_version{kFl2FactorSchemaVersion};
  std::uint64_t sequence{0};
  std::string source;
  double stamp{0.0};
  double max_age_s{0.0};
  std::uint8_t kind{kFl2KindPose6D};
  std::string body_frame{kFl2LidarBodyFrame};
  std::string factor_convention{kFl2LeftConvention};
  Eigen::Isometry3d T_delta{Eigen::Isometry3d::Identity()};
};

enum class Fl2BridgeResult {
  kApplied = 0,
  kDisabled,
  kNoMatchingFactor,
  kInvalidOptions,
  kBadFrameSchema,
  kNonFiniteFrameStamp,
  kNonFiniteFramePose,
  kInvalidExtrinsic,
  kBadFactorSchema,
  kUnsupportedKind,
  kBodyFrameMismatch,
  kBadConvention,
  kNonFiniteFactorStamp,
  kFutureFactor,
  kStaleFactor,
  kInvalidFactorPose,
  kTranslationLimit,
  kRotationLimit,
  kDuplicateSequence,
  kAmbiguousMatch,
  kLateFactor,
  kCacheOverflow,
  kResultCount,
};

struct Fl2BridgeOutcome {
  Fl2BridgeResult result{Fl2BridgeResult::kNoMatchingFactor};
  double frame_stamp{0.0};
  double factor_stamp{0.0};
  double translation_m{0.0};
  double rotation_rad{0.0};
  std::string detail;

  bool applied() const { return result == Fl2BridgeResult::kApplied; }
};

const char* fl2BridgeResultName(Fl2BridgeResult result);

bool selectFl2FrameStamp(const PoseFrame& frame,
                         Fl2FrameStampSource source,
                         double& stamp);

bool isFiniteRigidTransform(const Eigen::Isometry3d& T);
double rotationAngleRad(const Eigen::Matrix3d& R);

// 无状态修正：成功或失败都把 output 完整复制为 input；只有通过全部检查
// 后才写入三个位姿。host_time 是候选帧的传感器时间，不使用 ROS 墙钟，
// 因此 bag 回放/仿真钟不会被误判为过期。
Fl2BridgeOutcome correctFl2Pose(const PoseFrame& input,
                                const PoseFactor& factor,
                                double host_time,
                                const Fl2BridgeOptions& options,
                                PoseFrame& output);

struct Fl2BridgeStats {
  std::uint64_t frames_received{0};
  std::uint64_t factors_received{0};
  std::uint64_t frames_published{0};
  std::uint64_t frames_dropped{0};
  std::array<std::uint64_t,
             static_cast<std::size_t>(Fl2BridgeResult::kResultCount)>
      results{};

  std::uint64_t count(Fl2BridgeResult result) const;
  std::uint64_t applied() const;
  std::uint64_t rejected() const;
  void observe(Fl2BridgeResult result);
};

// 单线程回调使用；不提供内部互斥。sequence==0 按 D 的兼容语义不去重，
// 非零 sequence 以 (source, sequence) 为键去重。未来因子暂不消费，
// 等后续帧时间追上后仍可使用；其他终态因子会进入去重集合。
class Fl2PoseBridge {
 public:
  explicit Fl2PoseBridge(Fl2BridgeOptions options = {});

  Fl2BridgeOutcome correct(const PoseFrame& input,
                           const PoseFactor& factor,
                           double host_time,
                           PoseFrame& output);

  Fl2BridgeOutcome passthrough(
      const PoseFrame& input, PoseFrame& output,
      Fl2BridgeResult reason = Fl2BridgeResult::kNoMatchingFactor);

  void noteFrameReceived() { ++stats_.frames_received; }
  void noteFactorReceived() { ++stats_.factors_received; }
  void noteFramePublished() { ++stats_.frames_published; }
  void noteFrameDropped() { ++stats_.frames_dropped; }
  void noteResult(Fl2BridgeResult result) { stats_.observe(result); }

  const Fl2BridgeOptions& options() const { return options_; }
  const Fl2BridgeStats& stats() const { return stats_; }

 private:
  using SequenceKey = std::pair<std::string, std::uint64_t>;
  struct SequenceKeyHash {
    std::size_t operator()(const SequenceKey& key) const noexcept;
  };

  bool isDuplicate(const PoseFactor& factor);
  void remember(const PoseFactor& factor);

  Fl2BridgeOptions options_;
  Fl2BridgeStats stats_;
  std::deque<SequenceKey> sequence_order_;
  std::unordered_set<SequenceKey, SequenceKeyHash> seen_sequences_;
};

}  // namespace superlivo_a::combo
