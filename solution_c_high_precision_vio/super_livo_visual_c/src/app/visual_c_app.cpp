// ============================================================================
// 方案 C · 独立 ROS2 节点入口
// ----------------------------------------------------------------------------
// 与方案 A/B 完全独立：只订阅相机 + IMU，输出独立 VIO 的 odometry/path/TF 与
// TUM 轨迹文件。不订阅 /lio/*，不链接 super_lio（无 GPL 传染，包许可 MIT）。
// 话题与参数命名沿用仓库统一约定（super_livo_visual.* 前缀、标定 overlay）。
// ============================================================================

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "super_livo_common/calibration_source.hpp"
#include "super_livo_visual_c/pipeline/visual_c_pipeline.hpp"

namespace {

constexpr char kVisualParamPrefix[] = "super_livo_visual.";

template <typename T>
T getOrDeclare(rclcpp::Node& node, const std::string& name, const T& def) {
  const std::string full = std::string(kVisualParamPrefix) + name;
  if (node.has_parameter(full)) {
    return node.get_parameter(full).get_value<T>();
  }
  return node.declare_parameter<T>(full, def);
}

class RosParamSource : public superlivo_c::ParamSource {
 public:
  explicit RosParamSource(rclcpp::Node& node) : node_(node) {}
  bool getBool(const std::string& n, bool d) override {
    return getOrDeclare<bool>(node_, n, d);
  }
  int getInt(const std::string& n, int d) override {
    return getOrDeclare<int>(node_, n, d);
  }
  double getDouble(const std::string& n, double d) override {
    return getOrDeclare<double>(node_, n, d);
  }
  std::string getString(const std::string& n, const std::string& d) override {
    return getOrDeclare<std::string>(node_, n, d);
  }
  std::vector<double> getDoubleArray(const std::string& n,
                                     const std::vector<double>& d) override {
    return getOrDeclare<std::vector<double>>(node_, n, d);
  }

 private:
  rclcpp::Node& node_;
};

/// 标定源覆盖装饰器（内参优先 camera_intrinsic.yaml，同 A/B 口径）。
class CalibrationOverlayParamSource : public superlivo_c::ParamSource {
 public:
  CalibrationOverlayParamSource(superlivo_c::ParamSource& base,
                                const superlivo_common::CalibrationData& calib)
      : base_(base), calib_(calib) {}

  bool getBool(const std::string& n, bool d) override { return base_.getBool(n, d); }
  int getInt(const std::string& n, int d) override {
    if (calib_.has_intrinsics) {
      if (n == "cam_width" && calib_.width > 0) return calib_.width;
      if (n == "cam_height" && calib_.height > 0) return calib_.height;
    }
    return base_.getInt(n, d);
  }
  double getDouble(const std::string& n, double d) override {
    if (calib_.has_intrinsics) {
      if (n == "cam_fx") return calib_.fx;
      if (n == "cam_fy") return calib_.fy;
      if (n == "cam_cx") return calib_.cx;
      if (n == "cam_cy") return calib_.cy;
    }
    return base_.getDouble(n, d);
  }
  std::string getString(const std::string& n, const std::string& d) override {
    return base_.getString(n, d);
  }
  std::vector<double> getDoubleArray(const std::string& n,
                                     const std::vector<double>& d) override {
    if (calib_.has_intrinsics && n == "cam_d" && !calib_.distortion.empty()) {
      return calib_.distortion;
    }
    return base_.getDoubleArray(n, d);
  }

 private:
  superlivo_c::ParamSource& base_;
  superlivo_common::CalibrationData calib_;
};

inline superlivo_common::CalibrationData loadCalibrationOverlay(rclcpp::Node& node) {
  const std::string intr_path =
      getOrDeclare<std::string>(node, "calib.camera_intrinsic_yaml", "");
  superlivo_common::CalibrationData intr_data;
  if (!intr_path.empty()) {
    std::string err;
    if (!superlivo_common::loadCameraIntrinsic(intr_path, intr_data, err)) {
      RCLCPP_WARN(node.get_logger(), "标定：读取 %s 失败（%s），内参回退 yaml",
                  intr_path.c_str(), err.c_str());
    }
  }
  if (intr_data.has_intrinsics) {
    // 与 A/B 一致：内参是全分辨率口径时，按 scale 缩放
    const double scale = getOrDeclare<double>(node, "scale", 0.5);
    intr_data.fx *= scale;
    intr_data.fy *= scale;
    intr_data.cx *= scale;
    intr_data.cy *= scale;
    intr_data.width = static_cast<int>(intr_data.width * scale);
    intr_data.height = static_cast<int>(intr_data.height * scale);
  }
  return intr_data;
}

builtin_interfaces::msg::Time toRosStamp(double sec) {
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(std::floor(sec));
  stamp.nanosec =
      static_cast<uint32_t>((sec - static_cast<double>(stamp.sec)) * 1e9);
  return stamp;
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("visual_c_app");

  RosParamSource param_source(*node);
  const auto calib = loadCalibrationOverlay(*node);
  CalibrationOverlayParamSource overlay_source(param_source, calib);

  // 离线确定性模式：给定 bag 路径则直接读包、按时间戳排序后严格顺序喂入，
  // 不依赖实时 ROS 回放（消除 IMU 到达时序 + 丢帧导致的 run-to-run 分叉）。
  // 离线无实时约束 → 强制后端单线程求解（Ceres 多线程归约顺序不定，是剩余
  // 非确定性的来源之一）。
  const std::string offline_bag =
      getOrDeclare<std::string>(*node, "offline_bag", std::string(""));
  if (!offline_bag.empty()) {
    getOrDeclare<int>(*node, "backend.num_threads", 1);
    node->set_parameter(
        rclcpp::Parameter("super_livo_visual.backend.num_threads", 1));
    RCLCPP_INFO(node->get_logger(), "[offline] backend.num_threads=%ld（确定性）",
                static_cast<long>(
                    node->get_parameter("super_livo_visual.backend.num_threads")
                        .as_int()));
    // 消除数值库自身的并行归约顺序：Eigen 内部线程池 + OpenCV 线程数
    // （Ceres 线程池已由 num_threads=1 固定；Eigen/OpenCV 若不固定仍会引入
    //  run-to-run 浮点求和顺序差异 → VIO 中途分叉）。
    Eigen::setNbThreads(1);
    cv::setNumThreads(1);
  }

  auto pipeline = std::make_shared<superlivo_c::VisualCPipeline>(overlay_source);

  // ---- 发布器 ----
  auto odom_pub = node->create_publisher<nav_msgs::msg::Odometry>(
      "super_livo_visual_c/odom", rclcpp::SensorDataQoS());
  auto path_pub = node->create_publisher<nav_msgs::msg::Path>(
      "super_livo_visual_c/path", rclcpp::SensorDataQoS());
  auto path_msg = std::make_shared<nav_msgs::msg::Path>();
  path_msg->header.frame_id = "world";
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

  const bool enable_tf = getOrDeclare<bool>(*node, "odom.enable_tf", true);
  if (enable_tf) {
    tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(node);
  }

  const auto logger = node->get_logger();
  pipeline->setOdomCallback([&](const superlivo_c::PoseSample& s) {
    const auto ros_stamp = toRosStamp(s.stamp);
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = ros_stamp;
    odom.header.frame_id = "world";
    odom.child_frame_id = "imu";
    odom.pose.pose.position.x = s.T_w_i.translation().x();
    odom.pose.pose.position.y = s.T_w_i.translation().y();
    odom.pose.pose.position.z = s.T_w_i.translation().z();
    const Eigen::Quaterniond q(s.T_w_i.linear());
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom_pub->publish(odom);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = odom.header;
    pose.pose = odom.pose.pose;
    path_msg->header.stamp = ros_stamp;
    path_msg->poses.push_back(pose);
    path_pub->publish(*path_msg);

    if (tf_broadcaster) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = ros_stamp;
      tf.header.frame_id = "world";
      tf.child_frame_id = "imu";
      tf.transform.translation.x = s.T_w_i.translation().x();
      tf.transform.translation.y = s.T_w_i.translation().y();
      tf.transform.translation.z = s.T_w_i.translation().z();
      tf.transform.rotation.x = q.x();
      tf.transform.rotation.y = q.y();
      tf.transform.rotation.z = q.z();
      tf.transform.rotation.w = q.w();
      tf_broadcaster->sendTransform(tf);
    }
  });

  pipeline->setLogCallback([&](superlivo_c::VisualCPipeline::LogLevel lv,
                               const std::string& msg) {
    if (lv == superlivo_c::VisualCPipeline::LogLevel::kInfo) {
      RCLCPP_INFO(logger, "%s", msg.c_str());
    } else if (lv == superlivo_c::VisualCPipeline::LogLevel::kWarn) {
      RCLCPP_WARN(logger, "%s", msg.c_str());
    } else {
      RCLCPP_ERROR(logger, "%s", msg.c_str());
    }
  });

  // ---- 图像订阅（header + img_time_offset = 真实采集时刻）----
  const std::string image_topic =
      getOrDeclare<std::string>(*node, "image_topic", "/left_camera/image");
  const bool image_qos_reliable =
      getOrDeclare<bool>(*node, "image.qos_reliable", true);
  const double img_time_offset =
      getOrDeclare<double>(*node, "img_time_offset", 0.1);
  const auto img_logger = logger;
  auto* pipeline_raw = pipeline.get();
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group =
      node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  const auto image_qos =
      image_qos_reliable ? rclcpp::QoS(rclcpp::KeepLast(10)).reliable()
                         : rclcpp::QoS(rclcpp::SensorDataQoS());
  auto image_sub = node->create_subscription<sensor_msgs::msg::Image>(
      image_topic, image_qos,
      [pipeline_raw, img_time_offset, img_logger](
          const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        const double stamp = rclcpp::Time(msg->header.stamp).seconds() + img_time_offset;
        try {
          // 浅拷贝：引用消息内存，消息指针作 keepalive（消费完释放）
          if (msg->encoding == sensor_msgs::image_encodings::MONO8 ||
              msg->encoding == sensor_msgs::image_encodings::BGR8) {
            const int type =
                msg->encoding == sensor_msgs::image_encodings::MONO8 ? CV_8UC1 : CV_8UC3;
            cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width),
                         type, const_cast<uint8_t*>(msg->data.data()), msg->step);
            pipeline_raw->submitImage(view, stamp, msg);
          } else {
            const cv_bridge::CvImagePtr cv_ptr =
                cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
            if (!cv_ptr || cv_ptr->image.empty()) return;
            pipeline_raw->submitImage(cv_ptr->image, stamp);
          }
        } catch (const cv_bridge::Exception& e) {
          static rclcpp::Clock throttle_clock;
          RCLCPP_WARN_THROTTLE(img_logger, throttle_clock, 5000, "cv_bridge: %s",
                               e.what());
        }
      },
      sub_options);

  // ---- IMU 订阅 ----
  const std::string imu_topic =
      getOrDeclare<std::string>(*node, "imu_topic", "/livox/imu");
  auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, rclcpp::SensorDataQoS(),
      [pipeline_raw](const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
        const Eigen::Vector3d acc(msg->linear_acceleration.x,
                                  msg->linear_acceleration.y,
                                  msg->linear_acceleration.z);
        const Eigen::Vector3d gyro(msg->angular_velocity.x,
                                   msg->angular_velocity.y,
                                   msg->angular_velocity.z);
        pipeline_raw->submitImu(acc, gyro,
                                rclcpp::Time(msg->header.stamp).seconds());
      });

  // ---- 离线确定性馈送（若 offline_bag 指定则跳过实时订阅/自旋）----
  if (!offline_bag.empty()) {
    RCLCPP_INFO(logger, "[offline] 读取 bag：%s（image=%s imu=%s）",
                offline_bag.c_str(), image_topic.c_str(), imu_topic.c_str());
    rosbag2_cpp::Reader reader;
    rosbag2_storage::StorageOptions storage_opt;
    storage_opt.uri = offline_bag;
    rosbag2_cpp::ConverterOptions conv_opt;
    conv_opt.input_serialization_format = "cdr";
    conv_opt.output_serialization_format = "cdr";
    reader.open(storage_opt, conv_opt);

    std::vector<rosbag2_storage::SerializedBagMessageSharedPtr> msgs;
    while (reader.has_next()) {
      auto m = reader.read_next();
      if (m->topic_name == image_topic || m->topic_name == imu_topic) {
        msgs.push_back(m);
      }
    }
    std::stable_sort(msgs.begin(), msgs.end(),
                     [](const auto& a, const auto& b) {
                       return a->time_stamp < b->time_stamp;
                     });
    RCLCPP_INFO(logger, "[offline] 读到 %zu 条消息（已按时间戳排序）",
                msgs.size());

    // 调试/快速验证：限制处理图像帧数（0=整包）；只影响喂入长度，不改变顺序语义
    const int max_images =
        getOrDeclare<int>(*node, "offline_max_images", 0);
    rclcpp::Serialization<sensor_msgs::msg::Imu> imu_ser;
    rclcpp::Serialization<sensor_msgs::msg::Image> img_ser;
    size_t n_img = 0, n_imu = 0;
    for (auto& m : msgs) {
      if (max_images > 0 && static_cast<int>(n_img) >= max_images) break;
      rclcpp::SerializedMessage ser(*m->serialized_data);
      if (m->topic_name == imu_topic) {
        sensor_msgs::msg::Imu imu;
        imu_ser.deserialize_message(&ser, &imu);
        const Eigen::Vector3d acc(imu.linear_acceleration.x,
                                  imu.linear_acceleration.y,
                                  imu.linear_acceleration.z);
        const Eigen::Vector3d gyro(imu.angular_velocity.x,
                                   imu.angular_velocity.y,
                                   imu.angular_velocity.z);
        pipeline->submitImu(acc, gyro, rclcpp::Time(imu.header.stamp).seconds());
        ++n_imu;
      } else {
        sensor_msgs::msg::Image img;
        img_ser.deserialize_message(&ser, &img);
        const double stamp =
            rclcpp::Time(img.header.stamp).seconds() + img_time_offset;
        if (img.encoding == sensor_msgs::image_encodings::MONO8 ||
            img.encoding == sensor_msgs::image_encodings::BGR8) {
          const int type =
              img.encoding == sensor_msgs::image_encodings::MONO8 ? CV_8UC1
                                                                  : CV_8UC3;
          cv::Mat view(img.height, img.width, type,
                       const_cast<uint8_t*>(img.data.data()), img.step);
          pipeline->submitImage(view, stamp);
        } else {
          const auto cv_ptr =
              cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::BGR8);
          if (cv_ptr && !cv_ptr->image.empty()) {
            // 必须把图像 buffer 作为 keepalive 传入：ev.image 是浅拷贝，cv_ptr
            // 在本作用域结束即析构 → worker 线程会读到已释放内存（use-after-
            // free）→ 随机坏帧 → run-to-run 结果分叉（实测同码 kf 60~347）。
            pipeline->submitImage(cv_ptr->image, stamp, cv_ptr);
          }
        }
        ++n_img;
        // 每帧图像后 flush：严格按时间戳顺序处理、队列不膨胀、绝无丢帧
        pipeline->flush();
      }
    }
    RCLCPP_INFO(logger, "[offline] 馈送完成：image=%zu imu=%zu", n_img, n_imu);
    pipeline->flush();
    pipeline->shutdownAndSave();
    RCLCPP_INFO(logger, "[visual_c] %s", pipeline->statsString().c_str());
    rclcpp::shutdown();
    return 0;
  }

  // 1Hz 统计打印
  auto report_timer = node->create_wall_timer(
      std::chrono::seconds(1), [pipeline_raw, logger]() {
        RCLCPP_INFO(logger, "[visual_c] %s", pipeline_raw->statsString().c_str());
      });

  rclcpp::on_shutdown([pipeline, logger]() {
    RCLCPP_INFO(logger, "[visual_c] shutdown：排空队列并落盘 TUM");
    pipeline->flush();
    pipeline->shutdownAndSave();
    RCLCPP_INFO(logger, "[visual_c] %s", pipeline->statsString().c_str());
  });

  // 单线程执行器：image/imu 两个订阅的回调只做入队（重活在 pipeline 自有
  // worker 线程），单线程可让入队顺序严格跟随 bag 时间戳顺序，消除多线程
  // 交错导致的 run-to-run 非确定性（实测同码两次 45.6% vs 88.9%）。
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  // 兜底：shutdown 钩子与主线程退出时序不保证有序，再同步保存一次（幂等）
  pipeline->flush();
  pipeline->shutdownAndSave();

  rclcpp::shutdown();
  return 0;
}
