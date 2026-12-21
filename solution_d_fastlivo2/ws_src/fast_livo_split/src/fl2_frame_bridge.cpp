#ifdef FAST_LIVO_SPLIT_HAS_FL2

#include "fast_livo_split/fl2_frame_bridge.hpp"

#include <chrono>

#include <Eigen/Dense>

#include "fast_livo_split/message_conversion.hpp"

namespace fast_livo_split {

fast_livo_split_msgs::msg::LioFrame makeFl2LioFrame(LIVMapper& m,
                                                    uint64_t sequence) {
  using Msg = fast_livo_split_msgs::msg::LioFrame;
  Msg frame;
  frame.schema_version = Msg::SCHEMA_VERSION;
  frame.sequence = sequence;
  frame.source = "fl2";
  const double stamp = m.LidarMeasures.last_lio_update_time;
  frame.header.stamp = stampSeconds(stamp);
  frame.header.frame_id = "camera_init";
  frame.scan_beg_time = m.LidarMeasures.lidar_frame_beg_time;
  frame.scan_end_time = m.LidarMeasures.lidar_frame_end_time;
  // In LIVO scheduling, m.lio_time is the image cut time to which the LIO
  // state was propagated. Do not infer it from scan_end_time: image cuts can
  // lie inside a scan. ONLY_LIO has no image measure and keeps scan-end time.
  frame.image_time = m.LidarMeasures.measures.empty()
                         ? stamp
                         : m.LidarMeasures.measures.back().lio_time;
  frame.pose_time = stamp;
  frame.image_cut_time = frame.image_time;
  frame.pose_time_source = "last_lio_update_time";
  frame.wall_pub_time = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  frame.img_time_offset = m.img_time_offset;
  frame.lidar_time_offset = m.lidar_time_offset;

  const M3D R_il = m.extR;
  const V3D t_il = m.extT;
  frame.state.extrinsic_il = {R_il(0,0), R_il(0,1), R_il(0,2), t_il.x(),
                              R_il(1,0), R_il(1,1), R_il(1,2), t_il.y(),
                              R_il(2,0), R_il(2,1), R_il(2,2), t_il.z(),
                              0,0,0,1};
  frame.state.has_extrinsic_il = true;
  Eigen::Isometry3d T_il = Eigen::Isometry3d::Identity();
  T_il.linear() = R_il;
  T_il.translation() = t_il;
  Eigen::Isometry3d T_wi = Eigen::Isometry3d::Identity();
  T_wi.linear() = m._state.rot_end;
  T_wi.translation() = m._state.pos_end;
  const Eigen::Isometry3d T_wl = imuPoseToLidar(T_wi, T_il);

  Eigen::Isometry3d T_wi_prop = Eigen::Isometry3d::Identity();
  T_wi_prop.linear() = m.state_propagat.rot_end;
  T_wi_prop.translation() = m.state_propagat.pos_end;
  const Eigen::Isometry3d T_wl_prop = imuPoseToLidar(T_wi_prop, T_il);

  fillState(frame.state, T_wi, stamp, T_wl, T_wl_prop, true,
            m._state.vel_end, m._state.bias_g, m._state.bias_a,
            m._state.gravity, m._state.inv_expo_time, m._state.cov,
            "fl2-19");
  frame.state.has_full_state = true;

  if (m.feats_undistort && !m.feats_undistort->empty()) {
    sensor_msgs::msg::PointCloud2 cloud;
    pcl::toROSMsg(*m.feats_undistort, cloud);
    cloud.header.stamp = stampSeconds(stamp);
    cloud.header.frame_id = "body";
    frame.body_cloud = std::move(cloud);
  }
  if (!m._pv_list.empty()) {
    // Recompute world points from the post-update _pv_list; feats_down_world
    // was transformed before the LIO state update.
    pcl::PointCloud<PointType> world_now;
    world_now.reserve(m._pv_list.size());
    for (const auto& pv : m._pv_list) {
      PointType p;
      p.x = pv.point_w.x();
      p.y = pv.point_w.y();
      p.z = pv.point_w.z();
      world_now.push_back(p);
    }
    sensor_msgs::msg::PointCloud2 cloud;
    pcl::toROSMsg(world_now, cloud);
    cloud.header.stamp = stampSeconds(stamp);
    cloud.header.frame_id = "camera_init";
    frame.world_cloud = std::move(cloud);
    frame.has_world_cloud = true;
  }

  frame.points.reserve(m._pv_list.size());
  for (const auto& pv : m._pv_list) {
    fast_livo_split_msgs::msg::LioPoint out;
    out.point_w.x = pv.point_w.x();
    out.point_w.y = pv.point_w.y();
    out.point_w.z = pv.point_w.z();
    out.point_b.x = pv.point_b.x();
    out.point_b.y = pv.point_b.y();
    out.point_b.z = pv.point_b.z();
    out.normal.x = pv.normal.x();
    out.normal.y = pv.normal.y();
    out.normal.z = pv.normal.z();
    out.has_normal = pv.normal.allFinite() && pv.normal.norm() > 1e-9;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c)
        out.covariance[r * 3 + c] = pv.var(r, c);
    out.has_covariance = pv.var.allFinite();
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c)
        out.body_covariance[r * 3 + c] = pv.body_var(r, c);
    out.has_body_covariance = pv.body_var.allFinite();
    // pointWithVar carries measurement/pose covariance, not the LIO local
    // plane-fit residual variance. Keep the msg contract: negative = unknown.
    out.plane_residual_var = -1.0;
    frame.points.push_back(out);
  }
  frame.map_mode = frame.MAP_POINT_VARS;
  return frame;
}

}  // namespace fast_livo_split

#endif
