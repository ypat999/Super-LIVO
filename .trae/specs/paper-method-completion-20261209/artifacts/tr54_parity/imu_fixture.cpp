// Deterministic IMU propagation + backward deskew parity fixture.
#include "IMU_Processing.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>

namespace {

sensor_msgs::msg::Imu::ConstSharedPtr imuAt(double t, double wz) {
  auto m = std::make_shared<sensor_msgs::msg::Imu>();
  const int32_t sec = static_cast<int32_t>(std::floor(t));
  m->header.stamp.sec = sec;
  m->header.stamp.nanosec = static_cast<uint32_t>(std::llround((t-sec)*1e9));
  m->angular_velocity.x = 0.01;
  m->angular_velocity.y = -0.02;
  m->angular_velocity.z = wz;
  m->linear_acceleration.x = 0.05;
  m->linear_acceleration.y = -0.03;
  m->linear_acceleration.z = 9.81;
  return m;
}

PointCloudXYZI::Ptr makeScan(double t0) {
  auto cloud = pcl::make_shared<PointCloudXYZI>();
  for (int row = 0; row < 20; ++row) {
    for (int k = 0; k < 50; ++k) {
      PointType p;
      p.x = 1.0f + 0.03f * k;
      p.y = -0.6f + 0.06f * row;
      p.z = -0.2f + 0.01f * (k % 7);
      p.intensity = 10.0f + row;
      p.curvature = static_cast<float>(k * 2.0 + row * 0.1);  // 0..98 ms
      if (std::getenv("IMU_FIXTURE_ZERO_TIME")) p.curvature = 0.0f;
      cloud->push_back(p);
    }
  }
  // LIVO synchronization/backward propagation assumes a time-ordered scan.
  std::sort(cloud->points.begin(), cloud->points.end(),
            [](const PointType &a, const PointType &b) {
              return a.curvature < b.curvature;
            });
  cloud->width = cloud->size();
  cloud->height = 1;
  cloud->is_dense = true;
  return cloud;
}

MeasureGroup makeGroup(double beg, double end, bool initialization) {
  MeasureGroup g;
  g.lio_time = end;
  // For normal propagation last_imu is prepended by UndistortPcl, so only
  // samples strictly after beg and through end belong to the group.
  // Initialization consumes the group directly; include its first sample once.
  for (int i = initialization ? 0 : 1; i <= 20; ++i) {
    const double t = beg + (end-beg) * i / 20.0;
    g.imu.push_back(imuAt(t, 0.05 + 0.002 * i));
  }
  return g;
}

}  // namespace

int main(int argc, char **argv) {
  const std::string output = argc > 1 ? argv[1] : "";
  ImuProcess imu;
  imu.set_extrinsic(V3D(0.04165, 0.02326, -0.0284), M3D::Identity());
  imu.set_gyr_cov_scale(V3D(0.3, 0.3, 0.3));
  imu.set_acc_cov_scale(V3D(0.5, 0.5, 0.5));
  imu.set_gyr_bias_cov(V3D(1e-4, 1e-4, 1e-4));
  imu.set_acc_bias_cov(V3D(1e-4, 1e-4, 1e-4));
  imu.set_imu_init_frame_num(30);

  StatesGroup state;
  state.gravity = V3D(0, 0, -9.81);
  state.cov = Eigen::Matrix<double, DIM_STATE, DIM_STATE>::Identity() * 1e-3;
  const double t0 = 1000.0;
  std::vector<std::vector<double>> frames;
  std::vector<size_t> cloud_sizes;

  // Exactly two initialization windows: N starts at 1 and each adds 21 samples,
  // so both implementations finish with the same mean and last_imu timestamp.
  for (int k = 0; k < 2; ++k) {
    LidarMeasureGroup meas;
    meas.lio_vio_flg = LIO;
    meas.lidar_frame_beg_time = t0 + 0.1*k;
    meas.pcl_proc_cur = makeScan(t0 + 0.1*k);
    meas.lidar = meas.pcl_proc_cur;
    meas.measures.push_back(makeGroup(t0 + 0.1*k, t0 + 0.1*(k+1), k == 0));
    auto out = pcl::make_shared<PointCloudXYZI>();
    imu.Process2(meas, state, out);
  }
  if (imu.imu_need_init) {
    std::cerr << "initialization did not finish\n";
    return 2;
  }

  const int warmup = std::getenv("IMU_FIXTURE_WARMUP") ? 1 : 0;
  for (int k = -warmup; k < 6; ++k) {
    const double beg = t0 + 0.1*(2+k);
    const double end = beg + 0.1;
    LidarMeasureGroup meas;
    meas.lio_vio_flg = LIO;
    meas.lidar_frame_beg_time = beg;
    meas.pcl_proc_cur = makeScan(beg);
    meas.lidar = meas.pcl_proc_cur;
    meas.measures.push_back(makeGroup(beg, end, false));
    auto out = pcl::make_shared<PointCloudXYZI>();
    imu.Process2(meas, state, out);
    cloud_sizes.push_back(out->size());
    if (k < 0) continue;
    std::vector<double> row;
    row.reserve(28 + 5 * out->size());
    const auto add = [&row](double value) { row.push_back(value); };
    add(k); add(meas.last_lio_update_time);
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) add(state.rot_end(r,c));
    add(state.pos_end.x()); add(state.pos_end.y()); add(state.pos_end.z());
    add(state.vel_end.x()); add(state.vel_end.y()); add(state.vel_end.z());
    add(state.bias_g.x()); add(state.bias_g.y()); add(state.bias_g.z());
    add(state.bias_a.x()); add(state.bias_a.y()); add(state.bias_a.z());
    add(state.gravity.x()); add(state.gravity.y()); add(state.gravity.z());
    add(state.inv_expo_time); add(static_cast<double>(out->size()));
    for (const auto &p : out->points) {
      row.push_back(p.x); row.push_back(p.y); row.push_back(p.z);
      row.push_back(p.intensity); row.push_back(p.curvature);
    }
    if (k == 0) {
      std::cerr << "POINT_LAYOUT sizeof=" << sizeof(PointType)
                << " x=" << offsetof(PointType, x)
                << " y=" << offsetof(PointType, y)
                << " z=" << offsetof(PointType, z)
                << " intensity=" << offsetof(PointType, intensity)
                << " curvature=" << offsetof(PointType, curvature)
                << " data[952]=" << out->points[952].x << ','
                << out->points[952].y << ',' << out->points[952].z << ','
                << out->points[952].intensity << ','
                << out->points[952].curvature << '\n';
    }
    frames.push_back(std::move(row));
  }

  std::ostringstream out;
  out << std::setprecision(std::numeric_limits<double>::max_digits10);
  out << "{\n  \"frames\": [";
  for (size_t i=0;i<frames.size();++i) {
    out << (i ? ",\n  [" : "\n  [");
    for (size_t j=0;j<frames[i].size();++j) out << (j?",":"") << frames[i][j];
    out << ']';
  }
  out << "\n  ],\n  \"cov\": [";
  for (int r=0;r<DIM_STATE;++r) for (int c=0;c<DIM_STATE;++c)
    out << (r||c?",":"") << state.cov(r,c);
  out << "]\n}\n";
  if (!output.empty()) {
    std::ofstream f(output);
    f << out.str();
  } else std::cout << out.str();
  std::cerr << "IMU_FIXTURE frames=" << frames.size() << " points="
            << (frames.empty()?0:frames.back().back()) << "\n";
  return frames.size() == 6 ? 0 : 3;
}
