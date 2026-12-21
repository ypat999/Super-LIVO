// Deterministic, ROS-bag-free LIO StateEstimation parity fixture.
// Built separately against the original and paper-port include/lib trees.
#include "voxel_map.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <tuple>

namespace {

void addPoint(const PointCloudXYZI::Ptr &cloud, float x, float y, float z) {
  PointType p;
  p.x = x;
  p.y = y;
  p.z = z;
  p.intensity = 1.0f;
  p.curvature = 0.0f;
  cloud->push_back(p);
}

uint64_t mixBits(uint64_t h, uint64_t v) {
  v += 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
  h ^= v;
  h ^= h >> 30;
  h *= 0xbf58476d1ce4e5b9ULL;
  h ^= h >> 27;
  h *= 0x94d049bb133111ebULL;
  h ^= h >> 31;
  return h;
}

template <typename T> uint64_t hashScalar(uint64_t h, const T &value) {
  static_assert(std::is_trivially_copyable<T>::value, "scalar hash");
  uint64_t bits = 0;
  std::memcpy(&bits, &value, std::min(sizeof(T), sizeof(bits)));
  return mixBits(h, bits);
}

void dumpMap(const VoxelMapManager &manager, const std::string &path) {
  std::ofstream out(path);
  out << std::setprecision(std::numeric_limits<double>::max_digits10);
  std::map<std::tuple<int64_t, int64_t, int64_t>, const VoxelOctoTree *> nodes;
  for (const auto &entry : manager.voxel_map_)
    nodes.emplace(std::make_tuple(entry.first.x, entry.first.y, entry.first.z),
                  entry.second);
  for (const auto &entry : nodes) {
    const auto *node = entry.second;
    const auto *plane = node->plane_ptr_;
    out << std::get<0>(entry.first) << ' ' << std::get<1>(entry.first) << ' '
        << std::get<2>(entry.first) << ' ' << node->layer_ << ' '
        << node->octo_state_ << ' ' << node->new_points_ << ' '
        << node->temp_points_.size() << ' ' << plane->is_plane_ << ' '
        << plane->points_size_ << ' ' << plane->radius_ << ' ' << plane->d_;
    for (int r = 0; r < 3; ++r) out << ' ' << plane->center_(r);
    for (int r = 0; r < 3; ++r) out << ' ' << plane->normal_(r);
    for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c)
      out << ' ' << plane->plane_var_(r, c);
    out << '\n';
  }
}

uint64_t mapHash(const VoxelMapManager &manager) {
  std::map<std::tuple<int64_t, int64_t, int64_t>, const VoxelOctoTree *> nodes;
  for (const auto &entry : manager.voxel_map_) {
    nodes.emplace(std::make_tuple(entry.first.x, entry.first.y, entry.first.z),
                  entry.second);
  }
  uint64_t h = 1469598103934665603ULL;
  h = mixBits(h, nodes.size());
  for (const auto &entry : nodes) {
    h = hashScalar(h, std::get<0>(entry.first));
    h = hashScalar(h, std::get<1>(entry.first));
    h = hashScalar(h, std::get<2>(entry.first));
    const VoxelOctoTree *node = entry.second;
    h = hashScalar(h, node->layer_);
    h = hashScalar(h, node->octo_state_);
    h = hashScalar(h, node->new_points_);
    h = hashScalar(h, node->temp_points_.size());
    h = hashScalar(h, node->plane_ptr_->is_plane_);
    if (node->plane_ptr_->is_plane_) {
      for (int r = 0; r < 3; ++r) h = hashScalar(h, node->plane_ptr_->center_(r));
      for (int r = 0; r < 3; ++r) h = hashScalar(h, node->plane_ptr_->normal_(r));
      for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c)
        h = hashScalar(h, node->plane_ptr_->plane_var_(r, c));
    }
  }
  return h;
}

StatesGroup makePrior() {
  StatesGroup s;
  s.rot_end = Eigen::Matrix3d::Identity();
  s.pos_end = Eigen::Vector3d::Zero();
  s.vel_end = Eigen::Vector3d::Zero();
  s.bias_g = Eigen::Vector3d::Zero();
  s.bias_a = Eigen::Vector3d::Zero();
  s.gravity = Eigen::Vector3d(0.0, 0.0, -9.81);
  s.inv_expo_time = 1.0;
  s.cov = Eigen::Matrix<double, DIM_STATE, DIM_STATE>::Identity() * 1e-3;
  s.cov(6, 6) = 1e-5;
  s.cov.block<9, 9>(10, 10) = Eigen::Matrix<double, 9, 9>::Identity() * 1e-5;
  return s;
}

}  // namespace

int main(int argc, char **argv) {
  const std::string output = argc > 1 ? argv[1] : "";
  VoxelMapConfig cfg{};
  cfg.max_voxel_size_ = 0.5;
  cfg.max_layer_ = 2;
  cfg.max_iterations_ = 5;
  cfg.layer_init_num_ = {5, 5, 5, 5, 5};
  cfg.max_points_num_ = 50;
  cfg.planner_threshold_ = 0.0025;
  cfg.beam_err_ = 0.05;
  cfg.dept_err_ = 0.02;
  cfg.sigma_num_ = 3.0;
  cfg.is_pub_plane_map_ = false;
  cfg.map_sliding_en = false;

  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> map;
  VoxelMapManager manager(cfg, map);
  manager.extR_ = Eigen::Matrix3d::Identity();
  manager.extT_ = Eigen::Vector3d::Zero();

  // A deterministic room: floor and two walls give observable translation and
  // rotation while remaining simple enough for exact input reconstruction.
  PointCloudXYZI::Ptr world(new PointCloudXYZI());
  for (int ix = -20; ix <= 20; ++ix) {
    for (int iy = -20; iy <= 20; ++iy) {
      addPoint(world, ix * 0.2f, iy * 0.2f, 0.0f);
    }
  }
  for (int iy = -20; iy <= 20; ++iy) {
    for (int iz = 0; iz <= 12; ++iz) {
      addPoint(world, -4.0f, iy * 0.2f, iz * 0.2f);
      addPoint(world, 4.0f, iy * 0.2f, iz * 0.2f);
    }
  }

  manager.feats_down_world_ = world;
  *manager.feats_down_body_ = *world;
  manager.feats_down_size_ = static_cast<int>(world->size());
  StatesGroup prior = makePrior();
  manager.state_ = prior;
  manager.BuildVoxelMap();

  // A fixed scan with a small known pose perturbation in the prior nominal.
  // The map itself remains the same for both executables.
  std::vector<std::vector<double>> frames;
  for (int frame = 0; frame < 6; ++frame) {
    StatesGroup propagated = manager.state_;
    propagated.pos_end += Eigen::Vector3d(0.0004 * frame, -0.0002, 0.00005);
    manager.state_ = propagated;
    manager.StateEstimation(propagated);

    pcl::PointCloud<pcl::PointXYZI>::Ptr world_lidar(new pcl::PointCloud<pcl::PointXYZI>());
    manager.TransformLidar(manager.state_.rot_end, manager.state_.pos_end,
                           manager.feats_down_body_, world_lidar);
    for (size_t i = 0; i < world_lidar->points.size(); ++i) {
      manager.pv_list_[i].point_w << world_lidar->points[i].x,
          world_lidar->points[i].y, world_lidar->points[i].z;
      M3D cross = manager.cross_mat_list_[i];
      M3D var = manager.body_cov_list_[i];
      var = (manager.state_.rot_end * manager.extR_) * var *
                (manager.state_.rot_end * manager.extR_).transpose() +
            (-cross) * manager.state_.cov.block<3, 3>(0, 0) *
                (-cross).transpose() +
            manager.state_.cov.block<3, 3>(3, 3);
      manager.pv_list_[i].var = var;
    }
    manager.UpdateVoxelMap(manager.pv_list_);
    frames.push_back({static_cast<double>(frame),
                      static_cast<double>(manager.effct_feat_num_),
                      manager.state_.pos_end.x(), manager.state_.pos_end.y(),
                      manager.state_.pos_end.z()});
  }

  std::ostringstream out;
  out << std::setprecision(std::numeric_limits<double>::max_digits10);
  out << "{\n";
  out << "  \"input_points\": " << world->size() << ",\n";
  out << "  \"effective_features\": " << manager.effct_feat_num_ << ",\n";
  out << "  \"downsampled\": " << manager.feats_down_size_ << ",\n";
  out << "  \"voxels\": " << manager.voxel_map_.size() << ",\n";
  out << "  \"map_hash\": \"" << std::hex << mapHash(manager) << std::dec << "\",\n";
  out << "  \"frames\": [";
  for (size_t i = 0; i < frames.size(); ++i) {
    out << (i ? ",[" : "[");
    for (size_t j = 0; j < frames[i].size(); ++j)
      out << (j ? "," : "") << frames[i][j];
    out << "]";
  }
  out << "],\n";
  out << "  \"rot\": [";
  for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c)
    out << (r || c ? "," : "") << manager.state_.rot_end(r, c);
  out << "],\n  \"pos\": [";
  for (int i = 0; i < 3; ++i) out << (i ? "," : "") << manager.state_.pos_end(i);
  out << "],\n  \"vel\": [";
  for (int i = 0; i < 3; ++i) out << (i ? "," : "") << manager.state_.vel_end(i);
  out << "],\n  \"bias_g\": [";
  for (int i = 0; i < 3; ++i) out << (i ? "," : "") << manager.state_.bias_g(i);
  out << "],\n  \"bias_a\": [";
  for (int i = 0; i < 3; ++i) out << (i ? "," : "") << manager.state_.bias_a(i);
  out << "],\n  \"gravity\": [";
  for (int i = 0; i < 3; ++i) out << (i ? "," : "") << manager.state_.gravity(i);
  out << "],\n  \"inv_expo\": " << manager.state_.inv_expo_time << ",\n";
  out << "  \"cov\": [";
  for (int r = 0; r < DIM_STATE; ++r) for (int c = 0; c < DIM_STATE; ++c)
    out << (r || c ? "," : "") << manager.state_.cov(r, c);
  out << "]\n}\n";

  if (!output.empty()) {
    dumpMap(manager, output + ".map.txt");
    FILE *f = fopen(output.c_str(), "w");
    if (!f) return 3;
    fputs(out.str().c_str(), f);
    fclose(f);
  } else {
    std::cout << out.str();
  }
  std::cerr << "FIXTURE input=" << world->size()
            << " effective=" << manager.effct_feat_num_
            << " voxels=" << manager.voxel_map_.size() << "\n";
  return manager.effct_feat_num_ > 100 ? 0 : 2;
}
