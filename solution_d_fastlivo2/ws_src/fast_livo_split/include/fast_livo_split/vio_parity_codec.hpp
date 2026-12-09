#pragma once

#ifdef FAST_LIVO_SPLIT_HAS_FL2

#include <cstdint>
#include <string>
#include <vector>

#include "LIVMapper.h"
#include "fast_livo_split_msgs/srv/process_vio_frame.hpp"

namespace fast_livo_split {

using ProcessVioFrame = fast_livo_split_msgs::srv::ProcessVioFrame;

template <typename Container>
void encodeState(const StatesGroup &s, Container &out) {
  size_t k = 0;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) out[k++] = s.rot_end(r, c);
  for (int i = 0; i < 3; ++i) out[k++] = s.pos_end[i];
  for (int i = 0; i < 3; ++i) out[k++] = s.vel_end[i];
  for (int i = 0; i < 3; ++i) out[k++] = s.bias_g[i];
  for (int i = 0; i < 3; ++i) out[k++] = s.bias_a[i];
  for (int i = 0; i < 3; ++i) out[k++] = s.gravity[i];
  out[k++] = s.inv_expo_time;
}

template <typename Container>
bool decodeState(const Container &in, StatesGroup &s, std::string &error) {
  if (in.size() != 25) {
    error = "state must contain 25 doubles, got " + std::to_string(in.size());
    return false;
  }
  size_t k = 0;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) s.rot_end(r, c) = in[k++];
  for (int i = 0; i < 3; ++i) s.pos_end[i] = in[k++];
  for (int i = 0; i < 3; ++i) s.vel_end[i] = in[k++];
  for (int i = 0; i < 3; ++i) s.bias_g[i] = in[k++];
  for (int i = 0; i < 3; ++i) s.bias_a[i] = in[k++];
  for (int i = 0; i < 3; ++i) s.gravity[i] = in[k++];
  s.inv_expo_time = in[k++];
  if (!s.rot_end.allFinite() || !s.pos_end.allFinite() ||
      !s.vel_end.allFinite() || !s.bias_g.allFinite() ||
      !s.bias_a.allFinite() || !s.gravity.allFinite() ||
      !s.cov.allFinite() || !std::isfinite(s.inv_expo_time)) {
    error = "non-finite state or covariance";
    return false;
  }
  return true;
}

template <typename Container>
void encodeCovariance(const StatesGroup &s, Container &out) {
  for (int r = 0; r < 19; ++r)
    for (int c = 0; c < 19; ++c) out[r * 19 + c] = s.cov(r, c);
}

template <typename Container>
bool decodeCovariance(const Container &in, StatesGroup &s,
                      std::string &error) {
  if (in.size() != 19 * 19) {
    error = "covariance must contain 361 doubles";
    return false;
  }
  for (int r = 0; r < 19; ++r)
    for (int c = 0; c < 19; ++c) s.cov(r, c) = in[r * 19 + c];
  return true;
}

inline void appendVector(std::vector<double> &out, const V3D &v) {
  for (int i = 0; i < 3; ++i) out.push_back(v[i]);
}

inline void appendMatrix(std::vector<double> &out, const M3D &m) {
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) out.push_back(m(r, c));
}

inline bool takeVector(const std::vector<double> &in, size_t &offset, V3D &v,
                       std::string &error) {
  if (offset + 3 > in.size()) {
    error = "truncated PV vector";
    return false;
  }
  for (int i = 0; i < 3; ++i) v[i] = in[offset++];
  return true;
}

inline bool takeMatrix(const std::vector<double> &in, size_t &offset, M3D &m,
                       std::string &error) {
  if (offset + 9 > in.size()) {
    error = "truncated PV matrix";
    return false;
  }
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) m(r, c) = in[offset++];
  return true;
}

inline void encodePv(const std::vector<pointWithVar> &pv,
                     ProcessVioFrame::Request &req) {
  const size_t n = pv.size();
  req.pv_point_b.reserve(3 * n);
  req.pv_point_i.reserve(3 * n);
  req.pv_point_w.reserve(3 * n);
  req.pv_normal.reserve(3 * n);
  req.pv_var_nostate.reserve(9 * n);
  req.pv_var.reserve(9 * n);
  req.pv_body_var.reserve(9 * n);
  req.pv_point_crossmat.reserve(9 * n);
  for (const auto &p : pv) {
    appendVector(req.pv_point_b, p.point_b);
    appendVector(req.pv_point_i, p.point_i);
    appendVector(req.pv_point_w, p.point_w);
    appendVector(req.pv_normal, p.normal);
    appendMatrix(req.pv_var_nostate, p.var_nostate);
    appendMatrix(req.pv_var, p.var);
    appendMatrix(req.pv_body_var, p.body_var);
    appendMatrix(req.pv_point_crossmat, p.point_crossmat);
  }
}

inline bool decodePv(const ProcessVioFrame::Request &req,
                     std::vector<pointWithVar> &pv, std::string &error) {
  const size_t vectors = req.pv_point_b.size();
  const size_t matrices = 3 * vectors;
  if (vectors % 3 != 0 ||
      req.pv_point_i.size() != vectors ||
      req.pv_point_w.size() != vectors ||
      req.pv_normal.size() != vectors ||
      req.pv_var_nostate.size() != matrices ||
      req.pv_var.size() != matrices ||
      req.pv_body_var.size() != matrices ||
      req.pv_point_crossmat.size() != matrices) {
    error = "inconsistent PV array lengths";
    return false;
  }
  const size_t n = vectors / 3;
  pv.clear();
  pv.resize(n);
  size_t ob = 0, oi = 0, ow = 0, on = 0, ovn = 0, ov = 0, obv = 0, ocm = 0;
  for (auto &p : pv) {
    if (!takeVector(req.pv_point_b, ob, p.point_b, error) ||
        !takeVector(req.pv_point_i, oi, p.point_i, error) ||
        !takeVector(req.pv_point_w, ow, p.point_w, error) ||
        !takeVector(req.pv_normal, on, p.normal, error) ||
        !takeMatrix(req.pv_var_nostate, ovn, p.var_nostate, error) ||
        !takeMatrix(req.pv_var, ov, p.var, error) ||
        !takeMatrix(req.pv_body_var, obv, p.body_var, error) ||
        !takeMatrix(req.pv_point_crossmat, ocm, p.point_crossmat, error)) {
      return false;
    }
  }
  return true;
}

inline void encodeVoxelTree(const VOXEL_LOCATION &key,
                            const VoxelOctoTree *node,
                            ProcessVioFrame::Request &req) {
  if (!node) return;
  fast_livo_split_msgs::msg::VioParityVoxel msg;
  msg.key_x = key.x;
  msg.key_y = key.y;
  msg.key_z = key.z;
  msg.layer = node->layer_;
  msg.max_layer = node->max_layer_;
  msg.quater_length = node->quater_length_;
  msg.init_octo = node->init_octo_;
  for (int i = 0; i < 3; ++i) msg.center[i] = node->voxel_center_[i];
  msg.is_plane = node->plane_ptr_ && node->plane_ptr_->is_plane_;
  if (node->plane_ptr_) {
    for (int i = 0; i < 3; ++i) {
      msg.plane_center[i] = node->plane_ptr_->center_[i];
      msg.plane_normal[i] = node->plane_ptr_->normal_[i];
    }
    msg.plane_d = node->plane_ptr_->d_;
    msg.plane_radius = node->plane_ptr_->radius_;
    for (int r = 0; r < 6; ++r)
      for (int c = 0; c < 6; ++c)
        msg.plane_var[r * 6 + c] = node->plane_ptr_->plane_var_(r, c);
  }
  for (int i = 0; i < 8; ++i) msg.child_mask[i] = node->leaves_[i] != nullptr;
  req.voxels.push_back(msg);
  // Pre-order: each parent is immediately followed by its child subtrees.
  for (int i = 0; i < 8; ++i)
    if (node->leaves_[i]) encodeVoxelTree(key, node->leaves_[i], req);
}

inline void encodeVoxelMap(
    const std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &map,
    ProcessVioFrame::Request &req) {
  req.voxels.clear();
  req.voxels.reserve(map.size());
  for (const auto &entry : map) encodeVoxelTree(entry.first, entry.second, req);
}

inline VoxelOctoTree *decodeVoxelNode(
    const std::vector<fast_livo_split_msgs::msg::VioParityVoxel> &msgs,
    size_t &cursor, const VOXEL_LOCATION &expected_key, int expected_layer,
    std::string &error) {
  if (cursor >= msgs.size()) {
    error = "truncated voxel tree";
    return nullptr;
  }
  const auto &msg = msgs[cursor];
  if (msg.key_x != expected_key.x || msg.key_y != expected_key.y ||
      msg.key_z != expected_key.z || msg.layer != expected_layer) {
    error = "voxel pre-order/key mismatch at index " + std::to_string(cursor);
    return nullptr;
  }
  auto *node = new VoxelOctoTree(1, msg.layer, 100, 100, 0.01f);
  node->max_layer_ = msg.max_layer;
  node->quater_length_ = msg.quater_length;
  node->init_octo_ = msg.init_octo;
  for (int i = 0; i < 3; ++i) node->voxel_center_[i] = msg.center[i];
  node->plane_ptr_->is_plane_ = msg.is_plane;
  for (int i = 0; i < 3; ++i) {
    node->plane_ptr_->center_[i] = msg.plane_center[i];
    node->plane_ptr_->normal_[i] = msg.plane_normal[i];
  }
  node->plane_ptr_->d_ = msg.plane_d;
  node->plane_ptr_->radius_ = static_cast<float>(msg.plane_radius);
  for (int r = 0; r < 6; ++r)
    for (int c = 0; c < 6; ++c)
      node->plane_ptr_->plane_var_(r, c) = msg.plane_var[r * 6 + c];
  ++cursor;
  for (int i = 0; i < 8; ++i) {
    if (msg.child_mask[i]) {
      node->leaves_[i] = decodeVoxelNode(msgs, cursor, expected_key,
                                         msg.layer + 1, error);
      if (!node->leaves_[i]) return nullptr;
    }
  }
  return node;
}

inline bool decodeVoxelMap(
    const ProcessVioFrame::Request &req,
    std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &map,
    std::string &error) {
  for (auto &entry : map) delete entry.second;
  map.clear();
  size_t cursor = 0;
  while (cursor < req.voxels.size()) {
    const VOXEL_LOCATION key(req.voxels[cursor].key_x,
                             req.voxels[cursor].key_y,
                             req.voxels[cursor].key_z);
    auto *node = decodeVoxelNode(req.voxels, cursor, key,
                                 req.voxels[cursor].layer, error);
    if (!node) return false;
    if (!map.emplace(key, node).second) {
      error = "duplicate top-level voxel key";
      return false;
    }
  }
  return true;
}

}  // namespace fast_livo_split

#endif
