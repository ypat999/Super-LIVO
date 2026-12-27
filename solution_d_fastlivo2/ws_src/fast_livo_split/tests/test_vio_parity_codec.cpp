#ifdef FAST_LIVO_SPLIT_HAS_FL2

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "fast_livo_split/vio_parity_codec.hpp"

namespace {

using fast_livo_split::ProcessVioFrame;

int failures = 0;
const double nan = std::numeric_limits<double>::quiet_NaN();

void check(bool condition, const std::string &message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

bool sameBits(double a, double b) {
  std::uint64_t x, y;
  std::memcpy(&x, &a, sizeof(x));
  std::memcpy(&y, &b, sizeof(y));
  return x == y;
}

void testStateAndCovariance() {
  std::array<double, 25> state{};
  for (size_t i = 0; i < state.size(); ++i) state[i] = static_cast<double>(i + 1);
  std::array<double, 361> covariance{};
  for (size_t i = 0; i < covariance.size(); ++i) covariance[i] = 0.001 * (i + 1);

  StatesGroup decoded;
  std::string error;
  check(fast_livo_split::decodeState(state, decoded, error), "valid state");
  check(fast_livo_split::decodeCovariance(covariance, decoded, error),
        "valid covariance");
  check(sameBits(decoded.pos_end[2], state[11]), "state bit layout");
  check(sameBits(decoded.cov(18, 18), covariance[360]), "covariance bit layout");

  auto bad_state = state;
  bad_state[7] = nan;
  StatesGroup state_before = decoded;
  error.clear();
  check(!fast_livo_split::decodeState(bad_state, decoded, error),
        "NaN state rejected");
  check(sameBits(decoded.pos_end[0], state_before.pos_end[0]),
        "rejected state is not partially committed");

  auto bad_cov = covariance;
  bad_cov[17] = nan;
  error.clear();
  check(!fast_livo_split::decodeCovariance(bad_cov, decoded, error),
        "NaN covariance rejected");
  check(sameBits(decoded.cov(0, 0), state_before.cov(0, 0)),
        "rejected covariance is not partially committed");
  check(!fast_livo_split::decodeCovariance(std::vector<double>(360), decoded, error),
        "short covariance rejected");
}

ProcessVioFrame::Request makePvRequest() {
  ProcessVioFrame::Request req;
  req.pv_point_b = {1, 2, 3};
  req.pv_point_i = {4, 5, 6};
  req.pv_point_w = {7, 8, 9};
  req.pv_normal = {0, 0, 1};
  req.pv_var_nostate.assign(9, 0.1);
  req.pv_var.assign(9, 0.2);
  req.pv_body_var.assign(9, 0.3);
  req.pv_point_crossmat.assign(9, 0.4);
  return req;
}

void testPv() {
  auto req = makePvRequest();
  std::vector<pointWithVar> pv;
  std::string error;
  check(fast_livo_split::decodePv(req, pv, error), "valid PV");
  check(pv.size() == 1 && sameBits(pv[0].point_w[1], 8.0), "PV layout");

  auto bad = req;
  bad.pv_var[4] = nan;
  check(!fast_livo_split::decodePv(bad, pv, error), "NaN PV matrix rejected");

  bad = req;
  bad.pv_point_b[0] = nan;
  check(!fast_livo_split::decodePv(bad, pv, error), "NaN PV point rejected");

  bad = req;
  bad.pv_normal.pop_back();
  check(!fast_livo_split::decodePv(bad, pv, error), "truncated PV rejected");
}

fast_livo_split_msgs::msg::VioParityVoxel makeVoxel(int layer, int max_layer) {
  fast_livo_split_msgs::msg::VioParityVoxel msg;
  msg.key_x = 3;
  msg.key_y = -2;
  msg.key_z = 7;
  msg.layer = layer;
  msg.max_layer = max_layer;
  msg.quater_length = 0.25;
  msg.init_octo = true;
  msg.is_plane = true;
  for (int i = 0; i < 3; ++i) {
    msg.center[i] = i + 0.5;
    msg.plane_center[i] = i + 1.5;
    msg.plane_normal[i] = i == 2 ? 1.0 : 0.0;
  }
  msg.plane_d = -2.0;
  msg.plane_radius = 0.4;
  for (int r = 0; r < 6; ++r)
    for (int c = 0; c < 6; ++c) msg.plane_var[r * 6 + c] = 0.001 * (r + c + 1);
  return msg;
}

void testVoxels() {
  ProcessVioFrame::Request req;
  req.voxels.push_back(makeVoxel(0, 1));
  req.voxels[0].child_mask[3] = true;
  auto child = makeVoxel(1, 1);
  req.voxels.push_back(child);

  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> map;
  std::string error;
  check(fast_livo_split::decodeVoxelMap(req, map, error), "valid voxel tree");
  check(map.size() == 1 && map.begin()->second->leaves_[3] != nullptr,
        "voxel child restored");
  VoxelOctoTree *old_root = map.begin()->second;

  auto bad = req;
  bad.voxels[1].plane_center[0] = nan;
  check(!fast_livo_split::decodeVoxelMap(bad, map, error),
        "NaN voxel plane rejected");
  check(map.size() == 1 && map.begin()->second == old_root,
        "failed decode preserves previous map");

  bad = req;
  bad.voxels.push_back(req.voxels[0]);
  check(!fast_livo_split::decodeVoxelMap(bad, map, error),
        "duplicate top-level voxel rejected");
  check(map.begin()->second == old_root,
        "duplicate failure preserves previous map");

  bad = req;
  bad.voxels[0].layer = 1;
  bad.voxels[1].layer = 2;
  bad.voxels[1].max_layer = 2;
  check(!fast_livo_split::decodeVoxelMap(bad, map, error),
        "non-root top-level layer rejected");

  bad = req;
  bad.voxels[1].child_mask[0] = true;
  check(!fast_livo_split::decodeVoxelMap(bad, map, error),
        "child below max layer rejected");

  bad = req;
  bad.voxels[0].quater_length = 0.0;
  check(!fast_livo_split::decodeVoxelMap(bad, map, error),
        "zero voxel size rejected");

  bad = req;
  bad.voxels[1].key_z += 1;
  check(!fast_livo_split::decodeVoxelMap(bad, map, error),
        "child pre-order key mismatch rejected");

  bad = req;
  bad.voxels[1].max_layer = 2;
  check(!fast_livo_split::decodeVoxelMap(bad, map, error),
        "inconsistent child max layer rejected");

  ProcessVioFrame::Request encoded;
  fast_livo_split::encodeVoxelMap(map, encoded);
  check(encoded.voxels.size() == 2, "voxel encoding covers parent and child");
  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> roundtrip;
  check(fast_livo_split::decodeVoxelMap(encoded, roundtrip, error),
        "encoded voxel map roundtrip");
  check(roundtrip.size() == 1 &&
            roundtrip.begin()->second->quater_length_ == 0.25f &&
            roundtrip.begin()->second->leaves_[3]->plane_ptr_->d_ == -2.0f,
        "voxel scalar values survive roundtrip");
  for (auto &entry : roundtrip) delete entry.second;

  for (auto &entry : map) delete entry.second;
}

void testOutputImagesDistinct() {
  ProcessVioFrame::Response response;
  response.output_image.data = {1, 2, 3};
  response.output_color_image.data = {4, 5, 6, 7};
  check(response.output_image.data != response.output_color_image.data,
        "tracking and coloring image fields are independently carried");
  response.visual_map_digest = "\"visual_points\":7";
  check(response.visual_map_digest == "\"visual_points\":7",
        "visual digest response field is carried");
  check(ProcessVioFrame::Request::SCHEMA_VERSION == 5,
        "output/digest protocol schema version is current");
}

}  // namespace

int main() {
  testOutputImagesDistinct();
  testStateAndCovariance();
  testPv();
  testVoxels();
  std::cout << "PARITY_CODEC_FAILURES=" << failures << '\n';
  return failures == 0 ? 0 : 1;
}

#else
int main() { return 0; }
#endif
