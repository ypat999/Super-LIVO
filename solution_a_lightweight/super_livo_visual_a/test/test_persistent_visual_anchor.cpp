#include <cstdlib>
#include <iostream>
#include <limits>

#include "super_livo_visual_a/constraint/persistent_visual_anchor.hpp"

namespace {
int failures = 0;
void check(bool ok, const char* msg) {
  if (!ok) { std::cerr << "FAIL: " << msg << '\n'; ++failures; }
}

using superlivo_a::PersistentVisualAnchor;
using Q = PersistentVisualAnchor::Quality;
using S = PersistentVisualAnchor::Source;

PersistentVisualAnchor::Observation obs(int id, double t, double err = 1.0,
                                        bool degraded = false) {
  PersistentVisualAnchor::Observation o;
  o.feature_id = id;
  o.stamp = t;
  o.p_world = Eigen::Vector3d(1.0, 2.0, 3.0);
  o.pixel_error = err;
  o.valid = true;
  o.lidar_degraded = degraded;
  o.source = S::kHistorical;
  return o;
}
}  // namespace

int main() {
  PersistentVisualAnchor::Options opt;
  opt.keep_sec = 5.0;
  opt.max_anchors = 3;
  opt.mismatch_streak = 2;
  opt.recovery_success_frames = 2;
  opt.verification_frames = 3;  // creation frame plus two subsequent good frames
  PersistentVisualAnchor anchors(opt);

  auto r = anchors.observe(obs(1, 10.0));
  check(r.created && r.quality == Q::kPending && !r.usable,
        "new pending anchor must not emit trusted constraint");
  r = anchors.observe(obs(1, 10.1));
  check(r.quality == Q::kPending, "first subsequent good frame must not verify");
  r = anchors.observe(obs(1, 10.2));
  check(r.quality == Q::kNormal && r.usable, "third total good frame verifies normal");
  r = anchors.observe(obs(1, 10.3));
  check(r.quality == Q::kHealthy, "fourth total good frame promotes healthy");

  // Healthy historical coordinates cannot be silently overwritten.
  auto update = obs(1, 10.4);
  update.p_world = Eigen::Vector3d(1.05, 2.0, 3.0);
  update.allow_geometry_update = true;
  update.source = S::kCurrentLidarMap;
  r = anchors.observe(update);
  check(!r.geometry_replaced && anchors.get(1)->p_world.x() == 1.0,
        "healthy anchor geometry must be immutable");

  // Mismatch isolates without refreshing last_seen or changing coordinates.
  const double last_good = anchors.get(1)->last_seen;
  r = anchors.observe(obs(1, 11.0, 20.0));
  check(!r.usable && !r.isolated_now, "first mismatch is not isolated yet");
  r = anchors.observe(obs(1, 11.1, 20.0));
  check(r.isolated_now && anchors.get(1)->isolated, "second mismatch isolates");
  check(anchors.get(1)->last_seen == last_good,
        "mismatch must not refresh healthy last_seen");
  r = anchors.observe(obs(1, 11.2, 1.0));
  check(!r.usable && !r.recovered, "one good frame cannot recover isolated anchor");
  r = anchors.observe(obs(1, 11.3, 1.0));
  check(r.recovered && !anchors.get(1)->isolated, "second good frame recovers");

  // Pending candidates require current-map depth consistency; stale historical
  // agreement alone must not promote a point to normal/healthy.
  PersistentVisualAnchor::Options opts2 = opt;
  opts2.verification_frames = 2;
  PersistentVisualAnchor consistent(opts2);
  auto c = obs(50, 30.0);
  c.current_depth_error = 1.0;
  consistent.observe(c);
  c.stamp = 30.1;
  c.current_depth_error = 20.0;
  r = consistent.observe(c);
  check(r.quality == Q::kPending, "current-depth inconsistency blocks promotion");

  // Degraded creation remains low trust even with many good observations.
  r = anchors.observe(obs(2, 12.0, 1.0, true));
  for (int k = 1; k < 8; ++k) r = anchors.observe(obs(2, 12.0+k*.1, 1.0, true));
  check(r.quality == Q::kDegraded && r.variance_scale >= 4.0,
        "degraded-origin anchor stays downweighted");

  // Global mismatch protection prevents isolation/lifetime/geometry changes.
  const auto before = *anchors.get(1);
  anchors.setGlobalMismatchFraction(.9);
  auto bad = obs(1, 13.0, 100.0);
  r = anchors.observe(bad);
  check(!r.accepted && anchors.get(1)->mismatch_count == before.mismatch_count &&
        anchors.get(1)->last_seen == before.last_seen,
        "global anomaly must not isolate or refresh anchors");
  check(anchors.diagnostics().rejected_global == 1, "global rejection count");
  anchors.setGlobalMismatchFraction(0.0);

  // Expiry only after last healthy observation + keep_sec.
  check(anchors.prune(before.last_seen+4.9) == 0, "anchor expired too early");
  check(anchors.prune(before.last_seen+5.1) >= 1, "expired anchor not removed");
  check(anchors.get(1) == nullptr, "expired ID still present");

  // LRU hard cap; no unbounded growth and no ID reuse confusion.
  anchors.clear();
  for (int id = 1; id <= 5; ++id) {
    auto o = obs(id, 20.0+id*.01);
    anchors.observe(o);
  }
  check(anchors.diagnostics().anchors == 3, "max_anchors hard cap");
  check(anchors.get(1) == nullptr && anchors.get(2) == nullptr,
        "oldest anchors evicted first");
  check(anchors.get(5) != nullptr, "newest anchor retained");

  // Invalid/non-finite observations are rejected.
  const auto n0 = anchors.diagnostics().anchors;
  auto invalid = obs(99, 30.0);
  invalid.valid = false;
  anchors.observe(invalid);
  invalid = obs(99, 30.0);
  invalid.p_world(0) = std::numeric_limits<double>::quiet_NaN();
  anchors.observe(invalid);
  check(anchors.diagnostics().anchors == n0, "invalid/NaN created anchors");

  const auto d = anchors.diagnostics();
  check(d.created_total >= 5 && d.evicted_total == 2, "lifecycle counters");
  if (failures) {
    std::cerr << failures << " persistent anchor assertion(s) failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "test_persistent_visual_anchor PASS\n";
  return EXIT_SUCCESS;
}
