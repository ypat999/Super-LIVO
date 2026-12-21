# TR-5.4 partial parity evidence (2026-12-12)

This directory archives small diagnostics from `/tmp/paper_ports/tr54_20261212`.
It is **not** a TR-5.4 pass and does not close AC-5.

- `fixture_report.json`, `map_report.json`: PASS for the deterministic six-frame
  LIO `StateEstimation` + `UpdateVoxelMap` fixture. Original/port state and map
  structure agree within the recorded tolerances. Exact map hash equality is not
  required because plane covariance values differ at LSB level.
- `lio_fixture.cpp`: external driver compiled separately against original and
  port headers/static libraries with `-O3 -march=native -mtune=native
  -funroll-loops`. It is a diagnostic fixture, not a new production test target.
- `row19_report.json`: PASS for execution of the reduced 19D row path. It had
  photometric residuals and zero clones/joint updates. This is mode-coverage
  evidence, not original-vs-port numerical equivalence.
- `original_vs_port_report.json`: uncontrolled short ROS bag comparison. The
  original and port processed 83 versus 109 LIO updates, so the trajectory
  differences are not an RS regression measurement.
- `imu_fixture.cpp`, `imu_report.json`, `imu_warmup_report.json`: INCONCLUSIVE /
  FAIL for complete IMU/deskew parity. The unwarmed fixture matched state and
  covariance but differed in 48 first-frame deskewed points; later frames matched.
  Zero-curvature control was bit-identical. Original and port differ in
  initialization-time `last_prop_end_time` handling. The warm-up variant's IMU
  time chain was not validated; its larger differences must not be cited as a
  proven product regression.

Full same-input IMU propagation and complete multi-patch VIO optimization remain
open. See `tasks.md` section “TR-5.4 deterministic parity progress”.
