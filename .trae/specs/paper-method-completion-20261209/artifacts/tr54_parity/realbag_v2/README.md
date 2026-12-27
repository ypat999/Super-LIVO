# Real-bag direct parity and VIO sampling-bound evidence (2026-12-13)

These JSON files supplement `../README.md`. They are **not a TR-5.4 pass**.

## Identity correction

`fwd8_comparison.json`, `inv8_comparison.json`, `fwd30_comparison.json` and
`prebounds_full_original_vs_port.json` were generated when
`run_direct.sh` incorrectly read `$2` after `shift`. Both sides were the port
binary despite the old directory names. Their “original/port” interpretation is
withdrawn; retain them only as port/port evidence. See `identity_audit.json`
for provenance of each directory.

`verified_orig_vs_port_8.json` is the first valid distinct-binary comparison:

- original `/tmp/paper_ports/tr54_original_direct_build/fastlivo_mapping`
  SHA256 `414bf61ee04c021310ee02ae52dfcd500ba762eedff271fad1325b4f70c55a3f`;
- port `/tmp/paper_ports/completion_20261209/fl2_build/fastlivo_mapping`
  SHA256 `1eee04687a476ee4ab0d2491093d29d9ba432c967002a5b27e5d01c5f58853ea`;
- 1,802 input messages, sequence 159, `done.json=COMPLETE`; original node
  exited 139 during SIGINT/shutdown after algorithm completion;
- original had 19 guard skips versus port zero, including the known 200 ms
  false-gap and uninitialized-origin cases;
- 608/635 common state records differed, 985 versus 1,218 VIO iterations and
  57 versus 75 visual-selection records; first VIO hash difference at seq 10,
  before most guard skips.

Thus the true-original run is not an isolated RS comparison. Original lacks the
port's guard and IMU initialization/propagation fixes and may differ in earlier
LIO/visual state. Full original-vs-port equivalence remains open.

## Port sampling fix and repeatability

The exact patch-access bound helper is
`third_party/paper_ports/fl2/include/vio_sampling.hpp`. Forward sampling checks
`-scale` and `+2*scale` gradient neighbours; inverse/bilinear sampling checks
the required `+scale` neighbour. `vio_sampling_bounds` passes as an explicit
runtime-check test.

`boundsfix2_full_repeat_comparison.json` and
`boundsfix2_full_repeat_poses_pcd.json` cover two **port** runs after the fix:

- 30,157 input messages, 10,827 stage keys, 1,350 frame-input hashes,
  1,349 visual selections and 21,732 iterations per run;
- all critical state, z/H/exposure/solution/state hashes, acceptance and end
  flags identical; residual error/last_error LSB differences only;
- 1,351/1,351 identical pose lines;
- raw PCD 18,893,899 points, SHA256
  `8d720a36098f35b0c4937692a3ccb9adcf9cc228443a81b69ddd3399db49ece4`;
- downsampled PCD 100,514 points, SHA256
  `3f4e0617c3706f72807cd73cb5fb235f3271bcb262c7d21dcb92e50e476d1dec`.

PCD delivery:
`/home/ywj/slam_data/output/paper_pcd_comparison_20261212/fl2/tr54_vio_bounds_fix/`.

Port self-repeatability is not original equivalence, and trajectory differences
are not ATE/accuracy evidence. ASan/UBSan and final Task 8 consolidation remain
open.
