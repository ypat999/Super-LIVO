# Debug Session: color-occlusion-calib
- **Status**: [CLOSED-WITH-NEXT-ACTION]
- **progress_status**: evidence collected for density/occlusion/extrinsic; NID calibration not completed.
- **Issue**: User sees 170 s cloud rougher than 180 s LIO and strong color bleed from floor/opposite wheel onto lower car skirts; asks if extrinsic wrong and whether natural-scene LiDAR-camera calibration should be tried.
- **PROJECT_ROOT**: /home/ywj/git/Super-LIVO
- **DEBUG_EVIDENCE_DIR**: /tmp/livo_color_diag
- **Log**: /tmp/livo_color_diag/*.log

## Hypotheses
| ID | Hypothesis | Observation |
|----|------------|-------------|
| H1 | Lower density after removing last 10 s makes floating points visually dominant | Same-region NN spacing, local neighbor counts, exact/common geometry |
| H2 | Color projection lacks occlusion/visibility checks; background seen through/around car paints skirt points | Per-pixel depth consistency and reprojected color source at skirt |
| H3 | Extrinsic miscalibration causes coherent image-to-cloud shift across multiple objects | Multi-frame edge alignment, optimized natural-scene extrinsic and held-out visual check |
| H4 | World points colored with mismatched VIO frame/time/pose | Per-scan direct projection vs world/VIO projection using same image and pose |
| H5 | Natural-scene NID calibration can improve extrinsic | Build status, dataset requirements, calibration result and validation |

## Evidence Gate
| ID | Conclusion | Evidence |
|----|------------|----------|
| H1 | PARTIALLY SUPPORTED: density/visual difference, not new geometry | Car-start region NN median 3.7 mm at 170 s vs 3.5 mm at 180 s; 5 cm neighbor median 620 vs 718; ground density essentially unchanged. Common-time poses differ <=0.1 mm and prior NN comparison shows pre-170 geometry nearly identical. |
| H2 | CONFIRMED MECHANISM; exact contribution to final saved colors pending per-observation instrumentation | `publish_frame_world()` checks only positive camera depth, image bounds and blind distance; no z-buffer/visibility. Cumulative diagnostic at 35/39/43 s found ~30-37% hidden projections and ~33-36% hidden lower-band points by a closer surface in a 3x3 neighborhood. Approximate transforms for cached scans mean percentages are qualitative. |
| H3 | NOT SUPPORTED AS LARGE GLOBAL ERROR; small residual error remains INCONCLUSIVE | Static accumulated projection aligns car body/wheels/roof visually; lidar depth-edge to Canny image-edge median 4.8 px (p75 12.4 px). This metric includes texture/background edges and is not a calibration error estimate. |
| H4 | INCONCLUSIVE, still plausible for cached multi-scan coloring | Multiple LIO segments are queued and projected with one current VIO camera pose; per-point observation time/pose is not retained. No direct per-scan vs batched color A/B completed. |
| H5 | NOT COMPLETED | GTSAM/Ceres present; Iridescence/GLM/GLFW unavailable locally. Source clone stalled in imgui submodule and was stopped. Tool requires PointCloud2 + CameraInfo or manual intrinsics; current bag has CustomMsg and no CameraInfo. Static 10-15 s multi-view data recommended. Output T_lidar_camera must be inverted and model converted/checked for FAST-LIVO. |

## Next minimal action
Instrument or offline-replay each saved world point with its source scan timestamp and candidate camera observation; build per-image depth buffer and reject hidden observations before color interpolation. Then compare per-scan own-pose coloring vs current batched coloring and small extrinsic perturbations. Do not delete geometry points.

## Cleanup
No production algorithm logic changed in this turn. Temporary scripts/data are under `/tmp/livo_color_diag`; persistent evidence images copied to the algorithm_fix output directory.
