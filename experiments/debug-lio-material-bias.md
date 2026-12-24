# Debug Session: lio-material-bias
- **Status**: [CLOSED-WITH-EVIDENCE]
- **progress_status**: evidence collected; no material-based algorithm fix justified yet.
- **Issue**: LIO-only visually better; test last-10-s removal, white-car weak features, black panels/window interference; optional Super-LIO cross-check.

## Evidence Gate
| Hypothesis | Conclusion | Evidence |
|------------|------------|----------|
| H1: last 10 s anomalously corrupts prior map | REJECTED for earlier trajectory; CONFIRMED that it adds new near-car observations | 170 s and 180 s poses differ <=0.1 mm at common times. Removing last 10 s cannot correct earlier poses. Car-cell median plane MAD 17.5 mm (170 s) vs 18.2 mm (180 s); some late-observed cells thicken several mm. |
| H2: white car has too few usable geometric features | REJECTED as a global explanation | ~2,000-3,000 effective car-region plane constraints per frame; car residual often 8-18 mm vs background 38-43 mm. Global normal eigenvalues show no collapse. Local directional degeneracy not fully excluded. |
| H3: black panels/windows create bad ranges and bias LIO | INCONCLUSIVE; low returns confirmed, bad geometry not confirmed | At 176 s manually projected ROIs: rear glass reflectivity median 1 (85% <=2), side window 7, white door 10. Rear-glass range p25/p50/p75 = 1.425/1.559/1.764 m, no broad far-range multipath signature. |
| H4: LIVO visual updates explain extra offset | NOT SUPPORTED as main cause by prior same-bag comparison, but user reports visual difference | LIO/LIVO position difference ~3.2 cm median and orientation ~0.32 deg; ground thickness similar. No new LIVO A/B in this turn. |
| H5: Super-LIO cross-check | COMPLETED FOR 0-170 s; no large independent divergence | Initial apparent stall was the original bag's 354 s receive-time gap, not algorithm failure. Using compacted bag, filter_rate=1, blind=0.1, voxel=0.25, positive lever arm and zero odom_robo: 1675 poses through 170 s. After rigid alignment to FAST-LIVO, position RMS 1.84 cm; 160-170 s median difference 3.3 cm, max 4.5 cm. |

## Deliverables
- `/mnt/dataset/slam_data/output/livo_20261210_165159_diag_region180/all_raw_points.pcd`: LIO 0-170 s, 21,109,722 points.
- `lidar_poses.txt`: 1694 poses.
- `app.log`: temporary `[DBG_REGION]` per-frame diagnostics.
- `/mnt/dataset/slam_data/livo_bag/20261210_165159_compact170`: compacted receive-time gaps, header/data unchanged, playback span 170 s.
- Material projections: `/tmp/livo_material_diag/material_roi_t176.jpg` (temporary).

## Cleanup
Temporary instrumentation removed; `voxel_map.cpp` clean relative to pre-session state. No business-logic change made for material filtering.
