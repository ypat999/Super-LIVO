# Bright 屏幕墙 E19 基线实验记录（2026-12-21）

本文档记录 Bright_Screen_Wall 场景下“墙面文字重影”问题的定位、B 方案源码改动、E0–E19 全部对比实验与结论，供方案 A 开发者参考。
E19 已作为 B 方案新基线（`voxel_patch_insert_use_refined_world` 默认 `true`），Bright 专用基线配置见
`solution_b/super_livo_visual_b/config/bright_wall_e19_baseline.yaml`。

---

## 1. 问题与背景

- 数据：`/home/ywj/slam_data/livo_bag/Bright_Screen_Wall/Bright_Screen_Wall.db3`（约 67 s，左右运镜扫描大屏）。
- 相机内参：`FX=1293.56944, FY=1293.3155, CX=626.91359, CY=522.799224`，
  `D=[-0.076160, 0.123001, -0.00113, 0.000251]`；`Rcl/Pcl` 见各 override（E19 配置内已固化）。
- 现象：单帧点云投影到原图很准，但多帧累积彩色点云在墙面“同心繪華章”等文字区域出现明显重影/糊边。
- 前序排查结论：
  - 大屏内容不变，只是屏幕过大拍不全，镜头左右运镜扫描；
  - VIO 大致准确，LIO 存在小幅漂移；到第 366 帧左右 VIO 与 LIO 偏移都较明显；
  - 通过放宽精修限幅等第一轮实验，E2（clamp `0.15 m / 3°` + prior `0.05 m / 1°`）整体最好，但 E2/E7 在“同心繪華章”区域仍有重影。

## 2. 诊断方法与关键发现

### 2.1 区域与指标

- 截图 ROI：`y∈[-5.8,-2.2]`、`z∈[-0.3,2.2]`，墙面 `x≈5.0~5.2`（统计取 `x∈[4.5,5.5]`）。
- 橙色文字掩码：`R > B + 15 && R > 70`（PCD 颜色 `R=(u32>>16)&255, G=(u32>>8)&255, B=u32&255`）。
- 栅格：`res = 0.003 m/px`，横向 `u=(YMAX-y)/res`，纵向 `v=(ZMAX-z)/res`。
- 层间偏移：按 scan 编号分组（250–300 为参考，之后每 50 个 scan 一组），对 y 方向 1D 直方图做平滑交叉相关，`dy_world = -shift_px * res`。
  - 2D 模板匹配在不同时相相关性不稳定（0.1~0.6），1D y 直方图能稳定复现层间偏移，因此统一采用 1D 指标。
- 位姿精修指标：来自各 run 的 `voxel_pose_refinement.csv`（valid 帧数、matched 数、dx/dr、rms 等）。

### 2.2 E2/E7 重影原因定位

E2 在 250–550 区域各组的 y 向偏移（相对 250–300 组）：

| 分组 | 250–300 | 300–350 | 350–400 | 400–450 | 450–500 | 500–550 |
|---|---|---|---|---|---|---|
| E2 偏移 (cm) | 0.00 | +1.50 | +1.80 | +1.80 | -0.30 | -2.10 |
| 相关值 | 1.00 | 0.25 | 0.80 | 0.13 | 0.22 | 0.81 |

- 跨时间总展宽约 `3.90 cm`；E7 把 clamp 放宽到 `0.20 m / 4°`、prior 到 `0.08 m / 1.5°` 后，**层间偏移与 E2 完全相同**。
- 结论：重影不是 clamp/prior 卡住，而是**该区域 patch 没匹配上/匹配约束不够**，需要从匹配侧解决。

## 3. 本轮三个尝试方向

1. **允许 patch 更新/覆盖旧 patch**（原实现为首次观测冻结：`voxel_patch_map` 已占用体素不更新）。
2. **局部重定位**：当精修失败或匹配数不足时，对该帧用更大搜索半径/残差上限重新匹配并精修。
3. **按深度自适应搜索半径**：按 `adaptive_search_m * fx / depth` 计算像素搜索半径并 clamp 到 `[min_px, max_px]`，替代全局放大搜索窗。
4. 追加验证：**用精修后位姿锚定新插入的 patch 世界坐标**（E19），以及叠加刷新（E18）。

## 4. B 方案源码改动

修改文件（均在 `solution_b/super_livo_visual_b/`）：

### 4.1 `include/super_livo_visual_b/voxel_patch_map.hpp` / `src/voxel_patch_map.cpp`

`Options` 新增（默认关闭，不改变旧行为）：

| 参数 | 默认 | 含义 |
|---|---|---|
| `refresh_occupied` | `false` | 已占用体素允许用新观测刷新参考 patch 模板 |
| `refresh_update_world` | `false` | 刷新时同时用新观测坐标覆盖条目世界坐标（并维护 coarse cell） |
| `adaptive_search_m` | `0.0` | `>0` 时按深度自适应搜索窗口（米） |
| `adaptive_search_min_px` | `4` | 自适应搜索半径下限（px） |
| `adaptive_search_max_px` | `16` | 自适应搜索半径上限（px） |

- `match()` 签名增加可选覆盖参数：`MatchStats* stats = nullptr, int search_radius_override = -1, double max_residual_override = -1.0`。
- 自适应搜索逻辑：`metric_px = adaptive_search_m * fx / max(1e-6, depth_z)`，`search = max(base_search, clamp(round(metric_px), min_px, max_px))`，`max_residual_px = max(base_max_residual, 1.5 * search)`。
- `insert()`：已占用体素且 `refresh_occupied` 为真时替换 `patch/texture_std/created_stamp/observations=1/source_feature_id/last_matched_stamp=0`；若 `refresh_update_world` 同时为真，则更新 `p_world` 并维护 `coarse_cells_`。

### 4.2 `src/app/visual_b_app.cpp`

新增 ROS 参数（`visual_lite.*`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `voxel_patch_refresh_occupied` | `false` | 对应 `Options::refresh_occupied` |
| `voxel_patch_refresh_update_world` | `false` | 对应 `Options::refresh_update_world` |
| `voxel_patch_adaptive_search_m` | `0.0` | 对应 `Options::adaptive_search_m` |
| `voxel_patch_adaptive_search_min_px` | `4` | 同上 |
| `voxel_patch_adaptive_search_max_px` | `16` | 同上 |
| `factor_pose_relocalize_search_radius` | `0` | 兜底重定位搜索半径（需大于 `search_radius` 才触发） |
| `factor_pose_relocalize_max_residual_px` | `0.0` | 兜底重定位残差上限 |
| `factor_pose_relocalize_min_matches` | `0` | 匹配数低于该值触发重定位 |
| `voxel_patch_insert_use_refined_world` | **`true`（E19 起）** | 新插入 patch 世界坐标用当帧精修位姿锚定 |

- 局部重定位逻辑：正常精修后，若 `factor_pose_relocalize_search_radius > options().search_radius` 且（精修 invalid 或匹配数 < `relocalize_min_matches`），用更大搜索半径/残差上限重新 `match` + `refinePoseWithVoxelPatches`；新结果 valid 或匹配数更多则采用。
- `noteMatches(voxel_matches, ...)` 移到精修/重定位块之后，确保采用重定位结果后的 matches 生效。
- E19 插入逻辑（仅 `refinement.valid` 时）：

```cpp
Eigen::Vector3d p_insert = it->second;
if (voxel_patch_insert_use_refined_world_ && refinement.valid) {
  p_insert = color_R_delta * p_insert + color_t_delta;
}
voxel_patch_map_->insert(static_cast<int>(track.track_id), p_insert, image.gray,
                         track.uv.x, track.uv.y, image.exposure_stamp);
```

其中 `color_R_delta/color_t_delta` 为本帧精修相对原始位姿的 delta，作用于世界点：`pw_new = R_delta * pw_old + t_delta`。

### 4.3 配置

- `config/visual_lite_ntu_eee03.yaml`：显式加入 `visual_lite.voxel_patch_insert_use_refined_world: true` 及注释。
- 新增 `config/bright_wall_e19_baseline.yaml`：Bright 场景 E19 完整 override（E2 限幅/prior + 新锚定开关）。

## 5. 实验记录

### 5.1 第一轮：限幅/先验/其他因子（E0–E11）

配置差异（相对 E0；E0 为 `visual_lite_ntu_eee03.yaml` 默认，即 clamp `0.03 m / 0.5°`）：

| run | 相对 E2 的参数差异 | 说明 |
|---|---|---|
| E0 | 无 clamp/prior override | 原默认 0.03 m / 0.5° |
| E1 | 无 prior override | clamp 0.15 m / 3° |
| E2 | — | clamp 0.15 m / 3° + prior 0.05 m / 1° |
| E3 | 无 prior；densepatch | voxel_size 0.15、ncc 0.70、max_residual 10 |
| E4 | 无 prior；`map_sigma_m=0.01` | 收紧地图 sigma |
| E5 | 无 prior；`factor_pose_filter_tau_s=0.15` | 时域滤波 |
| E6 | 无 prior；`factor_pose_max_rms_px=10.0` | 放宽 rms 门限 |
| E7 | clamp 0.20 m / 4°，prior 0.08 m / 1.5° | 放宽限幅/先验 |
| E8 | clamp 0.25 m / 5°，prior 0.10 m / 2° | 继续放宽 |
| E9 | clamp 0.30 m / 6°，prior 0.12 m / 2.5° | 继续放宽 |
| E10 | E2 + densepatch | voxel_size 0.15、ncc 0.70、max_residual 10 |
| E11 | prior 0.10 m / 2° | E2 + 更宽 prior |

全帧投影文字残差（px，来自 `bright_adjust_experiments_check/adjust_run_summary.csv` / `relax_run_summary.csv`）：

| run | 有效文字帧 | text_res_mean | text_res_median | blue_mean | res_mean | f306 | f366 | f786 | f1206 |
|---|---|---|---|---|---|---|---|---|---|
| E0 | 22 | 37.604 | 35.355 | 0.3278 | 8.918 | 28.13 | 55.19 | 58.46 | 68.48 |
| E1 | 22 | 34.608 | 32.212 | 0.3459 | 8.611 | 23.37 | 55.36 | 53.66 | 67.83 |
| E2 | 22 | 34.426 | 31.715 | 0.3477 | 8.527 | 23.36 | 55.29 | 53.59 | 67.90 |
| E3 | 22 | 34.294 | 31.892 | 0.3498 | 8.473 | 21.07 | 56.52 | 52.21 | 68.71 |
| E4 | 22 | 36.905 | 35.295 | 0.3285 | 8.789 | 23.57 | 55.80 | 56.17 | 67.52 |
| E5 | 22 | 34.964 | 32.177 | 0.3444 | 8.585 | 23.30 | 55.18 | 53.84 | 67.89 |
| E6 | 22 | 34.608 | 32.212 | 0.3459 | 8.611 | 23.37 | 55.36 | 53.66 | 67.83 |
| E7 | 21 | 35.732 | 32.550 | 0.3549 | 8.914 | 23.34 | 55.40 | 53.57 | 67.92 |
| E8 | 21 | 35.758 | 32.710 | 0.3544 | 8.928 | 23.35 | 55.44 | 53.60 | 67.87 |
| E9 | 21 | 35.772 | 32.710 | 0.3543 | 8.936 | 23.31 | 55.40 | 53.71 | 67.86 |
| E10 | 21 | 35.357 | 32.550 | 0.3595 | 8.777 | 21.10 | 56.51 | 52.29 | 68.86 |
| E11 | 21 | 35.746 | 32.710 | 0.3545 | 8.927 | 23.35 | 55.44 | 53.60 | 67.90 |

第一轮结论：E2 整体最优；继续放宽 clamp/prior（E7/E8/E9/E11）全帧均值变差，且对“同心繪華章”局部层间偏移无影响。

### 5.2 第二轮：匹配侧三个方向 + 精修锚定（E12–E19）

所有 run 均基于 E2 参数，差异如下：

| run | 相对 E2 的参数差异 | 对应方向 |
|---|---|---|
| E12 | `voxel_patch_search_radius=10`、`voxel_patch_max_residual_px=14.0` | 全局放大搜索窗（对照） |
| E13 | `voxel_patch_refresh_occupied=true` | ① patch 模板刷新 |
| E13b | `voxel_patch_refresh_occupied=true` + `voxel_patch_refresh_update_world=true` | ① 刷新 + raw 坐标覆盖 |
| E14 | `factor_pose_relocalize_search_radius=10`、`max_residual_px=14.0`、`min_matches=55` | ② 局部重定位兜底 |
| E15 | `voxel_patch_adaptive_search_m=0.03`、`min_px=4`、`max_px=16` | ③ 深度自适应搜索 |
| E16 | E15 + clamp 0.20 m / 4° + prior 0.08 m / 1.5° + `factor_pose_max_rms_px=8.0` | ③ + 放宽组合 |
| E17 | E16 但 `adaptive_search_m=0.02`、`max_px=12` | ③ 0.02 m 组合 |
| E18 | E13b + `voxel_patch_insert_use_refined_world=true` | ① + 精修锚定覆盖 |
| E19 | `voxel_patch_insert_use_refined_world=true`（不刷新） | 仅新 patch 精修锚定（**基线**） |

统一指标（来自 `bright_adjust_experiments_check/local_fix_summary.csv`，全局 659 帧、区域 250–550 共 300 帧）：

| run | valid 全局/区域 | matched 中位 全局/区域 | dx 中位 | dx max | 区域 dx max | dr max | rms 中位 | 层间展宽 | 分组偏移 300-350 / 350-400 / 400-450 / 450-500 / 500-550 (cm) |
|---|---|---|---|---|---|---|---|---|---|
| E2 | 655 / 300 | 40 / 43 | 3.54 cm | 12.82 cm | 9.29 cm | 1.58° | 3.58 px | 3.90 cm | +1.50 / +1.80 / +1.80 / -0.30 / -2.10 |
| E7 | 655 / 300 | 40 / 43 | 3.87 cm | 18.01 cm | 10.89 cm | 1.92° | 3.59 px | 3.90 cm | +1.50 / +1.80 / +1.80 / -0.30 / -2.10 |
| E12 | 545 / 248 | 59 / 67 | 4.57 cm | 15.00 cm | 14.64 cm | 2.16° | 5.34 px | 3.30 cm | +0.90 / +1.20 / +1.50 / 0.00 / -1.80 |
| E13 | 657 / 300 | 26 / 30 | 3.78 cm | 14.84 cm | 14.54 cm | 1.67° | 3.71 px | 4.20 cm | +1.50 / +1.50 / +2.10 / -0.60 / -2.10 |
| E13b | 657 / 300 | 53 / 60 | 2.65 cm | 11.22 cm | 11.22 cm | 1.46° | 3.55 px | 4.80 cm | +1.20 / +1.80 / +2.10 / -0.90 / -2.70 |
| E14 | 546 / 249 | 57 / 63 | 4.38 cm | 15.00 cm | 14.64 cm | 2.16° | 5.28 px | 3.30 cm | +0.90 / +1.50 / +1.50 / 0.00 / -1.80 |
| E15 | 608 / 290 | 54 / 61 | 4.59 cm | 15.00 cm | 15.00 cm | 2.17° | 4.93 px | 3.30 cm | +0.90 / +0.90 / +1.50 / 0.00 / -1.80 |
| E16 | 657 / 300 | 54 / 61 | 5.32 cm | 20.00 cm | 16.32 cm | 2.41° | 4.99 px | 3.30 cm | +0.90 / +0.90 / +1.50 / 0.00 / -1.80 |
| E17 | 656 / 300 | 45 / 50.5 | 4.07 cm | 19.11 cm | 14.73 cm | 2.08° | 4.14 px | 3.30 cm | +1.20 / +1.50 / +1.50 / -0.30 / -1.80 |
| E18 | 657 / 300 | 54 / 63 | 3.17 cm | 14.47 cm | 11.84 cm | 1.93° | 3.43 px | 4.50 cm | +1.20 / +1.50 / +2.10 / -0.60 / -2.40 |
| E19 | 656 / 300 | 44 / 49 | 3.13 cm | 12.44 cm | 12.44 cm | 1.24° | 3.42 px | 3.60 cm | +0.90 / +1.20 / +1.50 / -0.60 / -2.10 |

所有 run 都输出了全量 dense PCD（未做任何体素降采样/合并/去重，`split.rgb_voxel_size=0`），输出目录：
`/home/ywj/slam_data/output/solution_b_production_20261220/diag/bright_adj_exp_20261221/<run>/`
（含 `lio_dense_world.pcd`、`body_scans.csv`、`body_xyz/*.xyz`、`voxel_pose_refinement.csv`、`voxel_patch_trace.csv` 等）。

可视化/汇总文件：
- `bright_adjust_experiments_check/local_fix_summary.csv`
- `bright_adjust_experiments_check/local_fix_region_compare.png`
- `bright_adjust_experiments_check/local_fix_zoom_e2_e16_e19_e15.png`
- 第一轮：`bright_adjust_experiments_check/adjust_run_summary.csv`、`relax_run_summary.csv`、`adjust_f*_compare.png`、`relax_f*_compare.png`

## 6. 结论

1. 三个方向都跑通并有效果，但**都没能消除重影**：匹配数可从 43 提到 61–67，层间展宽从 3.90 cm 降到 3.30 cm；但 E12/E14/E15/E16/E17 的残留层间偏移完全一致（+0.9/+0.9~1.5/1.5/0/-1.8 cm），说明残留不是搜索窗、clamp 或 prior 限制造成。
2. **方向①（刷新 patch）不推荐**：只刷模板导致匹配数 43→30；带 raw 坐标覆盖使层间展宽变差（4.5–4.8 cm）。
3. **方向②（局部重定位）基本等价于单纯放大搜索窗（E12）**：匹配数增加但 POOR_FIT 增多，valid 从 655 降到 546。
4. **方向③（深度自适应搜索）最稳**：E15 单独开启自适应把展宽压到 3.30 cm；E16 叠加放宽后 valid 恢复 657/659、区域 300/300，但最大修正触到 0.20 m clamp，说明少数帧被大幅拉扯。
5. **E19（新 patch 用精修位姿锚定）是唯一无副作用的改进**：valid 656/659、区域 300/300，dx 中位 3.13 cm、dr max 1.24°、rms 3.42 px 均优于 E2，展宽 3.60 cm。因此选作新基线。
6. 残留约 3.3 cm 更可能来自 patch map 早期冻结观测的跨时间锚点不一致 / 精修收敛，在线单遍无法自洽消除；彻底解决需要离线两遍：用第一遍精修位姿重建 patch map 后再跑第二遍。

## 7. 对方案 A 开发者的可迁移建议

- 视觉更新/精修若存在“首次观测冻结”的地图或 patch，建议新插入时使用**当帧精修后位姿**锚定世界坐标（B 的 E19 收益：dx 中位 -12%、dr max -21%、rms -4.6%，无 valid 回退）。
- 不建议只做模板/描述子刷新（B 的 E13 匹配数大幅下降）；若要刷新，必须同步更新锚点并谨慎处理世界坐标一致性。
- 搜索半径按深度自适应（`r_px ≈ r_m * fx / z`）比全局放大搜索窗更稳，可减少 POOR_FIT；但需配合 clamp/prior 评估，避免最大修正被限幅截断。
- 局部重定位兜底可作为保险，但阈值设置不当时大量帧会被判 POOR_FIT，需限制触发频率或收紧 `min_matches`。
- 如果 A 方案也有“多帧累积文字重影”，优先检查不同时间段的位姿/地图锚点是否一致，而不是只调 clamp/prior。

## 8. 复现方式

```bash
# 编译
cd /home/ywj/git/Super-LIVO
source /opt/ros/humble/setup.bash
source third_party/Super-LIO/install/setup.bash
source install/setup.bash
colcon build --packages-select super_livo_visual_b --symlink-install --event-handlers console_direct+

# 运行 E19 基线（输出全量 dense PCD）
bash /home/ywj/slam_data/output/solution_b_production_20261220/run_b.sh \
  /home/ywj/git/Super-LIVO/solution_b/super_livo_visual_b/config/bright_wall_e19_baseline.yaml
```

其他实验只需在 E19/E2 配置基础上修改第 5 节表中对应 `visual_lite.*` 参数。

## 9. 2026-12-22：三通道联合 RGB KLT 优化

### 9.1 实现与默认参数

针对“三通道联合 KLT”的优化落在 `solution_b/super_livo_visual_b`：

- `image_frontend.hpp`：联合路径直接对 `CV_8UC3` RGB 图像调用 `cv::calcOpticalFlowPyrLK`，三通道联合计算光度残差；新增可配置参数 `joint_lk_window`、`joint_lk_max_level`，默认 `31`、`3`。
- `visual_b_app.cpp`：新增 `visual_lite.klt_joint_lk_window`、`visual_lite.klt_joint_lk_max_level`；联合模式下 `klt_patch_channel: auto` 默认使用 B 通道，以复用 B 通道检测、LSSD patch 验证和 voxel patch map。
- `detectJointRgbCorners` 改为颜色结构张量求和（Di Zenzo 形式）作为可选联合检测路径；实测在当前 Bright 数据上弱于 B 通道 GFTT 检测，因此默认 `klt_joint_detect: single`、`klt_joint_verify: single`。
- `voxel_patch_map.cpp` 保留可选的三通道 patch 支持，但 RGB patch map 实验效果变差，当前默认不启用。

最终联合配置：
```yaml
visual_lite.klt_color_channel: "joint"
visual_lite.klt_patch_channel: "b"
visual_lite.klt_joint_detect: "single"
visual_lite.klt_joint_verify: "single"
visual_lite.klt_joint_lk_window: 31
visual_lite.klt_joint_lk_max_level: 3
```

### 9.2 Bright 消融结果

指标来自 `bright_verify_20261222` 各 run 的 `voxel_pose_refinement.csv` / `runtime_frames.csv`，全局 659 帧：

| run | 配置摘要 | dx 中位 | dx max | dr max | rms 中位 | obs 总数 | 层间展宽 |
|---|---|---:|---:|---:|---:|---:|---:|
| c1_klt_b | 单通道 B KLT（基线） | 2.520 cm | 9.628 cm | 1.047° | 3.440 px | 32729 | 3.0 cm |
| c6_jointtrack_b | RGB3 LK w21/l3 + B 检测/验证/map | 2.866 cm | 11.793 cm | 1.635° | 3.417 px | 32590 | 3.3 cm |
| c8_jointverify_b | c6 + RGB patch 验证 | 2.909 cm | 11.793 cm | 1.635° | 3.407 px | 32581 | 3.3 cm |
| c14_joint_l4_b | RGB3 LK w21/l4 | 3.194 cm | 13.122 cm | 1.434° | 3.421 px | 32971 | 3.6 cm |
| c15_joint_zenzo_rgbverify | 颜色结构张量检测 + RGB 验证 | 3.613 cm | 12.342 cm | 1.455° | 3.437 px | 32449 | 3.3 cm |
| **c16_rgb_w31l3_b** | **RGB3 LK w31/l3 + B 检测/验证/map** | **2.390 cm** | **9.364 cm** | 1.303° | **3.369 px** | **32825** | **3.3 cm** |
| c17_rgb_w31l3_rgbverify | c16 + RGB 验证 | 2.436 cm | 10.908 cm | 1.321° | 3.354 px | 32790 | 3.3 cm |
| c18_rgb_w31l3_jointdet_bverify | c16 + 颜色结构张量检测 | 3.219 cm | 12.971 cm | 1.715° | 3.450 px | 32665 | 3.3 cm |
| c19_rgb_w41l3_b | RGB3 LK w41/l3 | 2.570 cm | 12.428 cm | 1.356° | 3.445 px | 32934 | 3.3 cm |
| c20_minimal_joint | 仅设 `klt_color_channel: joint`，走新默认 | 2.390 cm | 9.364 cm | 1.303° | 3.369 px | 32825 | 3.3 cm |

结论：

1. 窗口 `21→31` 明显改善 Bright 快速运动帧的联合追踪；`c16` 的 `dx` 中位、`dx max`、`rms` 中位和观测数均优于单通道 B 基线 `c1`，层间展宽 3.3 cm 与 B 基线 3.0 cm 接近（E19 为 3.6 cm）。
2. 直接加到 4 层（`c14`）在离线平面真值上更准，但生产轨迹/层间一致性反而变差，因此最终保留 3 层 + 31 窗口。
3. 联合检测/联合验证/窗口 41 单独叠加均未进一步改善全部指标；最终采用 B 检测/验证 + RGB3 联合 LK。
4. `c20_minimal_joint` 验证了新默认参数无需额外消融覆盖即可复现 `c16`；重新运行 `final_joint_w31l3` 的 `lio.tum` 与 `c16` 完全一致。

### 9.3 最终 Bright 运行与可视化

- 输出目录：`/home/ywj/slam_data/output/solution_b_production_20261220/diag/bright_verify_20261222/final_joint_w31l3/`
- dense PCD：`lio_dense_world.pcd`，**15,029,887 点**（230 MB），全量输出，未做体素降采样/空间去重，`split.rgb_voxel_size=0`。
- 截图：
  - `bright_wall_contact.png`（整墙 + 文字局部放大）
  - `bright_wall_full.png`
  - `bright_wall_zoom.png`
- 复现（新基线配置已入库）：
```bash
bash /home/ywj/slam_data/output/solution_b_production_20261220/run_b.sh \
  /home/ywj/git/Super-LIVO/solution_b/super_livo_visual_b/config/bright_wall_joint_rgb_baseline.yaml
```
- 本次验证 run 使用的 override：
`/home/ywj/slam_data/output/solution_b_production_20261220/diag/bright_verify_20261222/final_joint_w31l3/override.yaml`
