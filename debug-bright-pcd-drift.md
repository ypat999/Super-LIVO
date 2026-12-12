# Debug Session: bright-pcd-drift
- **Status**: [OPEN]
- **progress_status**: analyzed
- **Issue**: Bright 完整 B 彩色 PCD 墙面文字不可见并有重影/漂移；Retail 表现良好。
- **Evidence Source**: existing run manifests, nodes.log, factor/reproj CSV, pre/post.tum, raw bag images, PCD payload and orthographic wall renders
- **Evidence Directory**: /tmp/trae-debug-bright-pcd-drift (external to workspace)

## Hypotheses & Verification
| ID | Hypothesis | Conclusion | Evidence |
|----|------------|------------|----------|
| H1 | LIO pose drift/jump causes geometric map drift | PARTIAL/INCONCLUSIVE | Full B before/after K fix max step 0.20→0.14m and no >0.3s gaps. LIO-only had 507 rows/62.5s, gaps to 1.8s; largest 1.41m displacement spanned a 1.0s gap (not proven jump). No GT to distinguish true motion/drift. |
| H2 | B uses Retail K on 1280x1024 Bright images | CONFIRMED + FIXED | Pre-fix B: 640x512 fx=0 log with fallback YAML 646.78; raw image 1280x1024. After explicit full-K profile: 1280x1024 fx=1293.569 cx=626.914. Full run residual median 29.74→11.59px; orange text-like pixels in wall ortho 31→1060; text/city graphic becomes visible. |
| H3 | img_time_offset wrong | REJECTED for 0 vs 0.1 | K-fixed 20s: offset=0.1 residual p50 9.04px; offset=0.0 p50 24.39px. B factor stamp = image header + offset; host looks up same-time pose. Raw header analysis needs scan-end semantics, not nearest image. |
| H4 | RGB channel/body association wrong | REJECTED for channel packing; residual color smearing OPEN | Source is rgb8 converted with cv_bridge bgr8; blue/orange colors are correct. Ortho before/after shows projection-dependent text recovery, not BGR swap. |
| H5 | Missing distortion or wrong extrinsics | REJECTED as current cause | B always rectifies via rectifyBgr() using cam_d before tracking/coloring; colorizer samples rectified image with same K. Rcl/Pcl group 1 matches Retail/Bright. |
| H6 | Extra color rotation refinement smears text | REJECTED as sole cause; interaction remains possible | 2026-12-12 全段单开旋转精修仍糊；`60px+streak2+旋转开` 两轮较集中，`60px+streak2+旋转关` 两轮中等改善，不能把变化只归因于旋转。详见文末 2026-12-13 实验。 |

## Changes
- config/bright_visual_b.yaml: native 1280x1024 K, scale=1.0.
- config/bright_camera_intrinsic.yaml: full-resolution OpenCV K.
- config/experiment_profiles.yaml: retail/bright explicit calibration profiles.
- fl2_experiment.py: exclude top-level default_sequence from runner args.

## Verification Conclusion
K mismatch was a confirmed root cause of invisible text and inflated visual residuals, but residual 11.6px median and visible ghosting show it is not the sole cause. Geometry drift and color ghosting must be handled separately; no accuracy claim without GT.

## Final Evidence Gate
- **Evidence Sources**: bright_full_pcd_v1, bright_full_pcd_kfix_v1, bright_kfix20_r2, bright_kfix_off0_20_r2, bright_full_lioonly_v2; wall ortho renders /tmp/wall_before.png, /tmp/wall_after.png
- **progress_status**: analyzed
- **Hypothesis Conclusions**: H1 INCONCLUSIVE, H2 CONFIRMED, H3 REJECTED, H4 REJECTED(channel), H5 REJECTED, H6 INCONCLUSIVE

## 2026-12-11 续查：同口径 A/B、分片与全段轨迹

### 新增证据

1. **源图与逐点时间正常**：原始 1280x1024 图像文字/城市线条清晰；Bright/Retail 的 Livox `offset_time` 均为 0–100 ms、单调且无 >1 ms 跳变。排除源图运动模糊和时间字段全零。
2. **LIVO 图像 cut 时间链自洽**：`sync_packages` 按 `img_capture_time` 重算 `curvature`；`UndistortPcl` 将点补偿到 `prop_end_time=meas.lio_time`，随后 `last_lio_update_time=prop_end_time`。桥接 `pose_time`、body cloud 和后验 `_state` 同刻，未发现“未来 0.1 s 位姿混用”。
3. **`super_delta` 不是 FL2 的必要修复**：Super-LIO DenseThread 确实额外执行 predicted→corrected 的刚体 delta；但 FL2 原生流程直接用未修正 `feats_undistort` 加后验位姿做世界变换。实验中该修正 P50/P90 旋转约 0.091°/0.202°、平移约 4.3/16.5 mm，墙面改善有限，未作为默认行为。
4. **同 FL2 输入下 A/B 彩色质量接近**：D 的 A exporter 可通过 `color.enable_output=true` 输出分片；同一 20 s、同一 FL2 `/frame` 下，A 合并 238 万点，B 约 244 万点，墙面正交图与边缘指标接近。不能再把 B 的取色实现视为唯一退化源。
5. **旧 A 全段比较口径不成立**：`bright_production_finalverify1_20261205_190447` 的 TUM/实际着色只到约 28.5 s（286 帧），不是完整 66 s；它使用 Super-LIO 原生前端且视觉不注入。旧 A 的 `map_dedup_voxel=0`、`photo_refine=false`，其优势不能归因于这两个开关。
6. **短窗口会漏掉长序列分叉**：0–20 s 的 B/evaluate-only 轨迹接近；全段真实注入 `bright_current_full_norot_r1` 总路径 36.79 m、终点 `[-0.359,10.508,0.163]`，而全段 evaluate-only `bright_current_full_eval_traj_r1` 为 22.4 m、终点近原点。首次 >5 cm 轨迹差在约 13.8 s，29 s 后 >1 m，50–60 s 出现米级以上分叉。
7. **单次视觉修正不是直接拉动**：全段 `applied_dr` P50/P90 约 5.5e-6/2.1e-5 rad，`applied_dp` P50/P90 约 43/135 µm；`dx_vel/dx_bg/dx_ba/dx_gravity` 全为 0，P0/P1 协方差几乎不变。更符合小幅扰动改变点面关联/迭代分支后的非线性分叉，而不是某一帧大因子或 IMU 状态被直接改飞。
8. **宽门限老锚点是重要触发条件**：默认 `reproj.max_pixel_error_anchored=60 px`，而新关联为 8 px；失配持久锚点在观察期仅降权，仍可参与。残差中位从 0–10 s 约 6 px 升到 30–50 s 约 19–23 px，与轨迹分叉同步。
9. **收紧门限有效阻止分叉**（同窗口、真实注入）：
   - `bright_current_full_gate12_r1`（anchored 12 px、streak 2）：路径 22.67 m，终点近原点；30–50 s 与 evaluate-only 的位置差 P50 约 14–16 cm、P90 约 17–19 cm。
   - `bright_current_full_gate8_r1`（anchored 8 px、streak 1）：路径 22.34 m，终点近原点；10–30 s 差 P90 约 4–4.4 cm，30–50 s 差 P50 约 6 cm、P90 约 7.3–7.5 cm。
10. **残余墙面模糊仍未根治**：8 px 全段 PCD 有改善，但文字仍有重影；全段 evaluate-only 彩色 `bright_current_full_eval_color_r1` 与 8 px 注入版清晰度接近。屏幕有效区域内橙色文字法向残差 P50/P90 约 4.8/12.4 mm，说明主要不是墙面增厚，而是切向配准/颜色观测不一致与 LiDAR 采样稀疏。
11. **颜色后处理不是根因**：1 cm 体素 median/first 离线合并只略微改变观感；A 的 1 cm 先到先得去重造成覆盖空洞，光度精修无稳定收益，自适应融合无明显提升。未移植为默认策略。

### 已落地的实验层修改

- `solution_d_fastlivo2/config/bright_visual_b.yaml`：
  - `reproj.max_pixel_error_anchored: 8.0`
  - `reproj.mismatch_streak: 1`
  - `color.rotation_refine_enable: false`（该修正可能被失配锚点带到 0.2–0.7°，短窗无稳定收益）
- `b_factor_exporter.cpp` 增加默认 `split.body_point_pose_mode=raw` 的诊断选项及 `body_pose_trace_csv`；`super_delta` 仅用于上述对照，默认不改变行为。
- 注意：B exporter 直接编译 B 的 pipeline/constraint 源码，不是链接 `install/super_livo_visual_b/libsuper_livo_visual_b.so`。因此排查运行版本时必须核对 exporter 构建时间/源码依赖，不能只看 B 的 `.so` 时间。

### 证据边界与下一步

- 没有真值，不能把“路径变短/终点回原点/残差下降”称为精度提高或超过 A/FL2；只能确认相对 evaluate-only 的轨迹分叉被抑制。
- 8 px 门限是 Bright 序列的保守实验值，尚未在 Retail 全段验证，不应直接推广为所有场景的全局默认。
- 剩余问题应继续查 FL2 基线的帧间切向姿态/曝光对应与逐点运动补偿，而非继续调整 PCD 中位色或体素去重。需要同帧跨帧图像重投影、逐点 offset_time 和高频传播位姿的直接证据。

## 2026-12-11 再查：原图跨帧重投影、RANSAC 分区域与逐点时间

### 口径修正（本轮重要）

- 跨帧脚本最初把 `post.sorted_dedup.tum` 当 LiDAR 原点；实际 recorder 的 `child_frame_id=imu`。已在诊断脚本中补 `T_wl=T_wi*T_il`，Bright/Retail 当前 `R_il=I`、`t_il=[0.04165,0.02326,-0.0284] m`。修正前后大残差只变化约 0.2–0.5 px，不改变结论。
- `cross_frame_metrics.csv` 的 `pair` 从“第一对可处理图像”开始计数；后续全 bag 脚本在首帧后从 -1 递增。不同脚本的编号不能直接混用，必须用 CSV 的绝对 `t` / `t_rel` 对齐。
- 原始 `cross_frame_flow` 的 ROI `y=65–445, x=610–1265` 主要覆盖橙色标题及上方蓝色区域，不包含下方稳定的城市建筑线框。屏幕内容/重复纹理会显著污染该区域的光流，不能把标题区大残差直接解释为轨迹误差。
- 墙面平面仍是旧拟合 `x=-0.0484*y-0.0061*z+4.9793`。因此绝对像素残差含平面误差，适合比较相邻帧和同一墙面区域，不等同于精确的 3D 地图重投影真值。

### 逐点时间：H1/CUT 假设 REJECTED（当前 FL2 LIVO 路径）

采集输出：

- `/home/ywj/slam_data/output/b_time_analysis_20261211/bright_timecapture32_r1/frames.csv`（145 个实际发布 frame）
- `points.csv`（约 2.66 万采样点，含每帧最小/最大 curvature 的额外点）
- `point_time_analysis.csv`、`run/post.tum`、`run/nodes.log`

直接读取 `PointCloud2` 的 `x/y/z/curvature`，并将 `post.tum` 的 host 与 frame 对齐后：

- `pose_time == image_cut_time`，145/145 帧 `cut_minus_pose=0`；frame 时间与 TUM 在 3 ms 内全部一致。
- `curvature` 字段存在，float32、offset=36；`rel=curvature/1000` 与 `prev_host + rel` 的绝对点时间口径吻合。
- 普通 100 ms host 区间：`rel_max≈99.2–100.8 ms`；Guard/长间隔帧可到 200–300 ms。最小相对时间约 0，未发现负值或超出当前 host 区间的扫描。
- 以 `prev_host` 为起点，采样点最晚到达当前 cut 的偏差中位约 -0.0019 ms、P99 约 0；`frac_after_cut=0`。15.5–15.9 s 的异常帧同样如此，没有 cut 后点混入或重复加 `(header-prev_host)` 的证据。
- `scan_beg_time/scan_end_time` 在这条 LIVO 桥接路径中为 0，不能直接使用；本轮由相邻 host 和 `sync_packages` 的 curvature 重算链恢复区间。

代码口径也再次确认：`UndistortPcl` 已把 `feats_undistort` 补偿到 `prop_end_time=last_lio_update_time`，所以 B 着色把整帧 `point_stamps` 设为 `t_cloud`、并用 `T_wl(t_cloud)` 是自洽的。`decodeBodyPoints` 丢弃原始 curvature 是事实，但不是当前“已去畸变 body 点”彩色路径的独立逐点时间错误；若以后改为未补偿原始点或逐点运动补偿，才必须保留并使用它。

### 跨帧重投影：全局固定曝光偏移与滚动快门不是主因

结果目录：

- `/home/ywj/slam_data/output/b_current_20261211/cross_frame_flow/`
- `/home/ywj/slam_data/output/b_current_20261211/cross_frame_flow_il/ransac/`
- `/home/ywj/slam_data/output/b_current_20261211/cross_frame_flow_il/regions/`
- `/home/ywj/slam_data/output/b_current_20261211/cross_frame_flow_il/pose_fit/`
- `/home/ywj/slam_data/output/b_current_20261211/cross_frame_flow_il/compare_trajs.csv`

关键结果：

1. 大多数稳定建筑区 host-to-host 帧的重投影中位约 1–5 px，39.1 s 可到约 1.2 px。三行 y 带的 x 残差没有一致的逐行递增，不支持滚动快门行时间为主因。
2. 标题区原先最差的 10.80 s、12.20 s，在下方建筑区分别只有约 0.3 px、0.9 px；12.10/12.30 s 标题区约 28.7/27.7 px，而建筑区约 3.7/2.4 px。故这些标题尖峰至少主要来自屏幕内容/纹理或其跟踪，不是全墙位姿突变。
3. RANSAC 单应保留了多数大残差的高内点率；但低纹理区域的“内点”只表示一致的图像运动，不能证明它是静态墙面。扩大到蓝色屏幕和建筑区后，才能区分标题动画与全墙几何运动。
4. 许多其余大残差的第二张图并不对应 LIO host：例如 20.6、21.0、26.5、27.9、29.5、30.9、59.1 s。此时在两个 host 之间插值，且实际存在 200–600 ms 的 host 间隔；这些图像通常不会以 `t_img` 成为某个彩色 frame。它们能说明图像序列与稀疏 host 不同步，但不能直接证明彩色 PCD 使用了错误位姿。
5. 对两端都有 host 的 32 个重点采样对，建筑区残差 P50/P90 约 3.1/7.8 px，但 15.5–15.8 s 出现显著例外。全局 `img_time_offset` 不能解释这种短时、单方向的平移异常；此前 0.1 s 优于 0 s 的结论仍成立。

### 15.6–15.8 s：强证据指向图像不一致的相对平移/y 增量，根因尚未定位

同一原图光流、同一墙面平面、固定第一帧位姿：

| 图像对起点 | evaluate-only 原残差 P50 | 只优化第二帧平移后的残差 P50 | 拟合所需世界 y 修正 |
|---|---:|---:|---:|
| 15.60 s | 25.5 px | 0.32 px | +7.63 cm |
| 15.70 s | 37.7 px | 0.18 px | +11.61 cm |
| 15.80 s | 15.4 px | 0.33 px | +4.74 cm |

- 只优化旋转不能消除这些残差（约 1.3–2.2 px 仅是最好情况，15.7 s 仍约 2.2 px，且需要额外约 1.5°）；平移或 6DoF 拟合可降到亚像素。
- 原始 IMU 积分与 TUM 在 10.7–12.3 s 的相对旋转基本一致；15.7 s 附近旋转也大体一致，不支持把该尖峰首先归因于 gyro 或相机外参旋转。
- TUM 在 15.70/15.80 s 的 y 增量约 -9.44/-13.97 cm（速度约 0.95/1.40 m/s），而图像拟合只支持约 -1.8/-2.4 cm 的帧间 y 增量。该处相机朝向使世界 y 平移在图像上形成显著位移。
- 独立的 8–24 s 逐点采集在 15.694/15.794/15.894 s 均有真实 frame，时间与 TUM 一致；点区间正常，因此不是 recorder 丢行或 curvature 异常。
- 跨运行同一时刻的 y 增量明显不同：`norot60` 约 -5.5/-5.7 cm，短窗 `capture32` 约 -5.1/-4.3 cm，而 `gate8` 约 -14.2/-17.6 cm；旋转变化相对小。用同一光流给各轨迹评分，15.70 s 的 P50：`capture32=2.8 px`、`norot60=6.5 px`、`eval_color=37.7 px`、`eval_traj=37.5 px`、`gate8=48.2 px`。这说明该平移分量对重放负载、视觉扰动或 LIO 数据关联高度敏感，不能当成稳定的真实运动。
- 这仍不是精度真值结论：不同运行的轨迹是不同状态估计，图像一致性只说明哪条轨迹更符合这两帧；墙面平面误差和滚动快门仍可能贡献少量偏差。

### 当前 H 状态与下一步

- **H1 轨迹/状态漂移或跳变**：INCONCLUSIVE BUT LOCAL ANOMALY CONFIRMED。存在局部、跨运行不稳定且与图像不一致的相对平移；固定第一帧位姿的拟合把主要差异放在第二帧 y 增量，但尚未排除首帧/时刻对应/平面模型的联合影响，也未证明它由视觉注入直接造成或它是全段 PCD 重影的唯一来源。
- **H2 K 错误**：早已修复，本轮使用全分辨率 K。
- **H3 固定曝光基准整体错误**：REJECTED 为全局主因；局部图像—host 相位差仍存在，但不能用一个固定 δt 解释全部尖峰。
- **H4 RGB/BGR**：维持 REJECTED。
- **H5 内外参/畸变整体错误**：不支持作为主因；小的固定外参/平面误差仍可能贡献 1–3 px。
- **H6 颜色旋转精修**：已关闭，不能解释本轮 evaluate-only 原图重投影中的平移异常。
- **H7 逐点 cut/offset_time 错误**：REJECTED（当前已去畸变 `feats_undistort` 路径）。
- **H8 屏幕动画/重复纹理污染诊断**：CONFIRMED，尤其 10.8–12.3 s 标题区；后续必须以建筑线框、屏幕外静态结构和实际地图点分区验证。

下一步若继续定位 FL2 原生 LIO，应优先在同一短窗内同步记录 `state_propagat`、LIO update 前后 `_state`、`feats_undistort` 对应点面残差/关联数、IMU 积分位姿和实际 host 图像，比较 15.6–15.9 s 的 y 增量是在传播阶段还是点云更新阶段产生。第一处代码改动仍应只是诊断字段/日志，不先改 LIO 或视觉业务逻辑。

## 2026-12-11 三查：FL2 LIO/VIO 新增导出盘点与 B 复用实验

### 实际可用的数据（以运行代码/消息为准）

1. **`/LIVO2/imu_propagate` + `/LIVO2/imu_propagate_meta`**
   - `nav_msgs/Odometry`，IMU 系 `T_wi`，高频、从最近 LIO 后验开环传播；meta 为 `{posterior_seq, latest_ekf_time, imu_time}`。
   - 默认 `uav.imu_rate_odom=false`，需显式开启。它不是 LIO 后验，也不包含点云修正；新后验到达时传播链会重置。
2. **`parity.trace_path` JSONL**
   - 已编译进当前 `fl2_lio_node`，默认空=关闭。
   - `imu` 阶段的 `state` 是传播/去畸变后的状态；`lio_after` 是点云更新后状态；另有 `vio_before/vio_after`、`sync/guard`。
   - 每阶段含 R(9)、p、v、bg/ba、gravity、inv_expo、19×19 cov、point/pv/voxel 计数和 hash。`parity.visual_trace_sequences` 还可打开 VIO 逐迭代 error、n_meas、点投影/误差和 z/H hash；该详细模式有明显序列化/遍历开销，只应对指定序列开启。
3. **`LioFrame.state.propagated_pose`、`covariance`、`bias_*`、`gravity_world`**
   - `propagated_pose` 是 `T_wl_prop`；`has_propagated_state` 有效。
   - `covariance` 为 19×19 行优先，顺序 `R,p,expo,v,bg,ba,g`；当前 B 没有消费这些字段做因子权重。
4. **`LioFrame.points[]`**
   - 每点含 `point_w/point_b`、世界法向、3×3 世界协方差、3×3 body 协方差、`plane_residual_var` 及有效位。
   - 不是额外的 VIO 图像观测；`VisualObservation.msg` 是 B/C→FL2 的因子载荷，不是 FL2 VIO 新发布的特征流。
5. **`/lio/fl2/image_state_odom`**
   - `image_state_hook` 在 VIO 调度的图像时刻发布；当前实现仍是该时刻的 `_state`，不是独立 VIO 光度修正后位姿。
6. **`/lio/fl2/visual_post_odom`（proxy VIO）**
   - 仅 `fl2_vio_node` 处理成功后发布，时间戳为 `image_time`，`child_frame_id=imu`。
   - 20 s Bright 运行可处理约 177 帧，典型更新 `dr≈0.002–0.026 rad`、`dp≈0.005–0.06 m`。它是 VIO 自己的修正状态，不应无条件当成 LIO 后验或高频传播的替代。
7. **`split.factor_debug_csv` / `reproj_probe_csv` / `split.vio_match_trace_path`**
   - 可用于逐因子 H/b/协方差、逐观测像素投影和图像—scan 配对诊断；不是新的可直接注入 B 的地图数据。

### 分阶段状态与点质量实测

- 对 `expdiag_bright8_18_r1` 的 87 个 LIO 更新帧，`imu→lio_after` 的位置修正通常仅数毫米；15.5–15.9 s 也约 −0.9/+0.6/−0.2/+0.2/+0.8 cm。该短窗的主要位移发生在 IMU 传播段，且没有复现全段某些重放中的 9–14 cm/帧 y 突跳。
- `/LIVO2/imu_propagate` 与 host 间传播在该窗口一致；因此“传播公式漏算/时间戳整体错位”没有得到支持。全段突跳仍需在复现时记录同样的 `imu/lio_after` 才能定位到传播初值、点云更新或迭代分支。
- 85 帧、约 8.5 万个导出点中，法向有效率约 100%；点世界协方差最大特征值 P50/P90/P99 约 `4.0436e-4/4.0935e-4/4.1457e-4`，个体区分度很小。frame 级协方差中位数可从 `4.58e-4` 到 `9.10e-4`，但主要反映状态/时段而非明显离群点。
- 因此本轮没有接入“按 cov/normal 直接筛点”：简单阈值只会任意删点。逐点协方差更适合后续进入 B 的 `reprojectionVariance`，但必须先导出“点协方差—对应图像残差”的配对证据，证明其有预测力。

### B 复用实验（20 s、Bright、同 gate8 配置）

新增默认空参数：

- `split.b_factor_pose_topic`：非空时用外部 odom 替代 `onFrame` 的 host `T_wl` 作为 **B 因子/定位位姿缓存**；host 的地图点、body 云、因子时间戳和几何来源不变。
- `split.b_factor_pose_is_lidar`：默认 false，即外部为 `T_wi`，用最新 `T_il` 转 `T_wl`。
- 未配置时完全保持原行为；report 新增 `factor_poses/factor_pose_fail` 计数。代码位于 `solution_d_fastlivo2/ws_src/visual_factor_adapters/src/b_factor_exporter.cpp`，独立工作区 `/home/ywj/slam_data/output/b_fl2_exports_20261211/ws_factor_pose` 编译通过，`test_visual_adapters`、`test_snapshot_retry` 通过。

结果（同窗口，单次重放，非精度排名）：

| 实验 | B 因子残差 P50/P90 | 彩色 1 cm 体素 RGB std（R/G/B） | 结论 |
|---|---:|---:|---|
| host 默认（evaluate-only 前 20 s） | 3.37 / 4.56 px | 1.7 / 1.6 / 5.5（旧 raw20） | 当前最稳 |
| host + gate8 真实注入基线 | 3.38 / 4.57 px | 未单独重测 | 与 evaluate-only 基本一致 |
| `image_state_odom` 仅取色 | 未替换因子 | 2.0 / 1.8 / 5.7 | 无颜色一致性收益 |
| `/LIVO2/imu_propagate` 仅取色 | 未替换因子 | 2.4 / 2.3 / 6.4 | 变差，不建议默认 |
| 高频传播进入 FL2 因子历史 | 约 3.0–3.3 / 4.3–4.6 px（不同运行） | 未测 | 出现大量 reordered；20 s 轨迹 P90 差增至约 0.24 m，无明确收益 |
| 高频传播直接作为 B 因子位姿 | **4.22 / 13.83 px** | 未开彩色 | 明确不建议直接替换 |
| VIO 位姿直接作为 B 因子位姿 | **4.72 / 12.03 px** | 未开彩色 | 明确不建议直接替换 |

- 高频传播进入 FL2 `image_pose_history` 时，20 s 记录到 161 次 `reordered`；这是传播样本与 host 近同时刻、跨后验重置造成的顺序/分支混合风险。若继续使用，应按 `posterior_seq/latest_ekf_time` 分区，而不是把所有样本放进同一有序历史。
- 同一批原图的跨帧评分在不同重放轨迹间互有胜负；统一 3D 射线后仍受墙面平面误差、首帧选择和整体轨迹漂移影响。没有一条候选在 15.5–15.9 s 全部优于 host。
- 新增位姿源可能改善覆盖率/补洞，但不能直接改善精度；本轮没有真值 ATE，也没有做多次重复或全段验证，不能宣称任何方案“提高绝对精度”。

### 追加：VIO 仅用于彩色取色出现可重复改善信号

在上述 VIO 直接替换 **B 因子位姿**被否决后，又单独测试了 `color_cam_pose_topic=/lio/fl2/visual_post_odom`（只改图像采样，`color.cam_pose_for_map=false`，地图几何仍用 LIO host）：

- 两次 20 s 真实注入运行均收到 164/178 条 VIO 位姿，彩色约 180 帧。
- 整体 1 cm 体素颜色 std：gate8 新基线 `2.0/1.8/5.9`；VIO 两次为 `1.4/1.2/5.0`、`1.4/1.2/4.9`（R/G/B）。
- 仅在两组共有体素上比较，VIO 两次相对 gate8 的未加权平均 std 下降约：
  - R：`-1.17/-1.11`；G：`-1.21/-1.16`；B：`-1.68/-1.71`。
  - 改善体素比例约 R 51%、G 54–55%、B 55–56%；中位数改善很小，主要降低高离散/重影尾部。
- 两次 VIO 运行轨迹彼此接近，但与 gate8 基线的 0–20 s 位置差 P50/P90 约 1.1–1.3/2.3–2.7 cm。因此改善可能同时来自 VIO 位姿和 LIO 状态差异，不能单独归因于取色源，更不能解释为 ATE 精度提高。
- 该选项目前仍是实验候选，未设为默认。
- **全段验证有同样的颜色方向，但覆盖率代价明显**：全段 gate8 基线与 VIO 取色的整体 std 为 `3.8/2.8/5.3` → `3.1/2.1/4.5`；54.4 万共有体素上平均 std 下降 `1.21/1.17/1.56`，中位数下降约 `0.36/0.29/0.58`，57–59% 体素改善。但 VIO 组只有 515 万彩色点，基线 868 万；B 彩色完成帧为 363 vs 626，无图/无位姿丢弃 45/90 vs 6/8，延后 145 vs 6。额外 VIO 负载、位姿空洞和等待抵消了颜色收益，因此**不建议全段默认开启**，只能作为离线/算力充足时的质量候选。
- **不建议 `color.cam_pose_for_map=true`**：20 s 风险对照中，VIO 同时驱动几何后整体 std 仅从 `1.4/1.2/5.0` 变为 `1.3/1.2/4.7`，但墙面 x 绝对偏差 P50/P90 从仅取色的 `3.2/7.5 cm` 增至 `3.4/8.0 cm`（基线 `3.1/7.4 cm`）。没有几何收益，且有分层风险。

### 推荐的数据使用优先级

1. **B 因子和地图几何继续使用 host**；传播/VIO 不直接替换因子位姿。VIO 仅作为彩色取色候选单独验证，默认不开启。
2. 若要继续利用传播，必须按后验世代管理，并做同时刻 host 后验替换；不能与旧后验传播分支混合。
3. 逐点 cov/normal 先做残差相关性标定，再决定是否进入 B 的测量方差；暂不做硬筛选。
4. VIO 的图像时刻修正可作为独立观测/对照，不应直接覆盖 LIO host 或与 LIO 后验无标记混合。
5. 真正可能帮助定位 15.6–15.9 s 突跳的下一步，是在复现全段问题时保存指定 seq 的 parity 详细 JSON，并增加 LIO 点面迭代的 `H/b/solution` 摘要；现有 `parity` 已能区分传播与更新，但还不能直接给出每个 LiDAR 点面约束的解算贡献。

### 本批彩色 PCD 对应清单（均已重新解析，POINTS 与 RGB 有效）

根目录：`/home/ywj/slam_data/output/b_fl2_exports_20261211/`

| 配置 | 窗口/口径 | 帧数/点数 | PCD |
|---|---|---:|---|
| gate8 host 基线 | 0–20 s，真实注入 | 168 帧 / 229 万 | `bright20_gate8_color_r1/run/super_livo_visual_b_colored.pcd` |
| VIO 仅取色 | 0–20 s，真实注入 | 180 帧 / 245 万 | `bright20_viocolor_actual_r1/run/super_livo_visual_b_colored.pcd` |
| VIO 取色+几何 | 0–20 s，真实注入 | 168 帧 / 229 万 | `bright20_viogeom_r1/run/super_livo_visual_b_colored.pcd` |
| 传播替换 B 因子位姿 | 0–20 s，evaluate-only | 97 帧 / 143 万 | `bright20_bfactor_prop_color_r1/run/super_livo_visual_b_colored.pcd` |
| VIO 替换 B 因子位姿 | 0–20 s，evaluate-only | 173 帧 / 236 万 | `bright20_bfactor_vio_color_r1/run/super_livo_visual_b_colored.pcd` |
| gate8 host 全段基线 | 全段，真实注入 | 626 帧 / 868 万 | `/home/ywj/slam_data/output/b_current_20261211/bright_current_full_gate8_r1/super_livo_visual_b_colored.pcd` |
| VIO 仅取色全段 | 全段，真实注入 | 363 帧 / 515 万 | `bright_full_viocolor_r1/run/super_livo_visual_b_colored.pcd` |
| FL2 传播因子历史全段 | 全段，真实注入 | 512 帧 / 737 万 | `bright_full_gate8_prophist_color_r1/run/super_livo_visual_b_colored.pcd` |

用户已要求：以后每批调整结束都必须给出对应彩色 PCD；短窗明确标注，精度汇报必须使用完整序列结果，不能用旧 PCD 或短窗点云冒充当批全段输出。

## 2026-12-12 墙面文字边缘/对比度自检与自主优化

输出根目录：`/home/ywj/slam_data/output/b_text_sharp_20261212/`。所有离线候选均保持输入 PCD 的坐标、点数和点序，仅改墙点 RGB；因此它们只能证明颜色采样/融合变化，不能证明轨迹或几何精度提高。

### 固定口径

- 墙平面 `x=A*y+B*z+C`，`A=-0.046537, B=-0.000197, C=4.973560`；固定墙图 5 mm/px，文字 ROI `y=-6.55..-0.10, z=0.88..2.08`；特写为 3 mm/px、`y=-2.65..-0.25, z=0.95..1.90`。不做锐化、白平衡或对比度增强。
- 原图评分使用 1280×1024 全分辨率 K/D、`T_il`、`Rcl/Pcl` 和 `post.sorted_dedup.tum`；`post` 是 `T_wi`，先转 `T_wl`。
- Sobel 梯度会把彩色噪点和重影计为“强边缘”，不能单独作为清晰度目标；同时查看原图投影文字 IoU、颜色误差、覆盖和局部放大图。

### 已测结果

1. 冻结灰度地图锚点（20 s 真实注入）无效且改变轨迹：固定边缘梯度 P50 `176.03→161.92`，共有体素颜色 std 增加，路径约 `5.47→5.91 m`。不启用。
2. 最终点云空间颜色中值作用有限：仅 0.491% 点在颜色距离 >45 时被替换，文字图几乎不变。不再扩大平滑核。
3. 全段 65 s 秒级时间箱中位（`multiview_full/multiview_t0_65_bin1s.pcd`，8,676,922 点，4,761,429 墙点）使全体 1 cm 体素 RGB std 均值 `18.09/9.08/13.45→2.80/1.25/1.92`，但固定墙图边缘梯度 P50 `127.76→54.13`、过渡宽度约 `10→25 mm`、强边缘比例明显下降。长时混合会侵蚀笔画，不作为“更清晰”版本。
4. 严格三最近相机视角版（每 0.5 s 一图，逐点最多 3 个有效距离最近视角）：
   - 20 s 匹配 base 轨迹版边缘梯度 P50 `176.03→185.54`，文字覆盖不变；橙色配对体素 std 约 `31.01/18.94/24.84→9.14/7.79/10.46`。
   - 全段版 `knn_full/knn3views_t0_65.pcd` 保留 8,676,922 点；墙图文字更连贯，但梯度 P50 `127.76→96.52`、过渡宽度约 `10→20 mm`，且有少量错误三角形/紫边。
   - 全段原始视角均值：RGB MAE `22.33→18.87`，文字 IoU `0.204→0.239`；7.0 s IoU `0.346→0.293` 变差，17.4 s `0.174→0.341` 改善，13.9 s `0.092→0.083` 仍差。不是逐视角稳定最优。
   - 相机中心距离不是点的真实来源时间；全段地图点来自不同扫描时刻，离线最近视角可能跨时刻取色。未在线化、未设默认。
5. 20 s 半秒时间箱多视版做了真正排除三帧的留出：排除 `6.75–7.25,13.65–14.15,17.15–17.65 s`。在未参与取色的三帧上：
   - 7.0 s：IoU `0.401→0.500`，RGB MAE `17.12→12.30`；
   - 17.4 s：IoU `0.462→0.694`，RGB MAE `13.42→11.06`；
   - 13.9 s：IoU `0.100→0.094`，仍失败；
   - 三帧均值 IoU `0.321→0.429`，RGB MAE `18.33→15.88`。
   - 该结果只适用于 20 s 固定几何候选，不能外推为全段精度收益。
6. 已有全段 VIO 仅取色：点数 `8,676,922→5,153,765`，边缘梯度 P50 `127.76→129.00`，收益小且覆盖/帧数代价大，不建议默认。
7. `color.depth_tolerance=0.02` 单变量 20 s 真实注入（`depth002_r2`）：参数确认生效，但文字有效像素 `95,821→91,883`、边缘梯度下降，共有体素 R/G std 增加；该次轨迹与基线明显不同。不建议设为默认。首次 `depth002_r1` 因漏传 `--pcd-max-points` 未保存 PCD，不得用于颜色结论。
8. 轨迹/时间诊断：
   - 基线 13.898 s 的 `y` 向步长约 +3.0 cm，随后 13.999/14.098/14.199 s 分别约 −2.2/−3.6/−3.4 cm；`pre` 与 `post` 几乎相同，未见 B 的 post 额外修正造成该跳变。
   - 固定 PCD 上，13.9 s 图像采样水平移动约 −40 px 可将原 PCD 文字 IoU 从约 `0.087` 提至 `0.441`，说明存在可由图像平面位移补偿的错位；这不是外参/轨迹真值。
   - 姿态查询总偏移 0/50/100/150 ms 对 13.9 s 基本无效；200 ms 时 IoU 约 `0.220`，但 7.0 s 降到 `0.074`、17.4 s 降到 `0.303`，禁止全局修改 `img_time_offset=0.2`。
   - 5 帧居中轨迹中值平滑使 7.0 s IoU `0.401→0.173`，13.9 s 无改善；禁止简单轨迹平滑。
   - 灰度 ECC 受有效区域和收敛影响，同一 13.898 s 在不同轨迹下给出约 4.7 cm 与 14.3 cm，不能直接自动应用。
   - 橙色文字掩码互相关在 13.698–14.199 s 给出约 −8/−8/−12/−9/−6/−3 个 1 cm 墙图像素的连贯水平位移，零位移 Dice 约 0.07–0.19、最佳约 0.45–0.58；但正常帧也有 1–2 cm 系统偏差，因此只能作为异常段旁证，不能全帧套用。
9. evaluate-only 对照 `evalonly20_r1` 仅 118,308 点且 `INCOMPLETE`（缺窗口结束轨迹），同时有其他任务的 colcon 编译负载，不能用于排除重放非确定性或归因 B/LIO。

### 结论边界

- 可保留的全段交付是原始终点云、局部三视角候选和全段时间中位候选；后两者只改颜色，均未证明绝对精度提高。
- 20 s 留出多视在正常视角有稳定改善信号，但 13.9 s 异常未修复；不能宣称“投影误差已解决”。
- 无真值、无多次重复、无完整同口径精度对照，不得报告 ATE 改善或超过任何方法。下一步若继续，应在复现 13.7–14.3 s 时保存 parity 的传播/`lio_after` 分阶段状态与点面迭代摘要，并完成无因子、无并发编译的重复对照；不要继续扩大颜色滤波器搜索。
- 追加：`multiview20_anomaly_shift` 仅对 13.60–14.30 s 的合格帧应用文字互相关位移，但每个 0.5 s 时间箱首张图已填充绝大多数点；相对未校正多视版，全体 RGB std 变化小于 `5e-5`，文字指标完全不变。该候选**没有完成异常修复**，不得作为成果。20 s 的 186 个 append-only 彩色分片可恢复点序分段，但缺少完整的分片—来源时间表；全段未保存分片。下一步若做来源时刻附近的多视融合，必须先让 `ColorSegment`/分片携带来源 `t_cloud`，不能用文件编号或最终 xyz 猜时间。

## 2026-12-12 追加：knn3 与 multiview 的高光/结构结合

用户反馈：knn3 在局部仍有重影，但其他位置明显改善；multiview 无明显重影，却过平、缺少高光阴影。全段输入均为 8,676,922 点，以下方法保持 xyz、点数和点序完全一致。

### 已否决的中间方案

- 直接迁移 knn3 高频/色度、NCC 门控、蓝底细节回加：会把错位亮线和彩色边缘重新带入主文字区。
- `obs_chroma` 逐点选原始观测：高光增多，但橙色体素 RGB std 从 M 的约 `6.42/4.05/5.16` 升至 `15.79/15.78/17.78`，原始三视角平均 IoU `0.238`，低于 M 的 `0.264`。
- `obs_chroma_luma8`：更稳，std 约 `10.50/6.23/11.03`，但只恢复 22 个白色高光像素；平均 IoU `0.251`，仍低于 M。
- 8 mm 体素共视选择：同一体素共用视角，但墙图仍有明显颗粒/碎边，未作为最终方案。
- Farneback 光流在当前低纹理墙图上位移接近零，未产生有效对齐；没有修改任何轨迹或几何。
- `fusion_rank_owned` 旧版排序实现错误：目标和源序列只按 voxel/原始顺序排列，没有按 M/K 亮度排序。该目录及其指标全部作废，不能用于结论。

### 有效候选：体素内秩重照明（修正版）

脚本：`/tmp/bright_rank_relight.py`，输出：`fusion_rank_fixed/`。

- 在主文字 ROI（`y=-6.55..-0.10, z=.88..2.08`）内，以 12 mm 体素分组；目标点按 **M 亮度顺序**排列，源值取 **K 亮度顺序**。
- 只对 M 橙色响应 `om>2` 的文字归属点加回 `alpha*(K_rank_luma-M_luma)`，保持 M 的 RGB 通道比例；蓝底和抗锯齿外缘不重照明。ROI 外保留 knn3 颜色，以免丢失其他区域的改善。
- 小体素（<4 点）不做秩迁移；坐标不变，不是轨迹/几何修复。

结果：

| 方案 | 文字亮度 std | 文字亮度 P99 | 三视角 RGB MAE 均值 | 三视角文字 IoU | 蓝底新增橙色像素 |
|---|---:|---:|---:|---:|---:|
| M | 15.28 | 145.0 | 17.193 | 0.264115 | 0 |
| rank45 | 18.29 | 149.1 | 17.320 | 0.264115 | 0 |
| rank70 | 22.75 | 164.2 | 17.533 | 0.264115 | 0 |

- 两档的橙色 score MAE 与文字 IoU 基本逐字相同，说明没有改变 M 的文字覆盖/位置；7.0 s RGB MAE 略升，17.4 s 略降，13.9 s 仍为约 `0.086` IoU，未修复。
- 推荐 `rank_t2_a45.pcd` 为保守混合；`rank_t2_a70.pcd` 的明暗更强，但体素离散度也更高。两者均已通过 PCD 结构/RGB 抽样校验，并与 M/K 的全部 xyz 逐点相等。
- 放大图仍有少量横向细线，因此不能声称所有局部重影已消除。该方法只改善颜色层次；若要根除截图位置重影，仍需处理对应来源时刻的几何/位姿一致性。

## 2026-12-12 追加：Retail_Street 验证 rank70

用户认为 Bright `rank_t2_a70` 最好，要求在 retail 包验证。

- 基线：`/home/ywj/slam_data/output/b_lio_quality_20261211/retail_full_pcd_v1/super_livo_visual_b_colored.pcd`，13,574,415 点、217.2 MB；同次 `post.sorted_dedup.tum` 共 1021 行、约 135 s，`validity.json=VALID`。
- 该次旧日志启动时打印 `fx=0`，因此未把在线颜色当作可信 K；只复用其几何和轨迹，用官方半分辨率标定 `fx=646.78472, fy=646.65775, cx=313.456795, cy=261.399612`、相同 D/Rcl/Pcl/Til 离线重投影。10/60/120 s 原图叠点检查未见明显整体错位。
- `retail_nearest_views.py` 每 0.5 s 一图、逐点保留最多 3 个最近相机中心视角，270 帧全部投影，13,567,562 点获得至少 2 视角，输出 `retail_rank70_20261212/knn_full/retail_knn3.pcd`。
- 本轮 **M 是上述 Retail 原始终点云，不是 Bright 的秒级 multiview**。`bright_rank_relight.py --full-scene` 不使用 Bright 墙平面、橙色文字 ROI 或 om 门限；全部 13,574,415 点参与 12 mm 体素内 M/K 亮度秩迁移，alpha=.70，保持 M 通道比例。
- 未截尾版 `retail_rank_a70.pcd` 的亮度差 P1/P99 约 −37/+48、极端超过 ±200，因此另做 `retail_rank_clip48_a70.pcd`，将 signed luma residual 限制在 ±48。

原始相机视角、同轨迹、每 4 点抽样的 RGB MAE：

| t(s) | 原 Retail | KNN3 | rank70 | rank70 clip48 |
|---:|---:|---:|---:|---:|
| 10 | 10.701 | 11.858 | 10.289 | **10.132** |
| 60 | **22.328** | 23.822 | 22.838 | 22.462 |
| 120 | **17.061** | 19.816 | 17.417 | 17.340 |
| 均值 | **16.697** | 18.498 | 16.848 | 16.645 |

- 首选 `retail_rank70_20261212/rank_full/retail_rank_clip48_a70.pcd`；未截尾版仅作强明暗对照。两者与基线全部 xyz 逐点相同，PCD 结构/RGB 抽样通过；clip48 相对原基线 4,444,122 点 RGB 改变。
- 结论：rank 融合显著优于直接 KNN；clip48 在 10 s 有改善，60/120 s 与原基线接近或略差，三视角均值基本持平。只能说明颜色/明暗候选可行，不能宣称投影精度或 ATE 提升。Retail 全景无灾难性色块，但街景多表面和大体素仍可能混入不同材质，不能把 Bright 的文字门限结论直接外推。

## 2026-12-12 追加：B 宿主 Huber 口径与完整序列验证

本轮沿精度主线发现旧默认 `b_recompute_huber=false / b_reuse_source_huber=false` 会把 B 端 Huber(1 px) 与宿主当前残差 Huber(3 px) 串联。35 s evaluate-only 中，单次当前 Huber 将配对因子的 SSE 降幅由约 0.62% 提高到 2.09%，但这只是残差机制证据。

随后完成 Bright 65.7 s 与 Retail 135 s 全段 current 实验，每序列两次 ON，并补 OFF；所有用于结论的 PCD 均为同次完整回放：

- Bright ON r1/r2：8,687,336 / 8,962,170 点；SE(3) 形状差 ON−OFF mean 44.2–73.6 mm，ON repeat 28.4 mm，不能支持精度改善。
- Retail ON r1/r2：14,424,582 / 18,003,429 点；ON−OFF 形状差 mean 8.7–17.1 mm，OFF repeat 10.5 mm，同量级。官方 FL2 仅作相对参考时，平移 RMSE 为 OFF 42.5/44.5 mm、ON 33.0/36.5 mm；不是真值 ATE。
- 因此 current 未设为默认，旧 double 恢复；可通过 `--b-huber-mode current` 复现。runner 新增输入雷达帧/TUM 覆盖审计，并修复诊断工作区 overlay 可能选到旧节点的问题。
- 指标：`/home/ywj/slam_data/output/b_accuracy_focus_20261211/huber_full_bright_20261212.json`、`huber_full_retail_20261212.json`、`huber_retail_official_relative_20261212.json`、`huber_pcd_validation_20261212.json`。
- 预览：各 run 下 `pcd_views/three_views.jpg` 与 `pcd_views/top_xy.png`。误并行/中止轮次已写 `INVALIDATED.txt`，不参与结论。

## 2026-12-12 追加：持久地图锚点的多视精化筛查

对 Bright/Retail 旧全段逐观测 CSV 做了当前帧留出审计，分别评估 1520/4343 个轨迹。满足“旧误差>12 px、历史拟合和当前留出<5 px”的候选有 127/205 个，但它们的首次导出观测全部是 source=2/3 且误差<5 px，大残差是后来出现，不能直接归为初始坏点。加入最早观测后，只有 56/127、151/205 个候选通过长窗口一致性。

据此实现默认关闭的 `reproj.refine_map_anchors`（source=6）：只精化一次，严格使用当前帧之前的保留历史，当前帧只做留出，不重置锚点建立时间。合成测试通过。全段 evaluate-only 中 Bright/Retail 分别成功 77/306 个锚点，dx 最大 0.28/0.41 mm；但总体 SSE 降幅没有明确改善，因子参与集合明显增加，不能宣称精度收益。指标位于 `anchor_geometry_20261212/`。

一轮完整 Retail 真实 ON 已完成：1253 accepted、1349 TUM、max gap 0.20 s，dx 最大 0.377 mm；同轮彩色 PCD 17,917,308 点，XYZ 有限、RGB 非黑 100%。官方 FL2 仅作相对参考时平移 RMSE=37.21 mm，未优于此前 current ON 的 32.97/36.45 mm；anchor6−OFF 形状差均值 8.39/13.73 mm，与 OFF 重复差约 10.52 mm 同量级。因此 go/no-go 未通过，不做第二次 ON，`refine_map_anchors` 保持默认关闭。PCD：`runs/retail_d_on_anchor6_r1/super_livo_visual_b_colored.pcd`，预览：`runs/retail_d_on_anchor6_r1/pcd_views/three_views.jpg`。

## 2026-12-13 追加：Bright r1/r2 相对旧 gfix 的模糊回退排查

用户指出 `bright_d_on_huber_current_r1/r2` 的文字比旧 `bright_d_b_gfix_r1/r2_c12_diag` 明显更糊。固定虚拟相机取自旧 gfix_r1 末端前 5 s，所有轮次使用同一 1280×1024 内参、12 m crop、墙面橙色 ROI 和渲染代码；不改 PCD 的 XYZ/RGB。比较目录：

`/home/ywj/slam_data/output/b_accuracy_focus_20261211/bright_blur_investigation_20261212/`

### 已核实的口径

- 新旧 B exporter ELF 均为 `31f7276c0ecbc8bf…`；该 ELF 构建于 2026-12-11 03:13，早于 12 月 12 日 anchor6/新管线源码，因此这几轮没有运行 anchor6 新代码。
- 旧 gfix_r1/r2 的启动清单均为 double、`b_huber_delta_px=3.0`。把逐帧 B 端残差中位数与宿主 `huber_median` 配对，高残差帧的 `huber_median × r_med_B` 中位约 3.0–3.2，证明旧轮次宿主实际也是 δ3，不是 δ1。
- 旧 CSV 中持久锚点误差大量分布在 12–60 px、最大约 60 px，故旧硬门限是 60 px，不能把目录 `c12` 解释成 12 px 硬门限。
- 当前 Bright YAML 为 `max_pixel_error_anchored=8`、`mismatch_streak=1`、`rotation_refine_enable=false`；文件修改于 2026-12-11 16:43:32，旧 gfix_r2 的 PCD/nodes 在 16:43:27–28 已写完，因此旧两轮很可能在修改前加载，但未找到当时 YAML 副本，不能把旧 `streak=2` 当作已直接证明的历史值。下面的旧组合是**根据旧残差行为提出并经完整回放验证的候选**，不是历史配置逐字节复原。

### 完整序列实验（均为 0 起点、整包 66.7 s、1.0×、CPUS 2-13、double/δ3）

| run | 关键覆盖 | PCD 点数 | max gap | max step | 固定机位文字观感 |
|---|---:|---:|---:|---:|---|
| `bright_d_on_huber_verify_double_r2` | 611 accepted / 652 TUM | 8,919,539 | 0.201 s | 0.120 m | 糊、横向重影明显 |
| `bright_d_on_huber_rotrefine_r1`：仅旋转开 | 623 / 659 | 9,000,191 | 0.201 s | 0.113 m | 仍糊，单独开启不足 |
| `bright_d_on_huber_delta1_r1`：δ1、其余当前 | 527 / 626 | 8,268,332 | 0.600 s | 0.262 m | 未恢复，且覆盖/时序较差；不是旧基线复现 |
| `bright_d_on_huber_oldparams_r1`：60 px、streak2、旋转开 | 621 / 656 | 8,880,138 | 0.200 s | 0.101 m | 接近旧 r1，笔画较集中 |
| `bright_d_on_huber_oldparams_r2`：同上重复 | 513 / 633 | 8,502,913 | 0.501 s | 0.358 m（dt=0.40 s） | 接近旧 r2；有数据缺口，不能忽略 |
| `bright_d_on_huber_gate60s1_r1`：60 px、streak1、旋转关 | 600 / 646 | 8,765,790 | 0.200 s | 0.145 m | 仍明显糊，仅放宽硬门限不足 |
| `bright_d_on_huber_gate60s2rot0_r1`：60 px、streak2、旋转关 | 575 / 644 | 8,598,524 | 0.300 s | 0.108 m | 中等改善，仍有重影 |
| `bright_d_on_huber_gate60s2rot0_r2`：同上重复 | 550 / 645 | 8,480,375 | 0.201 s | 0.119 m | 中等改善，方向可重复 |
| `bright_d_on_huber_gate8s2rot0_r1`：8 px、streak2、旋转关 | 602 / 657 | 8,787,643 | 0.200 s | 0.111 m | 仍糊；只把 streak 1→2 不足 |

- 上述 8 份新 PCD 均重新全量读取：XYZ 全部有限、非黑 RGB 点比例 100%，载荷长度与 manifest 一致。见 `pcd_validation.json`。
- 橙色点的墙面法向 90% 宽度在所有轮次仍约 2.30–2.38 cm、深度 std 约 0.98–1.09 cm；变化主要是固定视角中的切向文字重合，不是墙面整体增厚。
- 共同时间 SE(3) 对齐形状差（非 ATE）：旧组合 r1/r2 之间 mean≈9.7 mm；它们与当前 double r2 约 70.1/73.3 mm；`60px+streak1` 与当前 double 仅约 14.2 mm。说明清晰度差异与轨迹/因子分支差异同向，但不能据此判断哪条轨迹更接近真值。
- 组合 r2 的 0.358 m 单步发生在 0.40 s 间隔内，不能直接称为 0.358 m 的瞬时跳变；但 0.50 s 覆盖缺口和较低 accepted 数必须保留为代价。

### 当前结论与处置

1. **Huber current/double 不是文字退步的充分解释**；double 新对照仍糊，δ1 也没有恢复。
2. **只开旋转精修、只把硬门限改为 60 px、或只把 8 px 下的 streak 改为 2，都不足以恢复**。已验证较好的候选是整套 `60 px + streak2 + 旋转开`；`60 px + streak2 + 旋转关` 两轮有中等改善。参数与回放时序/非线性轨迹分支存在交互，不能宣称已定位唯一代码根因。
3. 当前 `bright_visual_b.yaml` 的 8 px/streak1 是此前用于抑制长序列米级分叉的实验防护，**本轮没有直接改回 60 px，也没有把旧组合设为默认**。若只追求 Bright 展示效果，可用 `old_gfix_params.yaml` 复现实验候选；若用于精度主线，必须另做完整轨迹稳定性和覆盖对照，不能把文字更清楚写成 ATE 改善。
4. 对照图：`oldparams_repeat_compare/fixed_end_contact.jpg`、`oldparams_repeat_compare/orange_text_contact.png`、`final_parameter_compare/`、`gate8s2_compare/`；完整 PCD 在各 run 目录，`pcd_views/three_views.jpg` 已生成。轨迹差详见 `trajectory_differences.json`，固定视角指标见各比较目录 `metrics.json`。
