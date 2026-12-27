# FAST-LIVO2 离线 LIVO 建图与 VIO 重上色 - 需求规格

## Overview
- **Summary**: 为 FAST-LIVO2 增加面向 bag 的两阶段离线流程：第一遍完整 LIVO（LIO + VIO + 光度状态估计）建图并记录每个图像帧的 VIO 位姿、逆曝光和几何；第二遍复用这些结果重新投影、计算遮挡并给原始点云上色。
- **Purpose**: 保留 VIO 对轨迹/位姿和曝光状态的修正，同时把最终彩色生成从在线保存时序中拆出，便于使用完整地图和新的遮挡参数反复重上色。
- **Target Users**: 需要对已录制 bag 生成高质量、曝光一致的彩色点云，并希望避免重复 VIO 计算的研发人员。

## Goals
- 第一遍仍执行完整 LIVO，而不是纯 LIO；保存 VIO 优化后的相机/IMU/LiDAR 位姿和 `inv_expo_time`。
- 第二遍严格复用第一遍 VIO 结果，不重新估计轨迹或曝光，避免两次 VIO 结果不同。
- 第二遍可使用第一遍完整几何/视觉地图补全遮挡关系，再逐帧投影和采样。
- 明确实现真正的光度颜色补偿：利用记录的逆曝光状态统一图像亮度；不能只把 VIO 位姿重投影称为“光度补偿”。
- 在线默认路径不变；旧配置不设置新参数时保持现有 RGB 输出。

## Non-Goals
- 不增加回环、位姿图优化、全局 BA 或新的光度标定模型。
- 不把 VIO 特征点或图像 patch 当作彩色点云输出。
- 不用体素/离群点滤波删除原始几何；不改变第一遍 LIO/VIO 优化方程。
- 第一版不承诺从旧的、未保存 VIO 曝光/位姿的 PCD 中恢复补偿；必须由新版第一遍生成 map bundle。
- 不自动提交或推送，除非用户另行明确要求。

## Background & Context
- 2026-12-15 修复版完整 bag 已生成 6,966,372 个成功染色点，但在线保存受图像到达、VIO pending、分段结算和 `keep_uncolored_points=false` 影响，不等于完整观测几何。
- `handleVIO()` 在 `vio_manager->processFrame()` 后，`_state` 已包含视觉/光度更新，`vio_manager->new_frame_->T_f_w_` 是实际染色使用的相机位姿。
- 当前 `inv_expo_time` 用于 VIO patch 光度残差：`ref_inv_expo * ref_patch - cur_inv_expo * cur_patch`；它当前没有乘到输出 RGB 上。
- `fout_out/mat_out.txt` 虽记录部分状态，但不是按图像帧组织、也不含完整相机 SE3 与逐扫描点映射，不能直接作为可靠的重上色输入。
- 现有 `lidar_poses.txt` 只在 LIO/LO 分支写出，不能代表每次 VIO 更新后的位姿。
- bag 在 `1590192083.30 → 1590192083.40` 有约 354 秒记录时间空档；脚本必须等待或直接读 bag，不能误判为死锁。

## Functional Requirements
- **FR-1**: 新增离线阶段参数，例如 `offline.mode=online|livo_map|recolor|full`、`map_dir`、`color_pose_file`、`global_occlusion`、`photometric_compensation`；默认 `online`。
- **FR-2**: `livo_map` 使用现有完整 LIVO 同步、IMU 传播、LIO、VIO、曝光估计和 PCD 路径；额外写出可用于第二遍的 map bundle。
- **FR-3**: 每个实际处理的 VIO 图像记录至少包含：校正后图像时间、原始/实际图像时间、`new_frame_->T_f_w_` 对应的 `Rcw/Pcw`、VIO 后 IMU `Rwi/Pwi`、`inv_expo_time`、图像尺寸/格式、对应 LIO 分段标识和位姿来源。
- **FR-4**: 每个 LIO 分段/扫描保存或可重建其原始世界几何、强度、扫描时间和 LIO 位姿；VIO-only 更新不得重复复制同一批点。map bundle 需有版本、点数、扫描/帧计数、外参、相机内参、时间参数和配置哈希。
- **FR-5**: `recolor` 加载第一遍 bundle 和 bag 图像，按时间关联图像与 VIO 位姿/曝光；不再执行 LIO/VIO/IMU 状态更新。图像去畸变、时间偏移和相机模型必须与第一遍一致。
- **FR-6**: 第二遍默认使用 VIO 优化后的相机位姿，而非 LIO 位姿；若同一批扫描点对应多个 VIO 更新，必须按第一遍的分段/图像关联记录选择，不得简单用最近邻时间覆盖所有点。
- **FR-7**: 第二遍先建立当前帧深度，再按需合并第一遍近期/完整 LIO 几何作为遮挡先验；沿用现有 z-buffer、深度边缘、局部 Delaunay 表面和深度连续性过滤。全局地图投影需空间裁剪，不能每帧遍历全部数百万点。
- **FR-8**: 新增 `publish.photometric_compensation`（或离线命名空间下同义参数）。开启时根据记录的曝光状态对采样像素做归一化并映射到可显示 RGB；默认参考曝光/目标曝光的选择必须确定且可复现，例如全序列中位逆曝光，并记录该值。
- **FR-9**: 光度补偿公式必须与 VIO 使用的模型一致或明确标注为显示近似。若采用 `radiance ≈ inv_expo * pixel` 的逆关系，应防止除零、负曝光和过曝放大；提供 `none|normalize|gain` 中必要的模式、增益上下限和裁剪策略，不能宣称恢复饱和区域的真实颜色。
- **FR-10**: 默认仍遵循 `keep_uncolored_points`：当前 expcorr 配置为 false 时只保存成功染色点；若开启保留全部几何，则无颜色点 alpha=254，成功点 alpha=255。不得把“未染色”误计为“光度补偿后的黑色”。
- **FR-11**: 输出独立目录和最终 XYZRGB PCD、颜色统计、曝光表、位姿/帧关联表、manifest；结束时校验 PCD 长度和点数。重复上色不得覆盖第一遍 map 或旧结果。
- **FR-12**: 提供 `solution_d_fastlivo2/scripts/run_fl2_offline.sh full|livo_map|recolor`，支持 bag、配置、相机文件、输出目录和 map 目录；保留配置副本和运行状态。

## Non-Functional Requirements
- **NFR-1**: online 默认路径除新增记录的少量 I/O（仅 `livo_map/full` 开启）外，不改变同步、VIO、位姿、RGB 和保存顺序。
- **NFR-2**: 第二遍不需要重跑 VIO；处理速度主要由图像解码、投影和遮挡决定。图像按需读取，不把全部图像长期留在内存。
- **NFR-3**: map bundle 使用明确二进制头/版本/长度校验；所有路径和计数可审计，截断文件不能被当成完整输入。
- **NFR-4**: 长任务定期输出进度、图像/扫描时间、点数、染色/遮挡计数和当前曝光。
- **NFR-5**: 对缺失位姿、图像时间无法匹配、曝光无效、相机参数不一致、缓存版本错误给出明确错误或可统计的降级；不能静默错配。

## Constraints
- **Technical**: ROS 2 Humble、C++17、PCL、OpenCV、vikit；第一版继续通过现有 `ros2 bag play` 和 ROS 回调输入，不强制引入 `rosbag2_cpp` 直接读 bag。
- **Business**: 保留工作区其他未提交修改；只提交本功能相关文件（用户要求推送时才提交）。
- **Dependencies**: 完整验证使用 `/home/ywj/slam_data/livo_bag/20261210_165159`、`expcorr` 配置和 `/home/ywj/slam_data/livo_bag/config/livo_cam_bin2.yaml`。

## Assumptions
- 第一遍记录的是实际参与 `handleVIO` 且成功返回的图像；被 guard/timeout 丢弃的图像没有对应 VIO 位姿，第二遍不得伪造优化位姿。
- `inv_expo_time` 是无量纲逆曝光状态，不对应物理秒数；只能做序列内相对归一化，不能直接解释为真实快门时间。
- 光度补偿针对图像亮度/曝光差异，不声称修复响应曲线、暗角、白平衡或光照变化。
- 第一遍 LIO 世界点和 VIO 位姿可能不在完全相同的时刻；重上色必须保留第一遍点的分段时间和所选相机位姿。

## Acceptance Criteria

### AC-1: 第一遍产生完整可复用 LIVO bundle
- **Type**: `rule`
- **Given**: 目标 bag 和有效配置执行 `livo_map`
- **When**: 正常播放到尾部并完成排空/保存
- **Then**: 生成 LIVO 彩色/几何 PCD、逐帧 VIO 位姿与曝光表、逐扫描几何及 manifest
- **Pass Condition**: 每个成功 VIO 帧有且仅有一条记录，字段有限且四元数归一；扫描点数之和与几何缓存一致，PCD/manifest 计数一致
- **Evidence**: 独立读取脚本、日志、文件长度和计数摘要

### AC-2: 第二遍严格复用 VIO 位姿和曝光
- **Type**: `rule`
- **Given**: 同一 bundle 执行两次 `recolor`，第二次仅改变遮挡参数
- **When**: 对比帧关联、投影位姿和曝光增益
- **Then**: 两次使用相同 `Rcw/Pcw/inv_expo_time`，不发生 VIO 再优化或曝光漂移；仅遮挡/RGB 结果可不同
- **Pass Condition**: 位姿和曝光表逐字段一致，日志无 `processFrame/updateState`，两次输出坐标集合一致（在相同保留点策略下）
- **Evidence**: 第二遍诊断 JSON/日志、逐点比较和代码路径审查

### AC-3: 光度补偿真实作用于输出颜色
- **Type**: `rule`
- **Given**: 同一图像点在开启/关闭 `photometric_compensation` 时采样，且记录的相对曝光不为 1
- **When**: 使用固定位姿和同一像素坐标
- **Then**: 输出 RGB 按已定义增益/归一化公式变化；关闭时保持原始插值 RGB
- **Pass Condition**: 单元测试或逐点 dump 对代表性像素验证公式、裁剪和 alpha；增益为 1 时与关闭完全一致
- **Evidence**: 公式测试、前后像素样例和曝光/增益表

### AC-4: 重上色不丢几何、不错配分段
- **Type**: `rule`
- **Given**: 包含无图、超时、VIO-only 和相邻扫描分段的短序列及完整 bag
- **When**: 第二遍按记录重建输出
- **Then**: 每批点只结算一次，VIO-only 不重复保存，无匹配图像的点按保留策略处理
- **Pass Condition**: 输出唯一扫描/点 ID 数与 bundle 一致；保留全部点时逐点坐标/强度一致，`keep_uncolored_points=false` 时输出数等于成功染色数
- **Evidence**: 点 ID/扫描序号统计、日志计数和 PCD 校验

### AC-5: 遮挡与最终颜色质量不回退
- **Type**: `rubric`
- **Dimension**: 投影一致性、遮挡干净程度和曝光一致性
- **Scale**: 1-5
- **Anchors**: 1 = 明显位姿错配、成片误染或曝光异常；3 = 主体可用但存在明显远点误染/地面误杀/帧间亮度跳变；5 = 结构边缘对齐，机盖/背景无成片错色，地面和树冠自然，相邻帧曝光差得到合理抑制
- **Pass Threshold**: >= 4
- **Evidence**: 叠加投影图、最终全图/区域预览、核心 ROI 远点白染统计、相同场景补偿前后亮度对比

### AC-6: 在线默认路径回归
- **Type**: `rule`
- **Given**: `offline.mode=online` 且 `photometric_compensation=false`
- **When**: 编译并运行短窗口 bag 回放
- **Then**: 同步、VIO、投影、原始 RGB 和 PCD 行为与当前版本一致
- **Pass Condition**: 短回放正常保存；除新增默认关闭的记录分支外，diff 不改变在线公式
- **Evidence**: 编译、回放日志和差异审查

### AC-7: 长 bag 完成与故障可见
- **Type**: `rule`
- **Given**: 完整 bag，以及错误 map/截断缓存/缺失图像时间关联/不可写输出目录
- **When**: 正常运行和故障注入
- **Then**: 正常运行越过 354 秒记录空档并到达末帧；故障返回非零且不写“完成”标记，不覆盖旧结果
- **Pass Condition**: 末帧时间和最终保存日志存在；四类故障均有退出码与明确错误
- **Evidence**: `run.status`、app/play 日志、故障注入记录

## Open Questions
- [ ] 光度显示 normalization 的目标：建议默认使用全序列中位 `inv_expo`，输出 `clip(raw_rgb * ref_inv_expo / frame_inv_expo)`，并限制单通道增益范围；是否需要白平衡联动？默认不做。
- [ ] 第二遍是否必须输出“全部 LIO 原始点”，还是沿用当前只保存成功染色点？建议两种都支持，默认沿用配置文件中的 `keep_uncolored_points=false`，避免改变现有产物口径。
