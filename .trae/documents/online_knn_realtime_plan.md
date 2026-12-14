# Bright 实时多视角颜色融合（第一阶段：因果 KNN）实现计划

## Repository Research

- `rank_t2_a70` 是离线纯颜色后处理：原始 PCD 为 8,676,922 点，依次经过 1 秒时间箱 multiview、每 0.5 秒选图的 KNN3、12 mm 体素内亮度秩迁移；XYZ、点数和点序不变。
- 在线 B 管线当前在 `colorizeFrame()` 中只选择与扫描时刻最接近的一张图，调用一次 `ColorizerPipeline::process()`，随后 `accumulateColoredMap()` 将本帧着色点追加到地图。
- `keep_best_quality=true` 只在单个点已有颜色时按质量覆盖；它不保存多视角颜色。已有 `VoxelColorMedian` 是体素时间中位数，Bright 此前测试会抹平文字，不能等同于本计划的逐点视角中位数。
- 离线 KNN 可使用完整轨迹和后续图像重新投影所有旧地图点；逐帧在线版本不能等价做到。本计划只在新扫描帧到达时，对当前点云使用当前及历史视角，旧点不被未来视角更新。
- `ColorizerPipeline` 已提供投影、遮挡、深度边缘、质量和 RGB 采样门控，应复用，不另写一套不同的可见性规则。其入口默认强制按点云时间同步一张图，历史图像需要显式允许“指定图像直接处理”，但点云时间戳仍必须保持 `t_cloud`，避免改变点位姿。
- 当前工作区存在其他并行任务对 `fl2_lio_node.cpp`、C exporter、paper FL2 的未提交修改；本计划不触碰、不提交这些文件。

## Files and Modules

- `pointcloud_colorizer/include/pointcloud_colorizer/colorizer_pipeline.hpp`
  - 为 `process()` 增加默认关闭的“使用传入的唯一图像、跳过时间同步”参数；现有调用语义不变。
- `pointcloud_colorizer/src/colorizer_pipeline.cpp`
  - 实现上述分支；点的 `point_stamps`、位姿插值、遮挡和采样逻辑保持不变。
- `solution_b_tight_coupled/super_livo_visual_b/include/super_livo_visual_b/pipeline/online_view_fusion.hpp`
  - 新增轻量逐点 Top-K 观测聚合器：按相机中心距离保留最近 K 个有效 RGB 观测，并执行中位数/当前色回退。
- `solution_b_tight_coupled/super_livo_visual_b/src/pipeline/visual_pipeline.cpp`
  - 加载参数；在 `colorizeFrame()` 中构造当前/历史候选视角，逐个复用 ColorizerPipeline，聚合后再执行现有计数、累积和发布。
- `solution_b_tight_coupled/super_livo_visual_b/include/super_livo_visual_b/pipeline/visual_pipeline.hpp`
  - 仅在需要时增加统计字段或辅助函数声明，不保存全段图像/全地图观测。
- `solution_b_tight_coupled/super_livo_visual_b/tests/test_online_view_fusion.cpp`
  - 覆盖 Top-K 距离选择、三视图中位数、不足最小视角回退和无效观测。
- `solution_b_tight_coupled/super_livo_visual_b/CMakeLists.txt`
  - 注册新测试；D exporter 直接编译 `visual_pipeline.cpp`，头文件由现有 include 路径获得，无需改 D 的源文件清单。
- `solution_d_fastlivo2/config/bright_visual_b.yaml`
  - 增加默认关闭的配置项及注释；不直接改变其他序列默认行为。
- `debug-bright-pcd-drift.md`、`.trae/specs/b-accuracy-cleanup/tasks.md`
  - 记录在线/离线语义差别、资源消耗、覆盖和完整 PCD 验证结果。

## Implementation Steps

1. 扩展 ColorizerPipeline 的可选直接图像入口，保持旧参数顺序和所有现有调用默认行为不变。
2. 实现并单测 `OnlineViewFusion`：
   - 每点最多保存 K 个有效观测及其相机中心距离；
   - K=3 时取三视图 RGB 中位数，2 个视角取两色均值，与离线 KNN3 规则一致；
   - 少于 `min_views=2` 时保留当前单帧结果，不用单个历史色覆盖；
   - 只接收通过现有 quality/遮挡/深度边缘检查的观测。
3. 在 B 颜色路径接入有界候选视角：
   - 默认 `color.online_knn_enable=false`；
   - 每 0.5 秒最多取一个历史时间箱，候选总视角数默认不超过 3，历史窗口先限定约 2 秒；
   - 当前配对图始终优先；历史图使用对应图像时刻的宿主位姿，当前图保留已有旋转/光度取色修正；
   - 用 `t_cloud` 的 LiDAR→世界变换计算逐点到相机中心距离，不改变点的几何；
   - 待着色队列积压或候选位姿不可用时跳过额外历史视角，回退当前单图路径，并记录跳过次数。
4. 增加可观测统计：候选视角数、额外投影次数、融合点数、当前色保留数、队列跳过数、各阶段耗时；日志节流，避免每帧刷屏。
5. 编译 B 测试和独立 D exporter 测试构建，不覆盖此前已知的 baseline ELF；运行新增测试及现有 B 回归。
6. 先用 Bright 0–20 秒短窗确认无图像/位姿队列 starvation，并输出明确标注“20 秒短窗”的 PCD；通过后执行完整 66.7 秒回放。
7. 完整验证：
   - 同一新二进制、同一 8 px/streak1/double δ3 配置下，依次完成 online OFF 与 ON 两次完整 Bright，避免并行 CPU 负载；
   - 记录 accepted、TUM 行数、最大 gap、颜色帧/丢弃/延后、额外耗时和 PCD 点数；
   - 重新加载两份完整 PCD，检查文件长度、XYZ 有限、RGB 非黑比例；
   - 使用既有固定相机和橙色文字脚本比较 OFF/ON，并与旧 gfix、离线 a70 仅作观感参照；
   - 若出现覆盖明显下降、gap 增大或重影加重，保留负结果并维持默认关闭。
8. 交付完整彩色 PCD、固定机位对比图、配置、轨迹口径和覆盖率；明确这是实时因果 KNN，不是全段 multiview/rank，也不是 ATE 或精度提升证据。

## Dependencies and Considerations

- 在线历史视角只能使用已到达的图像与位姿，不能读取 bag 后续帧或未来轨迹。
- 离线 KNN 的“最近相机中心”不是“最近来源时刻”，也不能证明动态屏幕内容一致；在线版本同样受此限制。
- 每个候选视角都会执行一次遮挡/边缘检测和投影，计算量近似随候选数增长，因此必须限制数量并监控队列。
- 候选图像在缓存中已经过去，但 `point_stamps` 必须仍是当前扫描的 `t_cloud`；只有图像同步检查被绕过，不能复用图像时刻去变换点云。
- `color.reference_pose_csv`、cam odom、旋转 override 的现有限定应继续生效；历史视角不应用当前帧的地图光度修正。
- 不包含 rank 亮度迁移、1 秒全段时间箱、未来视角回填、旧地图点逐帧重投影或 PCD 后处理自动触发。
- 不把离线 a70 的旧中间文件用于新 PCD：新旧 XYZ/点序不同。

## Validation

- 新增聚合器单元测试全部通过；现有 `anchor_mismatch/feature_geometry/visual_factor` 不出现回归。
- 现有 ColorizerPipeline 调用在未传新参数时保持原行为。
- 完整 ON/OFF 均有同次回放生成的完整 XYZRGB PCD、有效轨迹覆盖和可查看的 `pcd_views`。
- 比较不能只看 Sobel 梯度或点数；必须检查固定机位文字笔画、重影、错色、覆盖和帧间隔。
- 无真值、无同口径轨迹精度对照时，不报告 ATE 改善或超过 FL2。

## Risks

- **额外投影导致颜色队列积压或 LIO 间接受影响**：默认最多 3 个总视角，检测积压即跳过历史视角；必要时降低候选数或关闭。
- **短暂历史内视角几乎相同，中位数没有去除系统错位**：保留 0.5 秒时间箱间隔，依据实测调整窗口，不盲目增加相邻图像。
- **错误历史位姿或动态内容引入错色**：复用质量/遮挡门控，最少两视角，保留当前色回退和一键关闭。
- **被误解为完整复刻 t2_a70**：参数、日志和交付说明统一命名为 `online causal KNN median`；全局 multiview/rank 留待后续独立阶段。
- **并行工作区改动混入**：只暂存/构建本计划涉及文件，不回滚或提交其他活跃修改。
