# 彩色图像高频位姿恢复与多帧特征绑定计划

## 目标与边界

不修改 Super-LIO/ESKF 的定位轨迹，不做回环检测、位姿图或全局 BA；只在彩色投影链路增加一个**独立、可关闭、带置信度门控的相机位姿修正层**。目标是恢复被 LIO 帧间平滑/重线性化削弱的高频指向，减少来回走动和回访路径上的颜色错叠，同时保持 `lio_*.tum` 与 `visual_*.tum` 和 production 一致。

默认配置仍关闭该实验层；只有同包对照证明重投影一致性和目视重影改善、且轨迹零污染后才考虑按数据集开启。

## 仓库研究结论

1. `VisualPipeline::refineTexturePose()` 已有“当前 KLT 特征 ID → `FeatureDepth.xyz_world`”的 6DoF 小修正：
   - 使用先验、Huber、单帧旋转/平移限幅；
   - 用空间留出特征做验收，不满足改善比例则返回原位姿；
   - 结果经 `handleCamOdom()` 写入独立 `cam_pose_cache_`，只供 `camPoseAtStampColor()` 着色使用，不回写 `pose_cache_`。
2. 但该函数目前只在 `visual-debug` 的 `processVisualFrame()` 中、且 `texture_refine.enable=true` 时运行；production 在 `handleImage()` 中提前返回，因此已有能力没有进入彩色模式。
3. `LidarDepthAssociation` 已有 local map、current sweep 和最近 5 帧 feature ID 锚点缓存，但没有跨多帧观测的一致性筛选，也没有“新 feature ID 回访旧地点”的空间重绑定。
4. 上一轮直接法 `refineColorPose()` 在运动段出现 20–30 mrad、近 0.1 m 的漂移，不能作为主通道；基于稀疏特征—三维锚点、留出验证和多帧一致性的路线更符合本次目标。
5. 既有 `image-pose-hf-refiner.md` 的实测结论仍有参考价值：纯低通平滑不能替代图像观测；旋转是帧间错色的重要通道，平移也必须保留严格限幅。该文档中的新包/Ceres/滑窗方案不在本轮直接照搬。
6. 当前 `camPoseAtStampColor()` 在相机修正缓存非空时，对早于首节点或晚于末节点的查询可能返回 false。启用逐帧修正前必须明确：**无有效修正时发布 LIO 基准位姿；缓存覆盖不足时回退 LIO，而不是让彩色帧等待到超时或丢色。**

## 文件与模块

- `solution_a_lightweight/super_livo_visual_a/include/super_livo_visual_a/pipeline/visual_pipeline.hpp`
  - 增加彩色位姿绑定开关、多帧窗口、回访重绑定和一致性门控参数；
  - 增加每特征短期观测/锚点状态及必要的诊断计数；
  - 明确相机修正缓存覆盖与 LIO 回退语义。
- `solution_a_lightweight/super_livo_visual_a/src/app/visual_a_app.cpp`
  - 读取并打印实际生效的参数；
  - production/color-only 可只启用“跟踪 + 深度绑定 + 彩色位姿修正”，不创建/不执行重投影更新、退化门控和 ESKF 注入；
  - 仅在该实验层开启时提交深度所需 world/sweep 数据。
- `solution_a_lightweight/super_livo_visual_a/src/pipeline/visual_pipeline.cpp`
  - 将彩色位姿估计从完整视觉更新流程中拆成独立早退路径；
  - 扩展 `refineTexturePose()` 的多帧观测筛选、诊断和失败回退；
  - 在 `colorizeFrame()` 中继续只使用独立相机修正轨迹，绝不修改 LIO 原始缓存。
- `solution_a_lightweight/super_livo_visual_a/src/constraint/depth_association.cpp`
  - 优先复用已有 feature ID 锚点；为多帧一致性提供稳定三维点、来源和观测时间。
- `solution_a_lightweight/super_livo_visual_a/config/visual_a_params.yaml`
  - 增加默认关闭的配置段及限幅/窗口说明；保留现有 `texture_refine.*` 兼容读取。
- 验证脚本继续放在 `/home/ywj/p2_tmp/a_lightweight/`，不在仓库内新增报告文档。

## 实施步骤

### 阶段 0：固定基线与可测指标

1. 选 Bright 的来回运动段和 Retail 的回访段，记录同一 bag、同一 CPU 集合 `8-13`、相同 rate 下的 LIO 轨迹、图像时间偏移、特征深度来源和着色结果。
2. 以“留出特征重投影误差、同一三维地标的多帧像素/灰度一致性、接受/拒绝计数、修正量分位数”为主指标；5 cm 体素 RGB std 只作辅助，不用它单独判断文字锐度。
3. 保存若干帧的 `uv_observed`、`xyz_world`、`T_wc_lio`、`T_wc_refined`，供离线回放和错误分类。

### 阶段 1：打通轻量 feature-pose binding（不做多帧图优化）

1. 增加独立的 `color.feature_pose_refine`（名称可在实现时与现有 `texture_refine.enable` 统一，但只保留一个主开关，避免双重语义）。
2. 开启后，production 每帧执行：去畸变灰度 → KLT → 深度关联 → 小范围 6DoF 修正；跳过 `reproj_->build/accumulate`、退化评估、视觉更新、inject/reinject。
3. 每帧无论接受与否都向相机缓存写入一个明确结果：接受则写修正位姿，拒绝则写 LIO 基准位姿并标为无效/基准，防止后续彩色帧无位姿可查。
4. 修正只影响取色与彩色点累积；`pose_cache_`、ESKF、TUM 和 odom 发布保持原语义。
5. 保留并收紧现有安全边界：旋转/平移绝对上限、先验、最小有效特征数、空间覆盖、深度一致性、留出验收。不做低通 EMA，避免把要恢复的高频信号再次抹掉；异常跳变由多帧一致性和拒绝机制处理。

### 阶段 2：多帧比对与稳定锚点

1. 对每个特征维护短窗口（建议 5 帧起步）的观测：像素、时间、三维锚点、深度来源、patch/NCC 一致性和修正前后残差。
2. 当前帧求解只使用通过以下检查的锚点：
   - 深度一致且位于合理范围；
   - 至少在当前帧和另一帧形成一致观测，或当前帧局部地图锚点足够可靠；
   - 当前 patch 与参考 patch 的 NCC/灰度差达到阈值；
   - 同一地标的多帧重投影残差中位数可控，动态物、遮挡和跨边缘点被剔除。
3. 用留出帧/留出空间网格做验收：不仅要求当前训练残差下降，还要求未参与求解的观测误差不恶化。若多帧意见冲突，返回 LIO 基准，不做多数投票式强行修正。
4. 输出每帧 `accepted/rejected/insufficient/multiframe_conflict` 计数和修正量 P50/P95/max，便于判断是否真正改善。

### 阶段 3：有限的回访重绑定（仅在阶段 2 证明有收益后）

1. 当 KLT ID 已丢失、但当前帧经过 LIO 位姿预测能看到旧区域时，启用有界的空间 landmark 缓存：
   - 以三维体素/空间哈希索引稳定锚点；
   - 保存小尺寸参考 patch、描述摘要、最后观测时间和质量；
   - 只在预测投影附近做小半径匹配，不做全局图像检索。
2. 新观测必须通过几何深度、NCC 和前后帧一致性检查，才允许作为当前帧的三维约束；错误匹配不得进入修正求解。
3. 缓存设置点数、年龄和空间范围上限，不构建回环边、不做轨迹图优化。若回访匹配的误接受率高或收益不明确，保留阶段 2，不启用该能力。

## 验证方案

1. **单元/合成测试（仓库外）**
   - 对已知小角度旋转和平移扰动，验证能恢复主要高频分量且不改变低频基准；
   - 错误深度、动态点、错误 patch、特征不足、NaN 和多帧冲突均返回 LIO；
   - 验证拒绝路径仍发布基准位姿，且 `pose_cache_` 不变。
2. **短包 A/B**
   - Bright 来回段和 Retail 回访段分别跑 baseline、阶段 1、阶段 2；参数逐项变化，独立 attempt，不覆盖旧结果；
   - 记录 CPU 亲和性、库路径和 SHA、bag/FL2 路径、图像耗时、深度关联耗时、内存和排队丢弃。
3. **轨迹与副作用**
   - 同 run 的 `lio_*.tum` 与 `visual_*.tum` 在 production 下必须保持一致；
   - ATE/RPE 只作守门，不期望、也不允许该彩色层改善或显著恶化定位；
   - 确认 inject/reinject 计数为 0，ESKF 状态未被该层修改。
4. **画质**
   - 同一位姿、同一视角比较修复前后的文字/边缘和来回路径重影；
   - 比较同一三维地标在多帧中的像素残差和颜色一致性；
   - 保留失败案例，不用体素平均色或整图模糊掩盖错配。
5. **退出与兼容性**
   - 正常播放和 SIGINT 均 exit 0，无彩色帧等待超时、无 PCD 丢失；
   - `git diff --check`、Release 单目标构建、旧 `process` 符号检查通过；
   - 若 CPU/内存代价过高或收益不稳定，保持开关默认 false，只保留诊断和实验能力。

## 风险与处理

- **视觉深度误差被当成真实位姿误差**：使用多帧深度一致性、局部地图来源标记、Huber、弱先验和留出验收；先只允许小旋转/小平移修正。
- **回访外观变化或动态物导致误绑定**：空间预测小半径搜索 + NCC + 多帧共识；任一条件不足即拒绝。
- **修正层自身产生帧间跳动**：不对修正量做低通，但限制单帧绝对幅度和异常跳变，要求多帧/留出证据；连续失败回退 LIO。
- **production 失去轻量化意义**：所有跟踪/深度/landmark 开销只在开关开启时发生；默认路径仍无 KLT、无深度、无更新、无额外 world cloud 复制。
- **相机缓存导致丢色**：每帧写入基准或修正结果，覆盖不足时显式回退 LIO，并在日志中区分“无修正”和“位姿查询失败”。
- **范围膨胀成回环/VIO**：不做全局回环、不做关键帧图优化、不改变 ESKF；若阶段 3 需要这些才能有效，停止扩展并单独评估。
