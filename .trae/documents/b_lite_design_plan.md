# B-Lite：Super-LIO ESKF 地图辅助视觉更新——技术设计与实施计划

## 1. 目标与边界

B-Lite 的唯一目标是：

> 由 Super-LIO 维护米制局部三维地图和唯一主导航状态；相机建立图像与固定地图观测之间的可重复对应，产生带噪声和时间语义的残差、雅可比，直接更新同一个 ESKF，以改善弱几何区域的当前位姿。

它不是独立 VIO，不是第二套位姿估计器，也不是直接把 RGB 写入 ESKF。RGB/灰度只有在以下链路成立后才成为观测：

```text
固定三维点或参考 Patch
  → 明确的图像曝光时刻与外参
  → 当前图像投影/匹配
  → 可见性、遮挡、深度和质量检查
  → r / H / R
  → Super-LIO ESKF
```

本计划首先只覆盖 **Super-LIO 单体**，不同时改造 FL2/D 代理链路。旧 `super_livo_visual_b` 保留为冻结资产，避免破坏已经归档的 D 实验复现；B-Lite 在新包中做最小实现，不删除旧代码。

明确不做：

- 不新增 MSCKF、滑窗优化、历史状态克隆、交叉协方差或 IMU 重传播；
- 不新增 UnifiedEstimator、地图提交调度器、在线 KNN 颜色融合；
- 不让视觉直接修改历史地图几何；
- 不用信息上限、sigma floor、Huber 堆叠或步长裁剪掩盖错误的坐标/噪声模型；
- 不把 PCD 更清晰、点数更多、轨迹更短或起终点更近写成 ATE/精度提升；
- 不在缺少真值或同口径 ON/OFF 对照时宣称超过 FL2/native。

## 2. Repository Research：已核实的现状

### 2.1 Super-LIO 状态与更新约定

`third_party/Super-LIO/src/super_lio/include/lio/ESKF.h:18-24,91-103`：

- 名义状态为 18 维：`R, p, v, bg, ba, g`；
- 误差状态列序为旋转 `0-2`、位置 `3-5`、速度 `6-8`、`bg 9-11`、`ba 12-14`、重力 `15-17`；
- `UpdateObserveFull` 接受 m×18 的 `H`、m 维 `r`、m×m 的 `R`。

`ESKF.cpp:138-152` 的实际名义状态注入为：

```text
R ← R · Exp(δθ)
p ← p + δp_world
```

因此首版投影雅可比必须使用 **body 右乘旋转误差 + 世界系位置加法**。`ESKF.cpp:478-570` 使用信息形式，每次迭代重新调用观测回调，并在结束时做协方差 reset。

`ESKF.h:137-163,203-230` 可读取完整/对角协方差、SE(3)、时间和回滚接口；`ESKF.cpp:99-117` 的 `RollbackToState` 可恢复先验状态和协方差。

**坐标系注意事项**：`solution_b_tight_coupled/.../visual_pipeline.cpp:846-849` 明确把 Super-LIO 当前状态按 LiDAR body 约定使用，并令 `T_li=I`；`visual_b_app.cpp:429-440` 也把 `data.state` 作为 `T_wl` 提交。B-Lite 首版沿用这一实际约定，记为 `T_wb`，其中 `b` 是 Super-LIO 当前使用的 body  frame，不能在未核实外参前直接改称为 FL2 的 IMU-origin `T_wi`。

### 2.2 已有两条视觉更新路径

1. **迭代内 6 维位姿信息累加**
   - `SuperLIO::Observe()` 在 `super_lio.cpp:3631-3652` 将全局回调返回的 6×6 `H`、6 维 `r` 与 LiDAR 法方程相加；
   - 当前 B 的 `computeVisualFactor` 在 `visual_b_app.cpp:206-383` 计算投影并直接累加 `H_vis/b_vis`；
   - 这是“LIO+视觉联合迭代”，不能把最终位移全部归为纯视觉修正。

2. **LIO 后 m 维外部观测**
   - `super_lio.h:89-93` 定义 `ExternalObserve()`；
   - `super_lio.cpp:776-798` 每个可信 LIO 帧调用两次，分别在信任裁决前后；
   - `UpdateObserveFull` 可在 LIO 更新后独立执行，能记录纯视觉更新前后状态和协方差。

A 的 `visual_a_app.cpp:330-402` 已处理同一帧两次调用的幂等性，但其 `EskfPoseObservation` 是固定目标的 6 维位姿修正，不是原始像素观测。`solution_a_lightweight/.../test_eskf_pose_observation.cpp` 可复用其真实 ESKF 测试方法和有限差分思路，不能直接替代 B-Lite 的投影模型。

### 2.3 地图、扫描和时间接口

- `SuperLIO` 派生类可访问 `kf_`、`ivox_`、`points_body_v3_`、`points_world_v3_`、`propagate_states_` 和 `measures_`；
- `OctVoxMap.hpp:270-283` 提供点插入与 `getTopK()` 邻域查询；
- `super_lio.cpp:4167-4205` 在视觉外部更新之后才将本帧点写入地图，因此视觉查询看到的是此前已提交地图；
- 当前没有统一的 map epoch/version；`ivox_->clear()`、重锚、固定地图加载和普通插入分散在多处，不能仅凭地图大小或帧号判断旧锚点是否仍有效；
- `DynamicState`（`common/ds.h:84-103`）含时间、R、p、v、w、a；当前扫描的 `propagate_states_` 可用于扫描区间内的相对运动核查，但不是完整历史状态/P 克隆；
- 图像时间当前使用 `image_header_stamp + img_time_offset` 到 LIO 时间域。B 现有 `visual_pipeline.cpp:1694-1730` 通过位姿缓存查询图像时刻，不能把 host 位姿直接当成图像时刻位姿。

### 2.4 B 可复用与应舍弃的部分

可提取的小型资产：

- `constraint/visual_factor.hpp:30-75`：固定世界点投影、右乘 body 误差模型、残差符号；
- 同文件 `77-120`：固定图像/host 相对运动的源位姿及 6×6 状态变换；
- `VisualResidual`：`p_world`、`uv_observed`、`variance`、锚点来源/年龄等字段；
- `PatchTracker`：金字塔 LK 前端，但只保留当前关联所需的最小生命周期；
- 现有 `test_visual_factor`、`test_feature_geometry`、固定观测扰动和扫描坐标回归中的数值方法；
- `pointcloud_colorizer` 和全量 dense body cloud 仅用于独立结果重建，不进入状态估计关键路径。

冻结、不迁入首版的部分：

- 完整 `VisualPipeline` 及其颜色/在线 KNN 分支；
- MSCKF、UnifiedEstimator、MapCommitScheduler、RotationEstimator/Refiner；
- 复杂锚点隔离/恢复/重三角化状态机、全局失配恢复和多轮参数保护；
- D/FL2 的消息回环、延迟 host 映射和代理 VIO；
- 以信息比例、绝对信息 cap、sigma floor 和隐式步长限制代替噪声建模的做法。

## 3. 目标架构与数据契约

### 3.1 模块划分

```text
Image Frontend（最小 LK/Patch）
  └─ 当前图像观测、track ID、质量、参考 Patch

Map Anchor Store（有界）
  └─ anchor ID、固定 p_w、可选 Σ_p、参考图像/Patch、map_epoch、有效期

Observation Builder
  └─ 投影/可见性/深度一致性/梯度与退化检查
  └─ r、H、R、图像时间、质量、协方差与诊断

Relative Motion Adapter
  └─ 图像时刻源位姿、host 初始位姿、固定 T_bs0、源位姿对 host 误差的变换

Super-LIO ESKF
  └─ IMU 传播 + 点面 LIO 更新 + 一次独立视觉 m 维更新

Diagnostics / Runner
  └─ 图像—地图—因子—ESKF 全链路审计、有效性分类、轨迹和 PCD 指标
```

地图几何仍由 Super-LIO 维护。B-Lite 只保存“地图点的视觉引用”，不拥有第二份可改变几何的地图。

### 3.2 标准观测结构

前端保持 ROS 无关，只依赖 Eigen/OpenCV。对外输出统一为：

```cpp
struct VisualObservationBlock {
  std::uint64_t image_id;
  std::uint64_t observation_id;
  std::uint64_t anchor_id;
  std::uint64_t map_epoch;

  double image_stamp;       // 曝光时刻，LIO 时钟域
  double source_pose_stamp; // 实际图像位姿/相对运动查询时刻
  double host_stamp;        // 本次 ESKF 更新的 LIO 帧时刻

  Eigen::VectorXd r;        // z - h(x)
  Eigen::MatrixXd H;        // ∂h/∂δx，m×18，列序同 ESKF
  Eigen::MatrixXd R;        // m×m
  double quality;
  double nis;
  bool accepted;
  std::string rejection_reason;
};

struct VisualObservationSet {
  std::uint64_t image_id;
  std::uint64_t lio_frame;
  double image_stamp;
  double host_stamp;
  Eigen::Matrix3d R_bc;
  Eigen::Vector3d t_bc;
  Eigen::Matrix3d R_bs0;
  Eigen::Vector3d t_bs0;
  std::vector<VisualObservationBlock> blocks;
};
```

首版每个 2D–3D block 为 2 维；Patch 光度 block 为一个局部 Patch 内选定像素/通道组成的向量。诊断文件还必须保存 6 维非零位姿 Jacobian、逐点世界坐标、预测/观测像素、深度、anchor 来源和权重。

**符号约定**必须在代码和测试中固定：

```text
r = z - h(x)
H = ∂h(x ⊕ δx)/∂δx | δx=0
```

这样 `UpdateObserveFull` 使用的 `b = Hᵀ R⁻¹ r` 才与“观测减预测”的残差一致。有限差分验证 `H`，并验证一次更新后 `‖r‖` 下降；禁止只凭历史代码中的正负号注释继续复用。

### 3.3 三类地图点来源

按以下顺序实现，避免一开始就信任整个 OctVox 地图：

1. **当前扫描/局部地图关联点**：只使用通过深度、邻域和平面/结构有效性检查的 LiDAR 点；记录扫描 ID、点时间和 map epoch。
2. **持久视觉锚点**：首次建立时固定 `p_w`，保存参考观测；之后不随当前位姿重新关联并覆盖 XYZ。
3. **地图点不确定度**：由 LiDAR 距离、入射角、邻域拟合和地图年龄给出初始 `Σ_p`；没有可靠协方差时使用保守的固定上界并明确标记，不得把 `Σ_p=0` 当成精确真值。

同一物理点的重复投影、同一 Patch 的多个像素以及相邻地图点不能被当成完全独立观测。首版用空间非极大值抑制、每图像/每体素点数上限和 Patch 级协方差膨胀控制伪重复信息；相关性未建模必须写入限制，而不是用全局信息 cap 隐藏。

## 4. 关键数学与时间语义

### 4.1 2D–3D 重投影

对固定世界点 `P_w`：

```text
P_b = R_wbᵀ (P_w - p_wb)
P_c = R_bcᵀ (P_b - t_bc)
u   = fx P_c.x / P_c.z + cx
v   = fy P_c.y / P_c.z + cy
```

`H` 只在旋转 `0-2`、位置 `3-5` 非零。固定外参 `R_bc,t_bc` 不进入当前状态更新；若以后把外参列为状态，必须另开设计，不能暗中将其误差计入像素噪声。

观测协方差至少包含：

```text
R_uv = R_track + J_P Σ_P J_Pᵀ + R_association
```

其中 `J_P` 是投影对世界点的导数。`R_track` 来自实际跟踪/亚像素噪声；`R_association` 表示重复结构、深度边缘和错误关联风险。B1 可以使用明确的固定参数，B2 必须完成尺度/深度敏感性检查。

### 4.2 图像时刻与 host 时刻

每张图像记录四个时间：

- 原始 header stamp；
- `img_time_offset`；
- 估计曝光时刻 `image_stamp`；
- 实际源位姿查询时刻与 host LIO 帧时刻。

首版采用**固定相对运动**，不回溯更新历史状态：

```text
R_bs0 = R_wb0ᵀ R_ws0
t_bs0 = R_wb0ᵀ (p_ws0 - p_wb0)

R_ws(δ) = R_wb(δ) R_bs0
p_ws(δ) = p_wb(δ) + R_wb(δ) t_bs0
```

即迭代过程中让图像时刻源位姿随 host 状态的修正联动，但 `R_bs0,t_bs0` 固定。源位姿到 host 六维误差的变换复用并核验 B 的杆臂项：

```text
δx_s = T_sb δx_b
T_sb 旋转块 = R_bs0ᵀ
T_sb 位置—旋转块 = -R_wb hat(t_bs0)
```

以下情况直接拒绝该图像，不做匀速外推：

- 图像时间非有限、位于未来或超过 host 最大允许年龄；
- 图像时刻没有满足容差的位姿/相对运动来源；
- 时间偏移未标定或不同时钟域混用；
- map epoch 与锚点不一致；
- 同一 `image_id` 已被某个 LIO 帧消费；
- 同一图像在 ESKF 迭代内重复回调属于正常迭代，但不得被计为多个图像帧或多次更新。

B0 先统计实际 image→host 延迟、查询误差和缺失率，再确定上述容差的初始值并写入配置；不得在看到精度结果后反复放宽门限。

### 4.3 Patch 光度约束（B3）

B3 不比较原始 RGB 三通道，也不使用“地图点颜色等于当前像素颜色”的简单差。

首版限定为：

- 灰度或梯度方向的小 Patch；
- 参考 Patch 来自少量稳定参考帧，而不是把某次历史 RGB 当成永久真值；
- 曝光/增益变化先用局部仿射亮度模型或梯度残差处理，并将模型参数与位姿状态明确区分；
- 只在有足够空间梯度、深度连续、未遮挡且投影有效的像素上构造残差；
- 光度 Jacobian 由图像空间梯度和投影 Jacobian 链式得到，必须通过数值差分；
- 参考图像位姿和地图点在当前更新中固定，不把参考帧位姿作为优化变量；
- 先使用固定 Patch 和固定观测集验证，再进入在线数据。

## 5. ESKF 接入、审计与降级

### 5.1 推荐更新位置

新增一个**只调用一次、位于 LIO 信任裁决之后**的 `PostTrustExternalObserve()` 钩子；保留现有 `ExternalObserve()` 两次调用及 A 的兼容行为。若实现时评估不改 Super-LIO 更合适，可让 B-Lite 在第二次 `ExternalObserve()` 按 `lio_frame` 幂等消费，但必须用测试证明调用顺序，不能依赖静态计数猜测。

每帧顺序：

```text
IMU 传播
→ LIO 点面迭代更新
→ LIO 信任/回滚裁决
→ B-Lite 取最新且未消费图像
→ 投影、关联、门控
→ 视觉 m 维 ESKF 更新
→ 视觉接受/回滚与诊断
→ 地图更新、输出和彩色重建
```

不再同时把同一 B-Lite 因子通过 `computeVisualFactor` 加进 LIO 迭代法方程。旧 B 路径保持原样供对照，B-Lite 配置必须与旧 `inject` 互斥。

### 5.2 更新前验证、NIS 与回滚

更新前保存：

```text
x_lio, P_lio, lio_frame, image_id, map_epoch
```

执行：

1. 逐 block 检查有限值、深度、像素边界、H/R 维度、`R` 正定和初始 χ²/NIS；
2. 检查有效观测数、空间覆盖、H 的秩和弱方向；
3. 在当前先验下计算 `S = HPHᵀ + R` 与创新统计；相关性未完整建模时，逐 block NIS 只用于门控，不声称是严格全局 NIS；
4. 通过后调用一次 `UpdateObserveFull`；
5. 更新后检查 `x/P` 有限、P 对称、协方差特征值无显著负项、残差和新息是否下降；
6. 失败、非有限或明显异常时用 `RollbackToState(x_lio,P_lio)` 撤销本次视觉更新，并记录原因。

首版不加入整体信息比例 cap、旋转/位置 sigma floor 和隐藏步长裁剪。只允许有明确统计或物理含义的门控；所有被门控的观测数量、原因和阈值都落盘。

### 5.3 必须记录的可审计量

每次图像更新至少记录：

- `lio_frame/image_id/anchor_id/map_epoch`；
- image header、offset、exposure、source pose、host 时间及查询误差；
- 更新前 `x_lio/P_lio`、更新后 `x_post/P_post`；
- 纯视觉 `ΔR/Δp/Δv/Δbg/Δba/Δg`，不能与 LIO 联合增量混称；
- `H_vis = ΣHᵀR⁻¹H`、`b_vis = ΣHᵀR⁻¹r`、有效观测数、空间分布、秩/条件数；
- 首次和最终残差、NIS、鲁棒权重、拒绝原因；
- ESKF 迭代次数、是否收敛、耗时和回滚状态；
- 地图重置/清图/重锚事件。

## 6. 文件与模块计划

### 6.1 新建 B-Lite 包

建议目录：`solution_b_lite/super_livo_visual_b_lite/`

- `include/super_livo_b_lite/types.hpp`：观测、图像、锚点、时间和诊断结构；
- `camera_model.hpp`：针孔/去畸变模型和投影；
- `reprojection.hpp`：固定点投影、右乘误差 Jacobian、相对运动变换；
- `map_anchor_store.hpp/.cpp`：有界锚点、map epoch 校验和最小生命周期；
- `image_frontend.hpp/.cpp`：从 B PatchTracker/KLT 精简出的当前关联前端；
- `observation_builder.hpp/.cpp`：可见性、深度、空间分布、R 和 NIS 门控；
- `visual_update.hpp/.cpp`：与 ROS 无关的 H/r/R 组装、符号检查和更新前后审计；
- `visual_diagnostics.hpp/.cpp`：CSV/JSONL 输出；
- `src/app/visual_b_lite_app.cpp`：`SuperLIO` 派生类、图像/标定输入、进程内地图和位姿接线；
- `launch/run_b_lite.launch.py`、`config/bright_b_lite.yaml`：首个可运行配置；
- `tests/`：投影、Jacobian、时间、锚点代际、NIS、真实 ESKF 恢复和幂等消费测试；
- `CMakeLists.txt`、`package.xml`。

新包可以复制并精简旧 B 的少量纯函数，不链接整个旧 `VisualPipeline`。旧包、D exporter 和已有冻结清单不改写。

### 6.2 Super-LIO 最小钩子

仅限已核实必要的位置：

- `third_party/Super-LIO/src/super_lio/include/lio/super_lio.h`
- `third_party/Super-LIO/src/super_lio/src/lio/super_lio.cpp`

预计增加：

- 单次、信任裁决后的视觉观测钩子；
- 只读 map epoch/reset 计数及必要的地图点/邻域访问接口；
- 图像时刻相对运动查询所需的最小只读接口或快照。

所有新接口默认关闭，不改变纯 LIO 的状态更新、地图插入顺序和输出。若实现发现必须在多个清图/重锚点维护 epoch，应统一经过一个地图重置 helper，避免漏改。`third_party/paper_ports/superlio` 不属于首版运行路径，除非现有构建明确使用它，否则不同时修改。

## 7. 分阶段实施与验收

### B0：固定 Super-LIO 基线

1. 固定源码 HEAD/工作区差异、配置、标定、Bag、时间偏移、ELF 哈希和启动命令。
2. 先跑纯 Super-LIO，核查 body/LiDAR 坐标约定、外参、图像时间域、TUM 原点和 map reset。
3. 保存完整轨迹、覆盖、gap、运动合理性、LIO 退化信息、地图事件和全量 PCD。
4. Bright 无真值时只做完整性、相对轨迹和几何/颜色代理指标；NTU/Retail 仅使用经过时间同步和坐标核验的外部参考计算 ATE/RPE。
5. 同一完整序列至少两次有效重复，记录基线离散性。短窗只用于机制调试。

**退出条件**：能稳定复现纯 LIO 基线，明确哪些指标有真值、哪些只是代理；否则不开始视觉收益比较。

### B1：更新链路正确性，不接完整视觉前端

1. 用固定世界点和合成像素生成 `r/H/R`。
2. 在真实 `LI2Sup::ESKF` 上验证有限差分、符号、维度、协方差下降、迭代重线性化和已知扰动恢复。
3. 验证同一 LIO 帧只更新一次、同一 image 不重复消费、第二次旧钩子不会二次注入。
4. 真实数据先运行 **shadow 模式**：构造并记录观测但不调用视觉更新，确认不改变纯 LIO 结果。
5. 验证失败观测和非有限状态会拒绝/回滚，诊断文件完整关闭。

**硬门槛**：

- 投影与源位姿 Jacobian 数值误差低于测试阈值；
- 对已知 R/p 扰动，固定非退化观测可恢复，且不是重复施加同一增量；
- 视觉 P 有限、对称并合理下降；
- shadow 模式与纯 LIO 的状态/地图输出一致；
- 无未经解释的重复更新。

B1 未通过，不进入真实数据 ON 实验。

### B2：2D–3D 几何视觉更新

1. 接入最小 KLT/地图锚点，不启用 MSCKF、关键帧优化和在线颜色融合。
2. 先在固定观测集上复现人工平移/旋转扰动恢复，保存逐点 UV、深度、R、H 和前后状态。
3. 再跑完整序列几何 ON/OFF：纯 LIO、LIO+2D–3D 两组，同 Bag、标定、时间、点云处理和 CPU/domain。
4. 记录视觉更新前/后状态与协方差、NIS、有效观测、空间分布、条件数及对后续 LIO 的影响。
5. 每组完整序列重复运行；比较共同时间轨迹、独立 ATE/RPE（有真值时）、地图几何和重复跑散布。

**停止/转向条件**：若固定观测能恢复但真实数据在修正时间、关联和地图代际后仍无稳定收益，不再靠增加关键帧、复杂生命周期或信息 cap 续命。只允许一次有明确证据的最小缺陷修正；仍无稳定收益则冻结 B2 在线扩展。

### B3：地图辅助 Patch 光度约束

仅在 B2 证明更新链路稳定，且失败原因显示“几何特征不足但存在可利用纹理梯度”时启动。

1. 固定参考 Patch、当前图像、三维点、曝光模型和观测权重；
2. 完成光度/投影链式 Jacobian、灰度/曝光敏感性和遮挡测试；
3. 先在 Bright 文字边缘和重复结构短窗验证机制，再做完整序列；
4. 对照必须拆成：纯 LIO、LIO+几何、LIO+几何+光度；
5. 若只在特定曝光、视角或运动条件下有效，保留为实验模块，不增加历史状态和滑窗复杂度。

### B4：视觉/LiDAR 退化互补

- 使用视觉更新前的 LIO 6×6 信息矩阵和视觉 H，分别投影到弱方向；
- 先验证“视觉确实在 LiDAR 弱方向提供独立、可信信息”，再讨论退化门控；
- 不允许根据更新后的同一矩阵循环论证，也不允许仅因 `degen_severity` 放大视觉权重；
- 走廊/墙面实验必须同时报告强/弱方向的创新、协方差和轨迹变化。

### B5：重新去畸变与建图验证

只有在 B2/B3 显示稳定状态收益后，才用最终轨迹重新去畸变和建图。比较墙面平面残差、重复扫描分离、文字边缘重影、覆盖率和全量彩色 PCD。视觉模块失效时必须可一键关闭并退回纯 Super-LIO。

**坐标口径（2026-12-15 全量验证）**：在线当前帧地图项是在 ESKF 后按“更新前 host + 已去畸变 body cloud”插入并固定的，不是后验 host 重新生成的世界点。B5 重建必须从原始扫描或坐标语义明确的 body cloud 出发，禁止对在线已世界化的 PCD 再乘一次轨迹；若沿用已含旧 delta 的去畸变 cloud，只能标为 final-host reconstruction，不能称为完整逐点重去畸变。

## 8. 实验与交付要求

第一批数据：

- `Bright_Screen_Wall`：文字边缘、重复结构和光度 Patch 价值；
- `NTU VIRAL eee_03`：走廊/几何退化及可用独立轨迹参考；
- `Retail_Street`：真实室内外场景、官方标定和时间偏移。

RTK/全站仪参考在时间、坐标原点和杆臂核验后再用于绝对位置评价，不把稀疏参考当稠密几何真值。

每次 LIVO/颜色实验：

- 输出到 `/home/ywj/slam_data/output/b_lite_20261214/<run>/` 或后续明确的 B-Lite 根目录；
- 保存配置、源码差异/哈希、ELF、启动命令、domain、CPU、Bag、窗口、轨迹语义和有效性；
- 输出并重新打开核验全量彩色/地标 PCD；不得体素降采样、空间合并或去重，跨帧重复投影保留；
- 若使用 `split.rgb_voxel_size`，默认必须为 `0`；LIO 配准内部滤波与 PCD 后处理分开记录；
- 20/40 秒只能标短窗；精度结论必须来自同一次完整序列回放；
- 异常退出、录制不完整、覆盖不足和轨迹发散的 run 不得进入收益统计。

## 9. 主要风险与处理

| 风险 | 处理 |
|---|---|
| body/IMU/LiDAR 原点和外参混用 | B0 固定 `T_wb/T_bc` 定义，保存外参与坐标测试；禁止直接套用 FL2 `T_wi/T_il` |
| 图像时刻被当成 host 时刻 | 四时间戳、固定相对运动、查询容差和拒绝策略；不做匀速外推 |
| 同一图像/锚点被重复计入 | image_id 消费表、LIO frame 幂等、区分 ESKF 迭代与新观测 |
| 地图已重置而锚点仍有效 | map epoch 强制绑定；reset/clear/load 统一递增，代际不符直接拒绝 |
| 地图点相关误差被当成独立像素噪声 | 传播 `Σ_p`、空间抑制、Patch 级膨胀，并保留相关性限制 |
| 视觉更新后发散或协方差被压垮 | 先验 NIS、秩/覆盖检查、更新后有限/PSD 检查、失败回滚；禁止隐藏式信息 cap |
| 视觉更新与 LIO 信任裁决互相覆盖 | 使用信任后单次钩子和明确回滚顺序；测试 SUSPECT/LOST 帧 |
| 光度受曝光/遮挡影响 | 先几何后光度；局部亮度模型、梯度和可见性检查；不作为固定 RGB 真值 |
| 并行工作区被误提交或覆盖 | 只改本计划列出的新包和最小 Super-LIO 接口；不 clean/revert、不 stage/commit 其他 A/C/E 改动 |

## 10. 批准后的第一步

先实施 **B0 审计 + B1 纯函数/真实 ESKF 测试 + 新包骨架**，不立即跑完整在线视觉实验。第一步完成后应能回答三个问题：

1. Super-LIO 当前 body、外参和图像时间语义是否完全确定；
2. 单个 2D–3D 观测的 `r/H/R` 是否与真实 ESKF 符号和误差状态一致；
3. 同一图像、同一 LIO 帧是否严格只更新一次，失败是否可回滚。

这三项通过后，才接入 B2 的真实 KLT/地图锚点。

## 11. 执行状态（2026-12-14）

- 新包：`solution_b_lite/super_livo_visual_b_lite`，仅包含 ROS 无关的几何/时间/观测更新核心与测试；尚未添加 ROS app、KLT 或自动地图锚点。
- Super-LIO 改动仅限 `ESKF.h/.cpp` 的三参数 `RollbackToState`：视觉失败时同时恢复 gravity、状态和 P；旧两参数接口保持原行为。`super_lio.cpp` 的调用顺序和地图逻辑未改，B-Lite 通过现有两次 `ExternalObserve` 的第二次实现每帧最多更新一次。
- 实际链接并核验 `/home/ywj/git/Super-LIVO/build/super_lio/liblio.so`，CTest **3/3 通过**。投影、世界点和相对运动 Jacobian 最大 scaled error 约 `1e-8`；固定合成扰动恢复位置误差 `3.97e-5 m`、旋转误差 `5.37e-4 deg`。
- 独立审查首轮提出的外点迭代复活、S-NIS、gravity 回滚、地图协方差、后验代价和零容量去重六项问题均已修复并复核关闭。
- **B0 完整基线回放未运行；B1 的真实数据 shadow 与纯 LIO 一致性尚未验证。** 因此当前只关闭“离线 B1 数值与故障注入”子项，不进入 B2 在线 ON/OFF 或精度结论。
- 证据与哈希：`/home/ywj/slam_data/output/b_lite_20261214/b0_b1_status.json`、`test_b1.log`、`b1_numeric.log`、`b1_hashes.txt`。本轮未运行 LIVO 回放，故没有新 PCD。

### 后续执行结果（同日，deterministic offline 完成）

- 已增加 rosbag2 顺序喂包、逐雷达帧 output/dense 排空和可选 bag 时长截断；离线不 spin ROS 订阅，避免外部 DDS 输入干扰。在线 ROS 入口保留。离线背压不改变在线有界队列策略。
- Super-LIO 增加 `PostDeltaExternalObserve()`、map epoch、传播状态/扫描区间/当前去畸变 body cloud 访问器及 `onDenseCloudPose`。钩子位于 `ApplyDeltaCorrection()` 后、`UpdateMap()` 前，计时与非计时分支汇合后只调用一次。
- **B0**：`offline_off_full_r2` 与 `offline_off_full_r4` 均为 660 个位姿/扫描、14,665,863 个全量 XYZ 点，最大轨迹间隔 0.109 s，覆盖 98.95%，审计 PASS；两次 TUM 逐行一致，PCD SHA-256 相同。
- **B1 真实数据**：最终去畸变完整 SHADOW 有 540 个有效观测帧、2 个观测不足帧；与最终 OFF 的 660 行 TUM 时间戳/位置/姿态逐位一致，PCD 逐字节一致。CTest 3/3 通过。
- **B2 机制**：最终 ON 两次均应用 540 帧，0 回滚、0 后验 SSE 上升；关联观测 17,848 个，SSE 总和由 263,881.51 降至 263,013.03（约 0.33%）。最大帧内位置/旋转修正为 0.151 mm / 0.00857°。两次轨迹除保存四元数舍入外一致，PCD 相同。
- **标定修正**：Bright 原始 `/left_camera/image` 在 KLT 前按 `cam_d0..d3` 做一次 OpenCV remap，投影仍使用原针孔 K。启动脚本显式传入畸变系数，因为 `camera_bright.yaml` 的 `laserMapping` 段不会加载到 `super_lio` 节点。
- **ON/OFF 差异不是 ATE**：最终 ON 相对 OFF 的同时间戳位置差 RMS 0.622 mm、最大 2.605 mm，姿态差 RMS 0.00647°、最大 0.03167°；未做 SE(3) 对齐，也没有真值。视觉-only 信息矩阵条件数中位数约 4.32e4，方向信息不均衡。
- **裁决**：B0/B1 与 B2 更新机制、故障安全及可复现性通过；没有证据证明 ATE/RPE、墙面/重影/彩色重建或相对 FL2/native 的稳定精度收益。按第 7 节停止条件冻结 B2 在线扩展，不增加 FeatureLifecycle、关键帧、历史状态优化、信息 cap 或启发式权重膨胀；B3/B4/B5 未启动。
- 最终状态、运行目录、哈希、无效运行说明与限制：`/home/ywj/slam_data/output/b_lite_20261214/final_status.json`、`final_pcd_hashes.txt`、`final_runtime_hashes.txt`、`final_super_lio_hook.diff`、`final_b_lite_source.tar.gz`。所有最终完整 run 均输出未降采样、未空间合并/去重的 dense world PCD。

### B2.5 信息互补性与扰动恢复（同日完成）

- 新增只读 `Lambda_L/Lambda_V/P18` 同帧导出，统一为 `[右乘旋转 rad, 世界平移 m]` 6 维位姿块和 18 维先验。视觉钩子在 LIO 后验位姿用最终固定平面关联和 Huber 权重建 Λ_L；Bright 未启用截断、细通道、光度、地面约束和信息门。重建 Λ_L 与最后迭代 H 的相对 Frobenius 误差中位数 0.115%、最大 0.824%。
- 完整 ON 诊断共分析 540 帧。按 L=1 m、最弱/最强各 3 维子空间：视觉信息能量落入 LiDAR 弱子空间的比例中位数 **2.91%**，落入强子空间 **97.09%**；最弱方向视觉/ LiDAR 信息比中位数约 **2.94%**；加入视觉后最小特征值为原来的 **1.0263 倍**。完整 P18 线性高斯诊断中，弱方向位姿方差相对减少中位数约 **0.80%**。
- 最弱两个方向以平移为主（平移能量占比中位数约 95%–98%），第三弱方向在部分帧转为旋转。以上是子空间投影，不是互信息或统计独立性的证明；尺度依赖和跨观测相关性仍是限制。
- 固定观测集扰动实验覆盖 1/5/10 cm、0.1/0.5/1°、三个单轴及组合，共 21 个 case。弱先验下全部应用并恢复：最大最终位置误差约 **0.051 mm**、姿态误差约 **0.000023°**。合成紧先验下只修正约 18% 平移和 69% 旋转；使用 Bright f208 真实完整 P18 时，10 cm/1° 组合扰动只修正约 2.15 cm / 0.122°（该实验使用合成固定观测，不是真实地图扰动恢复）。
- **结论**：视觉观测在弱先验下具备恢复能力；正常紧先验和信息重复强化共同解释了在线修正为何很小。当前 Bright 上主要是重复强化 LiDAR 强方向，未证明对弱方向有充分独立贡献，也未证明噪声/协方差/相关性中哪一项占主导。未调视觉权重，未启动 B3。
- 诊断版 SHADOW 与 OFF 的 660 行 TUM、PCD 逐位一致；诊断版 ON 与此前 ON 轨迹一致，完整 PCD 14,665,863 点且审计 PASS；CTest **4/4**。详见 `/home/ywj/slam_data/output/b_lite_20261214/b25_final_status.json`、`b25_on_information_summary.json`、`perturbation_recovery.csv`、`b25_super_lio_hook.diff`。

### 2026-12-15 彩色错位复核与最小输出修复计划（已批准并完成）

**规划符合性结论**：B2 在线扩展已冻结，B3/B4/B5 未启动；`b-freeze-20261214` 进一步禁止直接光度 BA、全局优化、回环、纹理融合、颜色重照明及为增加复用而调门限。上一轮提出的“直接加入地图锚定相机位姿、多帧颜色一致性、遮挡/质量门控并调参”超出本轮“仅明确缺陷”的授权，不纳入本次改动。固定观测用修正后 TUM 重投影也未降低残差，因此 posterior/source 位姿替换没有被证实为修复，本次不改 ESKF、观测模型、轨迹、图像时间偏移或外参。

**已确认的明确输出缺陷**：`RunOutput::addDense()` 对无有效图像投影的点保留 XYZ，同时写入 RGB=(0,0,0)、alpha=0。PCD 契约以 alpha=255/0 区分有效/无效颜色，但常见查看器忽略 alpha，导致未着色点显示为黑点并被误认为文字错贴。现有全量主 PCD 与审计必须保留，不得删除这些点或进行空间过滤。

**允许的最小改动**：
1. 在 B-Lite 包内增加独立、可重复执行的 PCD 视图导出工具（或等价的现有离线脚本最小扩展），从已完成的 `lio_dense_world.pcd` 生成 `lio_dense_world_rgb255.pcd`：仅保留 alpha=255 的记录，逐记录原样复制 XYZ/RGBA，不体素化、不空间合并、不去重、不重染、不改变任何坐标或颜色。
2. 输出并校验 `color_view_audit.json`：源/目标点数、保留/排除数、SHA-256、字段和载荷长度；目标所有 alpha=255，且目标记录序列必须等于源中满足条件的原始记录。保留原主 PCD、TUM、配置和审计不变。
3. 增加针对空输入、混合 alpha、非 16 字节/不支持字段及载荷截断的回归测试；默认不改变在线 SLAM、原始 PCD 或既有实验行为。

**验证与交付**：Release 构建及全部既有 CTest 保持通过；对 Bright/Retail 已完成全量 PCD 离线生成视图并重新打开审计，不重跑 SLAM、不声称新的精度或画质收益。若用户需要验证真实 RGB 投影错位，另立固定图像/点/位姿的诊断或取得明确实验授权，不在本次输出修复中夹带算法变更。

**实际执行记录（2026-12-15）**：
- 新增 `tools/export_rgb255_view.py` 与 `tests/test_export_rgb255_view.py`；仅接受 B-Lite 的 binary XYZRGBA 16 字节布局，流式两遍处理，拒绝截断/尾随载荷和不支持字段，默认拒绝覆盖。输出仅修改 PCD 头部点数/宽度/ROWSTEP，所有保留记录逐字节复制，并在重命名前后及独立重开时验证记录序列。
- CTest 由 4 项增至 **5/5 通过**，其中 Python 导出回归 **7/7**；Release 增量构建成功。未改 `visual_b_lite_app.cpp`、Super-LIO、ESKF、配置或任何在线行为。
- Bright：`lio_dense_world_rgb255.pcd` **8,892,828** 点，排除 alpha=0 共 **5,773,035** 点，视图 SHA-256 `a33424fccf845e2515fed8d62ff232f6dd56bdd2c1a21c9e6969eb2ca79ec160`。
- Retail：`lio_dense_world_rgb255.pcd` **18,378,134** 点，排除 alpha=0 共 **10,228,453** 点，视图 SHA-256 `0520177abba3265990da7eaa42fdd9a41122bb11037b4c1a7a7abfd0ca218894`。
- 两份源 PCD 的 SHA-256 与 2026-12-15 归档完全一致；独立 `audit_pcd()` 重开验证视图载荷长度精确、XYZ 有限、全部 alpha=255。汇总：`/home/ywj/slam_data/output/b_lite_20261214/color_view_reopen_check.json`。
- **限制**：这是未着色记录的可见性导出，不是投影/位姿/颜色对齐修复，也不证明画质、ATE/RPE 或精度改善。真实文字边缘错色仍需在获得明确授权后通过固定图像/点/位姿实验另行归因。

### 2026-12-15 架构口径更正：彩色点云地图是视觉观测载体

用户明确指出原始要求是：**“以 Super-LIO 为主干，以彩色点云地图为视觉观测载体，通过图像与地图的光度/几何匹配产生约束，再将约束直接更新到 ESKF。”** 此前将“彩色点云 ICP/颜色地图因子”表述为“规划之外的新范围”不准确：整体架构已由第 1 节固定地图观测和 B3 覆盖，只有具体 ICP/warp 形式属于新增设计。当前代码的 KLT–当前扫描最近点 + 2D–3D 重投影只是 B2 简化实现，RGB 尚未进入 ESKF。

因此 B3 恢复为当前主线，详细需求与任务见 `.trae/specs/b-lite-colored-map-esfk-20261215/`。本次先实现固定历史世界点的灰度 Patch 光度残差与几何重投影共同进入同一 ESKF；彩色参考值随地图保存用于审计/后续着色，但不把 PCD 颜色输出当成观测。不做回环、全局 BA、历史状态克隆或多帧颜色融合。

**第一版执行结果（2026-12-15）**：已新增 `photometric.hpp`、`patch_map_builder.hpp`、`colored_map_store.hpp` 及测试；解析光度 Jacobian 中心差分最大 scaled error≈3.34e-10，Patch 信息压缩等价性、真实 ESKF 仅光度更新、关闭开关回归和历史地图代际测试通过，CTest **8/8**。在线顺序为历史地图观测→ESKF→当前扫描建图，地图容量 4000、每帧候选 300、最多 48 个压缩 Patch；像素方差按 Patch 样本数膨胀以声明相关性，Patch 信息经秩感知压缩后进入同一 H/r/R。
- Bright/Retail 完整 SHADOW：660/1348 帧、14,665,863/28,606,587 点，run_audit PASS；累计光度候选 160,248/289,080，接受 25,924/46,320，拒绝 51,405/72,699，预算跳过 82,919/170,061，建图新增 24,010/77,280。详细逐 Patch CSV 仅每 30 帧抽样，不能代替全段计数。
- 与 photometric-disabled 完整 run 比较：TUM 逐字节一致，全部 43,272,450 条记录的 XYZ/RGBA 均相同；alpha=255 视图分别 8,878,400/18,219,007 点且校验通过。汇总 `/home/ywj/slam_data/output/b_lite_20261214/photometric_eskf_summary.json`、`photometric_full_shadow_geometry.json`。
- Bright 20 s ON 最近优先+相关性模型：176 个新图像帧中 **107 APPLIED、60 总代价上升回滚、5 个光度 Patch 越界失败、3 个几何点越界失败、1 个更新后验证回滚**；相对 SHADOW 位姿差中位 7.20 mm/0.0726°、最大 38.59 mm/0.217°。早期未压缩版本曾因大 m×m R.inverse() 严重变慢，终止的 `photo_esfk_bright20_on_s1_r1` 不作为有效结果。
- **后续修复（同日）**：独立只读审查发现压缩 `A*v` 维度、自动曝光未跨迭代冻结、压缩 cost 漏掉正交残差、失败计数不闭合和回滚后审计失真，均已修复并增加回归。总成本统一为几何马氏 cost + 光度完整 `rᵀR⁻¹r`；回滚后 x/P/g 与 final/holdout after 均恢复到先验，候选代价另存。Release CTest **8/8**，Eigen 断言构建核心 **3/3**，最终聚焦复核无阻断/中级问题。
- **Task 5 留出结论**：预先注册 `source_frame % 5 == 0`，留出 Patch 不参与曝光、H/r/R、训练 cost 或门槛。最终 `photo_holdout_bright20_on_final_r1` 的 176 个候选处理帧计数闭合：170 APPLIED、4 个固定 Patch 迭代越界、1 个更新后验证回滚、1 个观测不足。169 个有配对样本的提交帧共 8,855 Patch，聚合留出 SSE/加权 cost 均为更新前 **93.35%**；但仅 **119 帧改善、50 帧恶化**，帧 SSE 比值 P50/P95 为 **0.954/1.261**，Patch 为 5,057 改善、3,790 恶化、8 不变。唯一回滚帧恢复先验后 84 个配对 Patch 全部 unchanged。轨迹相对同窗口 SHADOW 的位置差 P50/P90/max 为 **10.85 mm / 25.07 mm / 30.60 mm**，姿态差 P50/P90/max 为 **0.1476°/0.2498°/0.3555°**；这不是 ATE/RPE。
- **最终裁决**：当时留出评价已完成，但帧级方向不一致，不能称为稳定跨帧归位收益；**原计划不运行完整 ON，不宣称 ATE/RPE 或彩色精度提升**。未根据结果更换余数、扫描权重或门限。最终短窗关闭 PCD 输出以避免磁盘不足；完整 PCD 由下面两袋完整 SHADOW 交付。随后用户明确要求完整 ON，执行结果见下一条；该指令不改变证据边界。
- **当前完整 SHADOW**：最终源码与 ELF 回放 `photo_fix2_bright_full_shadow_r1`（660 帧、14,665,863 点）与 `photo_fix2_retail_full_shadow_r1`（1,348 帧、28,606,587 点），run_audit 均 PASS；TUM 与 photometric-disabled 基线逐字节一致，43,272,450 条记录 XYZ/RGBA 全部相同。主 PCD SHA-256 分别仍为 `068de5abcc754be80f2d93dec7978d6128bf8801a44a373ef5c845ac49929ba5`、`795d5e7f9cce915497415ad2e2e474f932c719dcf998aff91e1274bcbea82654`；alpha=255 视图为 8,878,400/18,219,007 点，哈希 `02781ef5…593af`、`00dd62f0…39937e`。汇总 `/home/ywj/slam_data/output/b_lite_20261214/photometric_fix1_summary.json`、`photometric_fix2_full_shadow_geometry.json`。`fix1` 完整 SHADOW 为中间版本，仅保留作追溯。
- **完整 ON（用户随后明确要求，非精度收益达标后的自动扩展）**：最终修复版以同一权重/门限执行 `photo_full_on_bright_holdout_r1_r1`、`photo_full_on_retail_holdout_r1_r1`，完整收包分别为 IMU/LiDAR/图像 `13515/667/668`、`27447/1355/1355`，节点正常退出且 run_audit PASS。Bright/Retail 分别 533/940 APPLIED，7/17 个光度 Patch 越界，0/5 个几何点越界，1/3 个更新后验证回滚，1/1 个观测不足；计数闭合、历史地图代际违规为 0。完整序列留出（不参与曝光/H/r/R/训练 cost）在 497/683 个有配对样本的提交帧上，聚合 SSE 为更新前 **92.8036%/95.5619%**；但只有 **332/384 帧改善、165/299 帧恶化**，帧比值 P50/P95 为 **0.9524/1.3298、0.9670/2.2247**，仍不能声称稳定逐帧归位。相对 SHADOW 的轨迹位置差 P50/P90/max 为 **21.42/31.20/37.02 mm、7.64/29.44/63.61 mm**，姿态差 P50/P90/max 为 **0.2315/0.3436/0.7754°、0.3797/0.7727/1.1326°**；不是 ATE/RPE。全量 PCD 仍为 14,665,863/28,606,587 点，alpha=255 视图 8,878,493/18,219,111 点，均逐记录校验且未体素化/空间去重；PCD SHA-256 为 `896088f1…a70759`、`ea3dc17d…a6ad46`，视图哈希 `2ba4754e…f18ba`、`ba2d8663…d887`。相对 SHADOW 的同序号记录比较分别有 14,631,024/28,568,388 条 XYZ 和 2,179,324/5,582,558 条 RGBA 改变，仅证明 ON 传导到轨迹/输出，不证明最近点或颜色更准。汇总 `/home/ywj/slam_data/output/b_lite_20261214/photometric_full_on_summary.json`。PASS 仅指完整性和计数审计；无真值，不宣称 ATE/RPE 或彩色精度提升。

### 2026-12-15 真实错色优化第二轮计划（用户已批准并完成）

**新增研究事实**：Bright 543、Retail 966 个有效图像帧的 `source_stamp-exposure_stamp` 均为 0，未发现端点吸附；f120 原图/KLT/LiDAR 投影叠加未见统一数十像素外参错误。现有观测经过 6 px 最近点关联，存在选择偏差，不能把审计残差当作全图误差。官方 FL2 `getInterpolatedPixel()` 使用双线性采样，B-Lite 当前使用 `lround` 后最近邻。公共 `pointcloud_colorizer` 已有 z-buffer 可见性和 3×3 深度极差检查，但其历史默认参数和效果不能直接外推到 B-Lite。

**1. 双线性采样（可回退）**
- 将 RGB 采样实现为 B-Lite 内的小型纯函数模块，输入连续 `uv`、`cv::Mat RGB8`，输出 RGB；保持现有 `RGB=(r,g,b)` 打包顺序。
- `visual_lite.color_bilinear` 默认 true，显式 false 可严格回到最近邻；图像边界采用边缘邻点钳制，不因最后一行/列额外丢色。
- 合成测试覆盖 2×2 四通道权重、亚像素、边界、RGB 顺序及 false 时的最近邻行为；不改投影 K、图像 remap 或时间戳。

**2. 遮挡与深度边缘检查（独立计数、可回退）**
- 在 `addDense()` 内对同一扫描、同一 source 先完成全部点投影并建立每像素最近深度，再第二遍取色；不使用跨帧 z-buffer，不删除几何点。
- 增加 `visual_lite.color_occlusion`（本轮实验默认 true，false 回退）、`color_depth_tolerance`（初始 0.10 相对深度）和 `color_depth_edge_threshold_m`（初始 0.50 m，3×3 邻域）。这些是从公共模块复用的实验初值，不是已验证最优值，不做参数扫描。
- 记录 `projection_valid/occlusion_rejected/depth_edge_rejected/rgb_sampled` 计数并写入 `recording_complete.json`；被拒点仍保留 XYZ、RGB=0、alpha=0，主 PCD 规则不变。
- 合成测试覆盖近处遮挡远处、深度不连续边缘、无深度信息不剔除、关闭开关后行为不变。完整 run 必须检查误剔除比例和文字墙覆盖，不能只看颜色变干净。

**3. 跨帧位姿/地图锚定：先做固定集判决，不直接上线**
- 从已保存的逐观测 `p_w/uv_observed/H2x18/R2x2` 和 source 投影线性化出发，在 `/tmp` 对每个审计帧计算一次有先验阻尼的 6D 颜色位姿修正量，记录旋转/平移、预测残差下降、修正方向及帧间一致性。
- 该步骤只读，不改 ESKF、TUM、PCD 或在线代码。若修正量不稳定、仅少数帧有效或方向互相矛盾，则判定“独立逐帧颜色位姿修正证据不足”，不实现地图锚定或多帧融合。
- 若存在稳定且可留出验证的收益，再提交独立方案，明确只修改取色 source、不回写轨迹，并使用连续审计帧做同点跨帧验证；未经第二次批准不扩大到地图优化、全局 BA、回环或颜色融合。

**4. 完整验证与交付**
- 先 Release 构建并跑全部 CTest；随后使用同一 SHADOW、同一离线 bag/标定/CPU 口径分别跑 Bright 与 Retail 完整序列，新目录不覆盖 r1。
- 对照 r1 审计轨迹、扫描数、点数、XYZ 一致性、颜色覆盖、遮挡/边缘拒绝数；输出全量主 PCD 和 alpha=255 视图，禁止体素化、空间合并/去重。
- 结论仅限采样/遮挡行为和投影一致性；无真值、无同口径精度对照时不报告 ATE/RPE 或“精度提升”。若完整 run 未执行，不得用短窗代替全段交付。

**实际执行与结果（2026-12-15）**：
- 新增 `include/super_livo_b_lite/color_sampling.hpp`：RGB8 双线性/最近邻采样及同扫描 `ScanDepthBuffer`；新增 `tests/test_color_sampling.cpp`。测试使用显式 `CHECK`，避免 Release `NDEBUG` 下 `assert` 空跑；最终 **6/6 CTest、7/7 Python 导出测试通过**。
- `visual_b_lite_app.cpp` 增加 `color_bilinear=true`、`color_occlusion=true`、`color_depth_tolerance=0.10`、`color_depth_edge_threshold_m=0.50`；两遍投影/深度判定后再取色，新增投影有效、遮挡拒绝、深度边缘拒绝计数。被拒点保留 XYZ、RGB=0、alpha=0。`run_bright.sh` 增加对应环境开关并记录实际配置。
- 固定集位姿探针（`/tmp/color_pose_fixed_probe.py`，结果在各 r1 run 的 `*_color_pose_fixed_probe.json`）：lambda=0.01 时 Bright 训练中位残差 **3.717→3.192 px**，留出 **3.687→3.836 px**，仅 13/34 帧留出改善；Retail 训练 **2.749→2.644 px**，留出 **2.764→2.933 px**，仅 17/61 帧改善。三种阻尼方向一致，按计划**停止逐帧位姿修正和地图锚定接入**，未改任何位姿代码。
- Bright 完整 run `color_opt_bright_full_bilin_occ_r1`：660 帧、14,665,863 点、着色 **8,878,400**（60.54%）；投影有效 8,896,566，遮挡拒绝 4,517，深度边缘拒绝 13,649，合计占有效投影 **0.204%**。主 PCD SHA-256 `068de5abcc754be80f2d93dec7978d6128bf8801a44a373ef5c845ac49929ba5`；alpha 视图 SHA-256 `02781ef51a6fd7ff938da1038454b4c86d2955fc522f15705fa813dd035593af`。
- Retail 完整 run `color_opt_retail_full_bilin_occ_r1`：1,348 帧、28,606,587 点、着色 **18,219,007**（63.69%）；投影有效 18,395,164，遮挡拒绝 23,559，深度边缘拒绝 152,598，合计占有效投影 **0.958%**。第 436 帧 offset 修复记录与 r1 一致。主 PCD SHA-256 `795d5e7f9cce915497415ad2e2e474f932c719dcf998aff91e1274bcbea82654`；alpha 视图 SHA-256 `00dd62f0143ed03688acbe54581acdca02c43d071f95436e238dd3406439937e`。
- 两个完整 run 的 `run_audit.json` 均为 **PASS**；alpha 视图重开验证全部 alpha=255、载荷精确、XYZ 有限。与 r1 逐记录比较：**TUM 逐字节相同、43,272,450 条点记录 XYZ 全部相同**，仅 RGB/alpha 改变；因此不能称为轨迹或几何精度提升。
- 相对 r1，Bright 新增无效着色 14,428 点，Retail 159,127 点；两版均有效的点中，RGB 最大通道差 P50 分别为 0/1、P99 为 15/32，说明插值确实改变了边缘颜色，但没有独立的颜色真值证明“更准”。汇总：`/home/ywj/slam_data/output/b_lite_20261214/color_optimization_summary.json`、`color_opt_geometry_comparison.json`、`color_opt_rgb_transitions.json`。
- 最终安装 app SHA-256 `46ace53af8221c0e32cc31d46d3dd132ae22795cab34b02042d10e5ea0f3b2eb`；完整回放后仅测试断言修正，在线 app/采样头未再变化。

### 2026-12-16～17 全量验证、历史对齐调查与当前裁决

**正式全量彩色输出已保留。** 实验根为
`/home/ywj/slam_data/output/b_lite_20261214/full_validation_20261215`，
WSL 入口指向 `/mnt/c/Users/ypat/bma_workspaces/b_lite_full_validation_20261215`。
`color_full_20261216/` 的 Bright/Retail 正式 photo r1 回放分别为 660/1348 个扫描、
**14,665,863/28,606,587** 点；alpha=255 为 **8,878,493/18,219,111**，
alpha=0 为 **5,787,370/10,387,476**，无其他 alpha、无非有限 XYZ。
两者与正式 run 的 TUM 全序列相等、全部 XYZ/RGBA 逐点相等；没有体素降采样、
空间合并或去重。预览绘图的 stride/网格只用于显示或统计，不改写 PCD。
`split.rgb_voxel_size=0`，跨帧重复投影点和 alpha=0 的 XYZ 均保留。

**完整三臂与 NTU 真值结论。** Bright/Retail 各 6 个正式 run、NTU 3 个，共 15/15
通过完整性审计；同臂重复 TUM 位置差为 0，说明这是确定性重复而非独立统计方差。
NTU `eee_03` 严格闭 GT bracket 口径为 1380 个关联样本、1653 个估计位姿，
覆盖约 83.48%，评估区间 150.685 s；位置 ATE RMSE：
off **10.049661 m**、geometry **10.049520 m**、photo **10.048564 m**。
差异仅约毫米级，且该序列误差和覆盖限制很大，不能宣称视觉带来显著精度收益。
NTU 无姿态真值，不计算姿态 ATE；SE(3) 位置对齐 ATE 也不是无对齐漂移。
B4 裁决仍为 `NO_GO_NO_NEW_GATE_OR_WEIGHT_CHANGE`：Bright/NTU 覆盖稀疏，
Retail 虽覆盖广，但信息投影、矩阵能量和实际独立精度不能证明应新增退化门控或调权。

**历史位姿/点云归因取得的证据。** Bright 新增逐扫描证据 run
`history_patch_20261216/bright_body_evidence_v1/bright_photo_body_r1`，
其 TUM 与正式 Bright 彩色 run 逐字节相同，14,665,863 点 XYZ/RGBA 完全相同，
660 个扫描偏移与 PCD 匹配，抽样缓存 XYZ 完全一致，可用于扫描级归因。
Retail 对应证据为 `evidence_replay_20261216/body/retail_photo_body_full_r1`。
这些目录名中的 `body` 可能表示已保存的 `point.world`，不得仅凭目录名当成原始 body；
只有通过偏移、抽样和坐标语义核验的缓存才能用于重建。

- Retail 原始 `/livox/lidar` 全量 1355 条、32,520,000 点的时间戳
  `negative_steps=0`，不支持“原始点时间非单调导致单向 IMU 区间游标走错”的主因假设。
- `old_host_R_colmajor/old_host_p` 与同扫描时间 TUM 基本一致：Bright 旋转差中位约
  0.00010°、Retail 约 0.00087°，平移在 CSV float 精度内为 0。
  但 dense 线程还会再应用一次 LIO delta，因此不能把 PCD 简单解释为
  “TUM 直接变换 body 点”，也不能把 TUM 当作逐点重去畸变公式的完整记录。
- 视觉 before/after 修正量：Bright 平移 P50/P90/max 约
  0.00198/0.00411/0.00841 m、旋转约 0.0906/0.1916/0.7357°；
  Retail 平移约 0.00230/0.00537/0.01243 m、旋转约 0.0915/0.1716/0.4258°。
  将 `T_after·T_before⁻¹` 正向作用到扫描后，Bright 同格法向 std 中位
  5.41→5.61 mm，未改善；Retail 白色字标也没有实质改善。
- photo 相对 off 的同序号世界点位移中位/P90：Bright 约 0.0189/0.0353 m，
  Retail 约 0.0144/0.0339 m；对应轨迹差不是 ATE。视觉有厘米级影响，
  但不能据此认定它就是主地图分层的唯一或主要原因。
- Bright 主屏扫描内 10 cm 格 std 中位/P90 约 3.31/5.71 mm，
  跨扫描同格中位 std 约 5.41 mm；约 86.5% 区域点位于 `|dn|<15 cm`，
  约 13.3% 是法向后方约 1.5 m 的其他结构，不应全部算作同一墙面的连续漂移层。
- 全量邻域外推平面代理指标：Bright 中位/P90 为 0.87/2.41 cm、>6 cm 占 0.18%；
  Retail 为 1.03/2.87 cm、0.56%；FL2 参考为 0.86/2.72 cm、0.45%。
  三者局部几何量级接近，但该指标不能排除缓慢全局弯曲、绝对漂移或颜色错位。
- 同尺度颜色椒盐指标为 FL2 5.49%、Bright B-Lite 13.60%、Retail B-Lite 33.58%。
  这是颜色/边缘一致性指标，不是彩色真值精度。

**历史 BA 不能作为已验证修复。** 离线轨迹留出实验
`ba_bk_fixedlm_trackholdout_v3` 使用 1800 tracks、184 keyframes、33,734 observations；
80 次 nfev 后仍未完全收敛，robust cost 约 122035.8→93652.0。
未见轨迹重投影中位约 2.6985→2.4381 px（改善约 9.65%），P90 约
4.8253→4.1216 px；位姿修正中位约 0.131°/1.61 cm。
但把修正应用到 Retail 招牌 500–1050 扫描后，白色字标 10 cm 格的深度
P10–90 range 中位 **2.23→3.47 cm**，跨扫描帧中位 std **9.11→15.54 mm**。
因此它通过了“未见轨迹重投影下降”这一局部检查，却没有通过地图几何检查，
**不得上线或宣称已把散乱点云拉回正确位姿**。优化未完全收敛，也不能据此证明
所有历史 BA 必然无效；只能否定当前模型、数据和这组实现作为可用修复。
早期 `ba_bk_fixedlm_v2` 的整帧留出中位误差比 0.9742，同样不是充分泛化证据。

**FL2 位姿替换与 IMU 对照的边界。** 此前 `fl2_pose_upper_bound.py --absolute-poses`
确实刚性移动了扫描 XYZ，而非只改 TUM；Retail 白色字标法向 std 约
1.90→1.85 cm，基本无改善。全段刚性对齐后 LIO/FL2 位姿差平移 P50/P90 约
3.65/5.55 cm、旋转约 0.239/0.336°，未见米级全局分叉；FL2 不是独立真值。
短窗 `/lio/imu/odom` 记录有 5249 条、290 个有效扫描时刻比较，
与 TUM 平移差中位/P90 约 2.33/6.44 mm、旋转约 0.107/0.249°，
但只覆盖序列开头约 30 s，且不保证等于 `Propagation_Undistort()` 的
`propagate_states_`。招牌 tracks 与该窗口无重叠，不能用这组短窗证明招牌时段的
精确 pose basis，也不能用误差极大的 `tracks_probe300` 下结论。

**显示问题已单独确认。** 用户截图中的大量黑点包含 alpha=0、RGB=(0,0,0) 的未着色点；
常见查看器忽略 alpha 后会显示为黑色。`render_alpha_display_comparison.py`
只在诊断绘图时跳过 alpha=0，不筛选、不删除、不重写 PCD。
隐藏 alpha=0 后画面更干净，但 Retail 白色字标边缘仍有毛边，因此 alpha 不是全部原因。
当前可交付的显示建议仍是使用既有 `export_rgb255_view.py` 生成单独的 alpha=255 视图，
同时保留原始全量 PCD；它不是位姿或颜色对齐修复。

**下一步门槛。** 若继续历史对齐，先在隔离诊断 app 中通过
`currentPropagationStates()` 取得招牌时段逐帧传播状态，或记录覆盖完整招牌区段的
IMU odom 并验证时间/位姿语义；使用已筛选的 `tracks_bk500_1050_worldfix`。
任何新 BA/历史 patch 必须同时满足：未见轨迹重投影改善、回扫描后法向分层下降、
颜色重投影与覆盖不退化。若转向颜色链，应在**同一份 XYZ**上分别验证固定绝对深度容差、
小邻域深度一致性/边缘拒绝和曝光归一化，保持点数、顺序和几何不变，
只有颜色椒盐、同格 RGB 离散度与有效覆盖同时改善才考虑在线修改。
截至本次提交，没有新的在线位姿修复或颜色修复通过这些门槛；正式结果仍是上述全量原始 PCD。

**2026-12-17 可构建性验证。** 从外层 `963bd56` 的隔离工作树出发，Super-LIO 以
`0a32508` 为基线应用本目录对应的冻结 B 接口补丁，并提交为
`adb7aff01d61baa0a32099e6e4eb755302a8f548`（子模块分支
`b-lite-progress-20261217`）。加载 `livox_ros_driver2` 后 Release 构建成功，
B-Lite CTest **10/10** 通过；另有 NTU/评估器 11 项、Patch 可视化 14 项、
PCD 视图导出 7 项通过。记录见
`b-lite-full-validation-20261215/replay/build_verification_20261217.json`。
这只是源码构建与单元测试，**没有重跑 Bright/Retail/NTU**；新 `liblio.so` 哈希
不替代正式冻结库和原 run 的证据。
