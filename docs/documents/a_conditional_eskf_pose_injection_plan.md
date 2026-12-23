# A 条件式视觉位姿 ESKF 注入实施计划

## 仓库调研结论

1. A 已有可运行的注入链路：`VisualPipeline` 在视觉更新接受后生成
   `T_delta=T_wl_out*T_wl_solve^-1`，`visual_a_app.cpp::ExternalObserve()`
   通过 `EskfPoseObservation` 固定目标位姿并调用 `UpdateObserve()`。
   数学与重复迭代测试已存在，当前默认 `update.enable=false`、
   `update.reinject=false`、`inject=false`。
2. 当前注入噪声固定为旋转 `0.1°`、位置 `5 mm`，与视觉更新内部的
   各向异性 LIO 先验不一致：健康方向约 `5 mm`，退化方向可放宽至 `1 m`。
   固定的小噪声会把已经包含 LIO 先验的视觉结果再次作为独立绝对观测强压回 ESKF。
3. `ExternalObserve()` 在 Super-LIO 的 `checkPoseTrust()` 前后各调用一次。
   A 用 `frame_num_` 去重，实际第一次（信任裁决前）就可能消费并注入。
   因此“只在 Trust 后纠正”的安全语义目前没有实现。
4. 现有 `VisualNavigationSafety` 已有连续失败、视觉超时、恢复斜坡、跳变/速率/
   累计限幅、holdout 等接口，但只在视觉更新路径中使用，尚未形成 ESKF 注入的
   完整准入/冻结/回退策略。`PoseCorrectionHistory` 可用于迟到图像的历史修正插值，
   但不能把旧目标当新的绝对位姿重复注入。
5. 本轮 Retail 的 `photo_refine/photo_map_anchor` 改善的是取色相机位姿；
   `photo_map_geometry=false` 明确保持 LIO XYZ。它们不是独立的 ESKF 位姿观测，
   不得直接把 `T_wc_img` 或地图光度增量灌入滤波器。
6. A0/A1 短窗中视觉接受约 189–205/319 帧，但几何残差与 base 同量级；
   尚无完整序列、重复回放、独立真值或新视角 holdout 证明注入的净收益。
7. 宿主已提供 `GetCovDiagPV()`、`GetCovDiagRot()`、`NeedConverge()`，
   也有 B 使用的迭代内 6D 因子接口。A 当前未使用迭代内特征因子；
   本计划先评估低频位姿观测，不直接搬用 B 的参数和整套实现。

## 目标与非目标

**目标**：在 LIO 明显退化、视觉约束独立可信且时间/坐标/协方差均有效时，
允许有限信息的位姿修正进入 ESKF；正常状态下不干扰 LIO，异常时快速旁路并冻结地图。

**非目标**：

- 不把取色/曝光/地图灰度残差直接写入 ESKF；
- 不调整 LIO 点云配准、deskew、外参或图像时间偏移；
- 不同时放宽深度、KLT、RMSE、条件数、max-age 等门限；
- 不在无真值情况下宣称绝对 ATE 或绝对几何精度；
- 不默认启用注入，不提交/回退无关工作区改动。

## 文件与模块

- `solution_a_lightweight/super_livo_visual_a/include/super_livo_visual_a/app/visual_pipeline_options.hpp`
  与 `config/visual_a_params.yaml`：新增独立的 `update.esfk_policy.*`
  （或等价 `inject.policy.*`）配置，默认 `shadow` 且不改变旧行为。
- `.../include/.../pipeline/visual_pipeline.hpp`、`src/pipeline/visual_pipeline.cpp`：
  输出注入候选的完整质量快照、修正前后残差/退化方向、时间戳和拒绝原因；
  将“取色位姿”和“可注入位姿”严格分开；增加候选保留/过期机制。
- `.../src/app/visual_a_app.cpp`：实现 shadow、gated、active 三种模式；
  按 LIO 帧阶段选择信任裁决后的回调；注入前计算自适应噪声、信息上限和门控；
  记录 ESKF 协方差、`NeedConverge()`、更新前后位姿及实际状态增量。
- `.../include/.../navigation/visual_navigation_safety.hpp` 与 `src/navigation/...`：
  复用已有失败/恢复/限幅状态，必要时增加“ESKF 注入连续失败”和
  “注入后 Trust 恶化”独立计数，避免影响纯视觉取色策略。
- `.../test/test_eskf_pose_observation.cpp`、新增或扩展策略单元测试：
  坐标约定、固定目标、时间窗、 stale/future、重复帧、噪声/信息上限、
  退化方向放权、异常回退。
- 输出目录 `/home/ywj/slam_data/output/a_navigation_20261214/`：
  新增注入 trace、配对汇总、完整 PCD 与回放 manifest；不覆盖旧证据。

## 实施步骤

### 1. 冻结基线并补齐可观测性（不改控制行为）

- 记录当前 A/B 二进制哈希、参数、bag 时间范围、回放速率、域号、
  `enable_factors/use_factor_pose/inject/evaluate_only`。
- 为每次候选生成一行记录：`stamp/t_cloud`、LIO 位姿、视觉目标位姿、
  `dx` 六维量、track/inlier、RMSE、条件数、退化模式与方向、
  先验/后验协方差、holdout、导航状态、拒绝原因。
- 为每次实际 ESKF 更新记录：噪声六维、信息缩放、`NeedConverge()`、
  更新前后位姿/协方差、回调阶段（Trust 前/后）、耗时。
- 明确图像曝光时间到扫描尾时刻的相对运动补偿；只允许同一 LIO 帧消费一次，
  迟到目标必须有可靠历史插值，否则丢弃，不做匀速外推。

### 2. 增加纯离线/影子准入策略

默认 `inject.mode=shadow`：计算“若注入会怎样”，但不调用 ESKF 更新。
候选必须同时满足：

- 时间：`abs(host_time-target_stamp)` 在一个严格小窗口内，无未来时间、
  无插值缺口；迟到历史修正只作用于对应的历史状态，不能直接拉当前状态。
- 质量：track、有效约束、深度、RMSE、条件数均通过现有门限；
  新增独立 holdout/多视角一致性检查，而不是只看训练残差下降。
- 状态：ESKF 已初始化、`NeedConverge()==false`，无 LOST/Trust 拒绝/地图冻结，
  无大时间 gap，导航安全层处于允许状态。
- 增量：平移、旋转、速度、累计修正均在安全上限内；跳变/速率异常直接拒绝。
- 场景：仅在预先定义的“必要”条件下提高权限，例如 LIO 退化方向持续存在、
  视觉在该方向有独立约束且 holdout 通过。正常健康帧保持 LIO 主导。

### 3. 让噪声和信息上限与方向一致

- 不再对所有方向固定使用 `5 mm / 0.1°`。
- 以视觉更新实际使用的先验/后验信息为起点，至少按
  `sigma^2 = sigma_base^2 + sigma_depth/map^2 + sigma_time^2 + sigma_assoc^2`
  放大；退化方向使用与 `prior_pos_sigma` 一致的宽噪声，健康方向设置更保守的上限。
- 参考 B 的 `info_ratio` 思路，用当前 ESKF `P` 限制单帧最大信息量，
  但 A 的 `ratio`、噪声地板和退化增益必须由 A 的影子数据重新标定。
- 对同一 LIO 状态限制更新频率；连续相关视觉帧不得作为独立观测重复累积。
  每帧都记录实际缩放，不能只记录候选 dx。

### 4. 修正宿主回调阶段与失败回退

- 为 `ExternalObserve()` 增加明确的“Trust 前/后”阶段标识，或调整 Super-LIO
  只在信任裁决后调用；保持默认空实现和其他 solution 的行为不变。
- A 默认选择 Trust 后注入，避免视觉修正改变本帧 Trust/LOST 裁决。
  若实验需要 Trust 前注入，必须作为独立变体，并验证它不会掩盖真实 LIO 失效。
- 出现以下任一情况立即进入 `bypass`：视觉超时/队列断流、holdout 恶化、
  `NeedConverge`、更新后协方差异常、状态跳变、Trust 转为 SUSPECT/LOST、
  连续 N 次注入后残差或轨迹指标恶化。
- `bypass` 只关闭视觉 ESKF 观测；是否暂停 LIO 地图写入仍由原 Trust 策略决定。
  不自动重置 ESKF，不把失败修正反向注入。

### 5. 先做单元测试，再做短窗机制验证

- 扩展 `test_eskf_pose_observation`：目标固定、右扰动 Jacobian、
  重复迭代不重复施加增量、未来/过期时间、同帧双调用只消费一次。
- 新策略测试覆盖：缺 track、RMSE 差、条件数差、holdout 恶化、过期、
  大跳变、退化/健康方向噪声、协方差信息上限、连续失败 bypass 与恢复斜坡。
- 所有测试先在 `/tmp` 独立构建目录通过；不得因构建失败运行旧二进制。

### 6. 完整序列分级回放

固定同一二进制、同一 bag 0–140 s、`1.0×`、`ROS_DOMAIN_ID<=230`，
串行执行，至少两轮：

1. **M0**：`update.enable=false, inject=false` 的同二进制 LIO base；
2. **M1-shadow**：候选与噪声/拒绝 trace，不改变 ESKF；
3. **M2-gated weak**：仅在明确退化且 holdout 通过时，以保守信息上限注入；
4. **M3-always-low-weight**（仅当 M2 有效）：健康帧也允许低权重观测，
   用于判断“必要时才启用”是否优于持续弱融合；
5. **M4-reinject/late-history**（可选且独立）：只有 M2/M3 证明当前帧有效后，
   才测试迟到历史修正，不与其他变量同时打开。

每组保留完整 PCD，`split.rgb_voxel_size=0`、`pcd.median_voxel_size=0`、
`pcd.map_dedup_voxel=0`。校验声明/读取点数、16 B 载荷、有限 XYZ 和 RGB。

## 验证与接受标准

- **正确性**：单元测试通过；目标位姿、时间戳、外参、坐标系闭合；
  同帧双回调不重复注入；实际状态变化与记录的六维 dx/噪声一致。
- **安全性**：异常输入不产生非有限状态或大跳变；bypass 后 ESKF 与同二进制
  无注入路径的差异可解释；Trust/LOST 不被视觉注入掩盖。
- **轨迹与地图**：比较同一时间窗、匹配 sweep、相同覆盖下的轨迹、
  局部分层/平面残差、Trust/LOST、地图更新和覆盖率；报告中位数/P90/P95、
  最大修正、注入频率、拒绝原因和回放间波动。
- **视觉迁移**：除当前目标帧的 RGB 一致性外，增加未参与优化的 target/holdout
  视角和历史源扫描评价。训练残差下降不能单独作为注入成功证据。
- **重复性**：至少两轮完整序列方向一致；若 base 自身轨迹波动接近或大于收益，
  判为不确定，不采用。
- **上线门槛**：只有在“必要场景”出现可重复的净收益、无 Trust 掩盖/发散、
  无明显覆盖损失时，才把对应 gated 配置设为默认；否则保留 shadow 或关闭注入。

## 风险与处理

- **重复使用 LIO 先验/地图导致过度自信**：放大噪声、限制单帧和单位时间信息、
  降低相关帧频率，并报告方向信息增益。
- **错误视觉修正拉坏 ESKF/地图**：Trust 后注入、限幅、连续失败 bypass、
  保守恢复斜坡；不自动重置滤波器。
- **图像—扫描时间错位**：只接受可靠时间插值，使用已有相对运动补偿；
  禁止无依据匀速外推。
- **跨回放轨迹差异**：同二进制配对、两轮重复、共同时间窗和逐帧增量比较；
  不跨起播点复用世界坐标或冻结地图。
- **切向漂移不可观**：位姿观测只能约束已观测方向；若 holdout/几何指标无改善，
  记录为“位姿级观测不足”，再单独评审迭代内特征/表面因子，不强行加大权重。
- **工作区已有大量无关改动**：只编辑本计划列出的 A 文件、测试和输出脚本；
  不 stage、不 commit、不 revert 其他修改。
