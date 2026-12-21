# FL2 参照的点云着色精度交叉对比与 A 内部优化 - 需求规格

## Overview

- **Summary**: 以原生/已保存 FL2 彩色结果为参照，利用统一 A/B/C/D 接口已产生的轨迹、帧和因子数据，先建立可复现的着色质量评价与固定观测集对照，再在 A 及共享 `pointcloud_colorizer` 内做单变量优化。
- **Purpose**: 把“因子 applied 很多”“轨迹有修正”与“点云颜色更贴合、文字更清楚、跨帧错色更少”区分开；优先验证已有证据指向的图像时刻高频旋转/后验姿态噪声，而不是重复已证伪的体素平均、空间平滑或盲目调权重。
- **Target Users**: 从事 FL2/Super-LIVO 彩色建图、视觉定位与离线质量评估的研究者和实验人员。

## Goals

1. 盘点并复用现有 Bright/Retail 彩色 PCD、逐帧点、图像、TUM、相机位姿、trace 和 FL2 参照，明确每组实际覆盖与可比性。
2. 建立同一评价口径：跨帧图像重投影误差、三维地标/体素颜色一致性、文字/墙面局部指标、有效着色覆盖与失败计数；轨迹只作守门，不作着色精度替代。
3. 在固定输入观测集上比较 FL2、A 基准和可选 B 结果，尽可能隔离轨迹、点云、图像时刻、外参、遮挡与累积策略。
4. 验证并完善 A 已有的默认关闭 `color.feature_pose_refine`：只影响取色相机位姿，不污染 LIO/ESKF/TUM，失败时回退 LIO。
5. 若固定集证明瓶颈在共享采样、遮挡、深度或质量门控，再对 `pointcloud_colorizer` 做最小单变量修复；否则不扩大修改面。
6. 对有效、无效和负收益方案都保留可复核证据与停止条件，不承诺超过 FL2 或改善 ATE/重影。

## Non-Goals

- A 优化阶段不修改 D `ws_src`、FL2 LIO/VIO、Super-LIO/ESKF、消息定义或统一 factor schema。用户追加“FL2 LIO + A 图像修正并输出彩色 PCD”后，仅允许修改 D 侧 A 独立导出器的彩色输入/完整 A 参数加载；不得修改 FL2/Super-LIO 算法、消息定义或统一 factor schema。若确认必须改后端，另开授权与回归。
- 不做回环、全局 BA、位姿图优化、三维地图形变或跨时刻点云拖动。
- 不重新实施已证伪的空间/时间体素颜色平均、固定像素偏移、统一外参大改、通用 6DoF 逐帧光度对齐或无依据的多组权重扫描。
- 不把官方 FL2 轨迹当真值，不做无真值 ATE 排名，不把一次在线重跑的绝对差异当算法收益。
- 不并行启动竞争同一 bag/domain/CPU/输出目录的实验，不清理其他 agent 的 FL2 进程，不使用全局 `pkill`。
- 不覆盖统一交叉实验的 `/tmp` 结果、既有 A/B 结果或其他 agent 正在写入的目录。

## Background & Context

- 统一矩阵已完成 Super/FL2 × none/A/B/C/VIO 的真实因子通路，但多数输出只有 trace/TUM，没有最终彩色 PCD，不能直接据此评价着色。
- Bright `debug-frame-projection-error.md` 的证据：固定时间偏移不是主因，10 Hz 后验姿态在图像时刻与 200 Hz 姿态旋转差中位 0.123°；仅优化目标相机小旋转可把相邻图像对应点预测误差从约 2–3.5 px 降到 0.27–0.34 px。仍不能把全部误差唯一归因于轨迹。
- Bright `debug-single-multi-color.md`：同帧回投约 0.45–0.49 px，跨帧重投影存在随帧变化误差；文字 1 cm 体素亮/蓝翻转率为 31.9%，纯蓝对照为 0%；多帧累积会扩散并填平孔洞。
- A 已有 `refineTexturePose()`、独立 `cam_pose_cache_`、`color.feature_pose_refine` 和旋转优先/平移固定的实现；默认 false。旧 visual-debug `texture_refine` 日志中存在大量高残差、顶到限幅和拒绝，不能直接视为已验证有效的生产方案。
- `pointcloud_colorizer` 提供图像同步、位姿插值、投影、遮挡和 RGB 质量赋值；A/B 共用。任何共享改动必须同时回归 B 的编译与至少一个合成/短窗用例。
- 用户已明确选择：首轮优化范围为 **A 及共享着色层，B 做回归，不改定位后端**；场景为 **Bright + Retail**。

## Functional Requirements

- **FR-1 数据清单与可比性**: 为每个候选结果记录场景、bag/时间窗、PCD/逐帧点/图像/位姿是否存在、坐标系、T_wl/T_wc 口径、标定与图像 offset、代码/配置来源和缺失项。不可比数据不得放入同一排名。
- **FR-2 可重复评价工具**: 在 A 包 `tools/` 或既有实验脚本目录新增/整理只读评价入口，支持 PCD 与已有逐帧诊断；输出 JSON/CSV 和必要的代表视角图。脚本不得修改输入 PCD 或历史结果。
- **FR-3 跨帧几何/颜色指标**: 至少计算可获得的相邻帧或共视地标重投影误差、鲁棒分位数、有效对应数、修正前后对比；对文字 ROI 计算亮/蓝颜色翻转或局部对比度/孔洞保持等代理指标。
- **FR-4 固定观测集对照**: 尽可能从既有逐帧点、原图和 T_wc/T_wl 离线重放取色；固定同一批点、图像、位姿与像素参数，仅改变一个着色变量。若缺少逐帧数据，明确降级为最终 PCD 指标，不伪装成严格消融。
- **FR-5 A 相机位姿实验层**: 检查 `color.feature_pose_refine` 的实际生效路径、深度来源、训练/留出划分、限幅、拒绝和缓存回退；增加可审计的接受/拒绝/修正量/留出误差统计。默认仍关闭，不改变 LIO/ESKF/odom/TUM。
- **FR-6 共享着色单变量优化**: 仅在证据支持时调整遮挡、深度边缘、质量门控、原图/去畸变采样、颜色选择或位姿插值；每项独立开关和回归，不混合多个未经验证的变化。
- **FR-7 在线短窗复核**: 对离线显示收益且无轨迹副作用的候选，分别在 Bright/Retail 短窗以相同速率、CPU、标定和独立 domain/OUT 重跑 baseline 与候选；保存实际参数 SHA、节点退出状态、PCD、TUM 和诊断。
- **FR-8 轨迹与副作用守门**: 比较同轮 LIO/visual TUM、inject/reinject/ESKF 计数和异常日志；着色实验不得改变定位轨迹。若出现 NaN、位姿跳变、丢帧或颜色覆盖显著下降，停止该分支。
- **FR-9 结果分级**: 将结果分为“严格固定集改善”“仅最终 PCD 代理改善”“在线冒烟通过”“无收益/负收益/证据不足”，不得混用证据等级。
- **FR-10 FL2 LIO + A 反向组合**: 在关闭 FL2 VIO 时，以 FL2 LIO `T_wl` 和 `body_cloud` 驱动 A 彩色管线并保存 XYZRGB PCD；A 视觉更新/因子导出与 FL2 回注必须可独立审计，默认因子无效时如实记录，不得用计数代替画质结论。

## Non-Functional Requirements

- **NFR-1 最小侵入**: 优先新增独立工具、测试和 A 内开关；不整文件格式化，不回滚其他 agent 修改，不提交 Git。共享 colorizer 的默认行为在未显式开启新选项时保持不变。
- **NFR-2 可复现性**: 每个实验有原子新建的输出目录、manifest、命令、配置/代码哈希、输入数据路径、随机种子和指标 JSON；不覆盖旧结果。
- **NFR-3 数值与覆盖安全**: NaN/Inf、错误外参、深度缺失、位姿不连续、对应点不足时 fail-closed；不得为降低误差而放宽到错误跟踪或大面积丢色。
- **NFR-4 运行隔离**: 默认串行实验，使用独立 ROS_DOMAIN_ID（≤232）和本轮进程组；启动前检查 CPU/现有节点，不干扰其他 agent 的长任务。
- **NFR-5 性能可测**: 记录特征跟踪、深度关联、位姿求解、投影/取色和排队耗时；若候选显著增加丢帧或内存，即使局部指标改善也不能直接建议默认开启。
- **NFR-6 可验证性**: 关键数学/缓存/回退路径有合成测试；评价脚本在小型已知输入上验证坐标和颜色读取，不依赖可视化人工操作才能产生数值结果。

## Constraints

- **Technical**: ROS 2 Humble、C++17、Eigen/OpenCV/PCL、Python numpy/scipy；Release 构建，限制并行度，避免 WSL 内存压力。
- **Workspace**: 根仓库和 D/A/B 均有其他未提交改动；不得用 `git checkout`、全量格式化或删除目录来“清理”。D `ws_src` 未跟踪，历史基线不可由 Git 证明。
- **Data**: Bright/Retail 无可靠真值；FL2 结果是参照而非 ground truth。统一矩阵多数无彩色 PCD，不能假设所有组合都可做出图对比。
- **Runtime**: 当前可能有其他 agent 的 FL2 长任务；启动前重新检查 domain/CPU。`/tmp` 结果可能被清理，重要汇总应复制到本 spec 的 evidence 或 A 包指定结果目录。
- **Scope**: 用户已选择 A+共享 colorizer，B 回归，不改定位后端。

## Assumptions

- Bright 的文字 ROI 和既有 SIFT/重投影诊断可复用；Retail 可用墙面/商铺边缘和颜色一致性作为辅助，但没有同样可靠的小字 ROI。
- 已有 A 逐帧彩色 PCD/日志足以做至少一次基线分析；若不能恢复原图与位姿，则先补一个短窗诊断运行，而不是声称完成固定集消融。
- FL2 已有 `bright_fl2_map.pcd` 和 `fl2_vio30` 结果可作外观/覆盖参照；其运行窗口、轨迹和点密度可能不同，只做同 ROI、同指标的受限比较。
- 200 Hz `/lio/imu/odom` 或高频传播状态在部分旧Bright数据中存在；Retail 是否有同记录需核实。若没有，不能把高频位姿直接当成可用输入。

## Acceptance Criteria

### AC-1: 数据与评价口径可复核
- **Type**: `rule`
- **Given**: 现有 FL2/A/B/统一矩阵结果和原始 bag。
- **When**: 生成数据清单与评价结果。
- **Then**: 每个引用的 PCD/TUM/ trace/图像/位姿均有绝对路径、存在性、时间窗和可比性标记；指标可由保存的脚本与 JSON 重算。
- **Pass Condition**: 至少覆盖 Bright FL2 与 A、Retail FL2（若存在）与 A；明确缺失的逐帧/位姿数据，不把不可比组排成精确优劣。
- **Evidence**: 数据清单、评价命令、JSON/CSV、代表 ROI 图和独立抽查。

### AC-2: 着色精度指标有效且不会被覆盖率作弊
- **Type**: `rule`
- **Given**: 已知投影/颜色的小合成样例和真实文字/墙面 ROI。
- **When**: 运行评价脚本。
- **Then**: 正确解析 PCD RGB 与坐标；同帧/已知零误差输入接近 0 px；同时报告有效点数、覆盖、对应数和分位数，而非只报平均误差。
- **Pass Condition**: 合成自检通过；真实数据至少输出跨帧重投影或颜色翻转中的一项主指标及覆盖分母，纯蓝/平面控制区可作对照。
- **Evidence**: 测试/自检输出、指标 JSON、ROI 与覆盖统计。

### AC-3: 固定集交叉对比隔离主要变量
- **Type**: `rubric`
- **Dimension**: 对照实验的变量控制与证据等级
- **Scale**: 1–5
- **Anchors**: 1 = 只比较不同在线 run 的最终截图；3 = 使用同 ROI 和已有 PCD 指标，但输入观测不完全一致；5 = 固定点/图/位姿，单变量重放，报告覆盖、失败与时间窗，并明确离线代理与在线差异。
- **Pass Threshold**: >=4；若客观数据不足以达到 4，必须标为 blocked/证据不足，不能用在线计数补齐。
- **Evidence**: 对照表、离线 manifest、脚本版本和差异说明。

### AC-4: A 独立相机位姿优化安全且可判定
- **Type**: `rule`
- **Given**: 同一图像帧的 LIO 基准位姿、有效特征/深度和错误/不足观测。
- **When**: 启用 `color.feature_pose_refine`。
- **Then**: 求解只写独立相机/取色缓存；训练/留出、限幅、NaN 和拒绝回退有计数；无修正时 LIO 位姿可用于着色；LIO/ESKF/odom/TUM 不被该层修改。
- **Pass Condition**: 合成或录制帧验证接受/拒绝/回退；同轮轨迹差为 0 或处于既有录数量化噪声内；默认配置仍 false。
- **Evidence**: 单元/离线测试、诊断 CSV、轨迹对比、参数与代码审查。

### AC-5: 着色质量改善或形成可复核负结果
- **Type**: `rubric`
- **Dimension**: 相对 A 基准和 FL2 参照的实际着色质量变化
- **Scale**: 1–5
- **Anchors**: 1 = 指标恶化/大量丢色且无有效结论；3 = 局部重投影或颜色一致性改善但覆盖/场景不稳定，或没有净收益但定位问题被明确排除；5 = 在不显著降低覆盖和不改变轨迹的前提下，Bright 主指标有可重复改善，Retail 至少一个共视/颜色指标同向或明确场景限制，并有代表图像支持。
- **Pass Threshold**: >=4 才能建议默认开启或继续扩大；若为负结果，必须保留数据、说明停止的分支和原因，不能宣称优化成功。
- **Evidence**: baseline/candidate 同口径 JSON、重复样本、代表渲染、覆盖/耗时和在线短窗结果。

### AC-6: 共享层回归与交付边界
- **Type**: `rule`
- **Given**: 最终 A/共享 colorizer 改动。
- **When**: 执行 Release 构建、相关测试和 B 回归。
- **Then**: A app/combo 与 colorizer 构建通过；若改共享层，B 至少编译并通过一个既有着色/投影测试或短窗冒烟；默认行为不变。
- **Pass Condition**: 命令、退出码和日志完整；无未说明的 D/FL2/Super-LIO 源码修改、无全局清理、无旧结果覆盖。
- **Evidence**: 构建/测试日志、变更文件清单、独立 Review 和最终 results。

### AC-7: FL2 LIO + A 反向组合可复现且结论不越界
- **Type**: `rule`
- **Given**: Retail 短窗、FL2 LIO、停用 FL2 VIO、A exporter 彩色模式和独立输出目录。
- **When**: 分别运行只出图、默认因子通路和明确标记的诊断注入/对照，并在 SIGINT 后检查输出。
- **Then**: PCD 含有限 XYZ 与非空 RGB，点数与 A 最终统计一致；保存 TUM、生效参数和桥接计数；默认配置 0 因子与诊断配置实际 applied 分开记录；FL2 退出异常、非配对评价和缺失 trace 明确披露。
- **Pass Condition**: 至少一组只出图和一组实际因子注入均有可复核证据；不得把 applied 数解释为画质改善，不得做无真值 ATE 或严格同点集排名。
- **Evidence**: `/home/ywj/slam_data/output/fl2_color_accuracy_opt/spec_evidence/fl2_a_reverse_color.json`、`fl2_a_color/runs/` 各 run 的 nodes.log/overrides/PCD/TUM、`color_accuracy_raw_full.json`、`build_logs/` 与 `fl2_a_color/verify_adapter.log`。

## Open Questions

- [ ] 现有 Bright 逐帧点、原图和完整 T_wc 是否仍完整？若不完整，使用哪个短窗补采集？
- [ ] Retail 是否存在可用于图像时刻的高频 IMU odom？若没有，先验证 feature-pose 图像修正，不假设高频传播可用。
- [ ] FL2 Retail 彩色 PCD 是否存在？若不存在，是否值得在后续单独跑一次原生 FL2 出图作为参照；该运行可能较慢且有 SIGINT 段错误。
- [ ] 统一接口的 A 因子/轨迹数据是否能直接复用于固定着色集？若只有 trace 而无图像/点快照，则只用于选择候选，不用于画质排名。
