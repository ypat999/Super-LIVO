# FL2 LIO × C 与 FL2 VIO 差距归因及参数验证 - 需求规格

## Overview

- **Summary**: 基于 D 最新修复，在 Retail_Street 同数据窗口运行 FL2 LIO + C
  `c-host-rays` 的参数对照，并与 FL2 proxy VIO 的位姿/光度更新路径比较；从
  时间配对、深度、跟踪、重投影、信息权重、状态更新和地图能力解释差距，再验证
  少量有证据支持的单变量改进。
- **Purpose**: 上一轮只证明 C 可产生少量真实 applied，不能解释为何有效因子少、
  修正小，也不能回答 C 与 FL2 VIO 的差距来自适配、深度还是前端/后端模型。
  本轮用当前代码和可对账证据替代旧结论。
- **Target Users**: D 组合层、C 视觉方案、FL2 拆分与点云着色研发人员。

## Goals

1. 在同一 Retail bag、标定、图像 offset 和明确窗口内复现 F0/C/FL2 VIO。
2. 通过参数对照区分“因子未导出”“到宿主过期”“图像位姿查询失败”“深度不足”
   “重投影离群”“信息/协方差导致修正过小”和“轨迹发散”。
3. 明确 C 稀疏 host-ray + 后验 pose6 与 FL2 VIO 光度前端、地图、19D 状态的
   能力差异；不把 applied 数或 PCD 点数当作精度。
4. 按用户选择扩大为分阶段单变量扫描：先跑四组基线，再运行预定义的 age、深度、
   信息、时间、pose gap 和 C 前端候选；最后对代表组做后段/重复复核。若需改代码，
   只做有证据的最小 D/C 接口修复且保留回退。
5. 每组保存日志、export/host trace、pre/post/VIO TUM、参数 hash 和彩色 PCD。

## Non-Goals

- 不扫描大参数网格，不在测试集上反复挑选最优值后宣称泛化。
- 不通过放宽残差、深度、NaN、协方差或更新安全门限制造 applied。
- 不把 C 独立 VIO 世界与宿主世界 Sim3 对齐后混为同一轨迹，不做无真值 ATE 排名。
- 不重写 C 的完整 VIO 后端，不把 proxy/cloud-proxy FL2 VIO 称为原生完整 FL2。
- 不回滚、暂存、提交其他 agent 的并发改动，不覆盖既有实验输出或共享 install。

## Background & Context

- 2026-12-07 的 FC_c3 在 75 s 播放窗口中只有 seq=33/37 两个 applied，最大平移
  修正约 4 mm；另有 3 个 rejected。FC_c1 证明错误的 Retail `split.T_il` 会使
  因子被拒，显式纠正后才出现 applied。
- D 后续新增 `factor_time_mode=image`：在曝光时刻历史位姿线性化，并通过
  `imageErrorFromHostPerturbation()` 将 H/b 传输到当前宿主状态；旧 `host`
  模式仍可作为单变量对照。宿主 debug CSV 已包含 lookup、stale/outlier、
  residual、H/b、variance、weight、dx 和 applied dp/dr。
- FL2 proxy VIO 消费同一 LioFrame，但执行自身直接法光度跟踪、稀疏地图和
  `processFrame()`，并发布 `proxy-photo19d` pose factor；它不是 C 的 host-ray
  固定世界点重投影，也不等同于拥有完整八叉树平面的原生 FL2 VIO。
- Retail 必须从 bag 起点给 C 初始化；`T_il=[0.04165,0.02326,-0.0284]`，
  scale=0.5，`img_time_offset=visual_img_time_offset=0.1`。C 的 LIO 深度是
  最近扫描和像素半径近似查询，不是完整遮挡重建。

## Functional Requirements

- **FR-1 可复现基线**: 记录当前 source hash、构建 overlay、实际参数、domain、
  CPU、bag 路径、起止 offset、速率和退出状态；拒绝覆盖已有输出。
- **FR-2 同窗口对照**: 至少运行 F0、当前 C image 模式、C legacy host 模式和
  FL2 proxy VIO；各组使用相同 bag 窗口、图像/标定和 LIO 配置。
- **FR-3 分层归因**: 分别统计 C 快照、future、published、depth hit/miss、
  宿主 received/stale/rejected/applied、lookup 状态、used/outlier、残差、
  信息/权重、dx/applied 和轨迹稳定性；缺失值标 null，不填 0。
- **FR-4 分阶段扩展扫描**: 基线后运行预定义单变量矩阵：age 0.5 s、深度半径
  8 px、信息尺度 3、图像 offset 0.05/0.15 s、pose gap 0.5 s、C 最大活跃点
  1800、C 关键帧最小光流 8 px；每组只改一个主要变量。可依据基线拒绝计数跳过
  明显不适用项或追加一个同方向档位，但不得无界组合扫描；若出现发散/严重掉覆盖
  立即停止该方向。
- **FR-5 独立复核**: 对最佳候选或明确的负结果，用更长运行的后段复核；报告
  实际覆盖区间，避免把不同处理时延/窗口的结果直接比较。
- **FR-6 彩色地图**: F0/C 组使用 color-only RGB 消费者，FL2 VIO 组使用其自身
  RGB 累积；保存并校验 binary PCD 的 xyz/rgb。PCD 点数和颜色均值只作覆盖诊断。
- **FR-7 改进闭环**: 若发现明确的适配 bug，可做最小修复、添加回归测试并重跑
  受影响组；若没有安全有效的参数改进，保留负结果和优先级建议，不强行改代码。

## Non-Functional Requirements

- **NFR-1 隔离**: 独立 build/install 与输出目录，独立 ROS domain，不覆盖其他
  agent 的构建；只清理本脚本启动的进程组，不全局 pkill。
- **NFR-2 可审计**: 每组参数和源码 hash、命令、日志、trace、TUM、PCD 校验齐全；
  总结可由脚本重算。
- **NFR-3 统计诚实**: 以因子/scan 为样本报告数量和分布，不仅给均值；小样本
  明确标注，不把数百万像素当独立样本。
- **NFR-4 最小侵入**: 优先实验配置和 D 适配层；任何 C 改动须有直接失败证据、
  单元测试和回退路径，不改 A/B 主算法。
- **NFR-5 资源可行**: WSL CPU 0–13，限制并行编译与回放 CPU；长任务后台运行，
  不重复启动同一实验。

## Constraints

- ROS 2 Humble、FL2 19D、Super-LIO 18D、C 独立 VIO 世界与宿主世界分离。
- 无真值；官方 FL2 轨迹/地图也只能作参考，不能做跨世界系 ATE 排名。
- 回放处理速度可能慢于 bag，`timeout` 是播放窗口而非实际处理覆盖；必须用 TUM/
  trace 的首末时间确定实际窗口。
- FL2 LIO SIGINT 退出段错误与 RGB 节点干净退出、PCD 写盘分别记录。
- 当前工作树存在并发修改，实验前重新核对源码和接口，不凭旧行号或旧 hash。

## Assumptions

- Retail bag、图像、标定和现有 D/C 依赖可用；从 0 s 起播可满足 C 初始化。
- 90 s 调参窗口足以产生若干 C 因子，但不足以证明全序列泛化。
- FL2 proxy VIO 可在当前 LioFrame 上运行；若因地图/状态接口阻塞，保存具体
  阻塞并改用已存在的原生 FL2 参考结果作有限对照，不冒充同窗口运行。

## Acceptance Criteria

### AC-1: 基线与参数矩阵可复现

- **Type**: `rule`
- **Given**: 当前 D 源码和独立 overlay。
- **When**: 按记录的命令运行 F0/C image/C host/FL2 VIO 及最多三个调参组。
- **Then**: 每组有唯一目录、实际参数/hash、manifest、节点退出状态和实际轨迹
  覆盖区间；未运行或 blocked 组有明确原因。
- **Pass Condition**: 至少完成 F0、C image、C host 和 FL2 VIO 的启动/接线检查，
  其中 C image 与 VIO 有真实处理计数；所有完成组可从 manifest 重跑。
- **Evidence**: 构建测试日志、manifest、nodes.log、run_summary.json。

### AC-2: C 与 FL2 VIO 的差距有分层证据

- **Type**: `rule`
- **Given**: 同窗口的 C export/host debug 与 FL2 VIO 日志/轨迹。
- **When**: 对齐快照、因子、LIO 帧和图像时刻。
- **Then**: 能指出主要损失发生在导出、时效、深度、几何重投影、信息更新或
  轨迹稳定性中的哪一层，并给出对应计数/分布；同时说明地图和状态维度差异。
- **Pass Condition**: 至少一条真实 C 因子的完整链路可对账，且有 FL2 VIO 的
  processed/pose/point 证据；不能只用 applied 总数或主观截图。
- **Evidence**: c_export_trace、factor_trace、factor_debug、VIO 统计、对比 JSON。

### AC-3: 参数矩阵得到可比较的改进或负结果

- **Type**: `rule`
- **Given**: 基线识别出的首要瓶颈。
- **When**: 最多改变一个主要变量进行验证。
- **Then**: 报告每个已运行变量对导出/接受/残差/修正/轨迹和 PCD 覆盖的影响；
  若修改代码，相关测试和构建通过且默认回退明确。
- **Pass Condition**: 完成预定义矩阵中至少 6 个附加单变量组，或因明确的环境/
  发散阻塞记录未运行原因；与 C base 对比后给出停止继续盲调的依据和下一项
  架构级建议，不把多组中最好的偶然结果直接称为泛化改善。
- **Evidence**: 单变量 override、对比表、测试日志、后段复核结果。

### AC-4: 结论与改进优先级可信

- **Type**: `rubric`
- **Dimension**: 差距归因和改进建议的证据完整性。
- **Scale**: 1–5。
- **Anchors**: 1 = 只比较 applied/PCD 数量并猜测原因；3 = 有分层计数和单变量
  对照，但缺后段复核或架构边界；5 = 时间/深度/残差/信息/轨迹可对账，含独立
  后段、失败组、彩色 PCD 限制和按预期收益排序的改进路线。
- **Pass Threshold**: >= 4。
- **Evidence**: 汇总报告、README/spec 更新、独立复核。

## Open Questions

- FL2 VIO 本轮采用 proxy/cloud-proxy 主对照；是否还值得跑原生单体 FL2 全序列，
  取决于 proxy 是否阻塞及已有官方参考的可对账程度。
- 若 C 的主要瓶颈是前端跟踪或 host landmark 选择，D 侧深度/信息调参可能无效；
  此时停止扩大参数网格，给出 C 前端/关键帧/深度模型的具体改进项。
