# 方案 A 轻量化、调试开关与缺陷修复 - 产品需求文档

## Overview
- **Summary**: 在保留现有定位、着色和实验能力的前提下，收敛默认生产路径，统一调试/转储开关，修复已确认的状态与注入问题，并在 Retail_Street、Bright_Screen_Wall 上以隔离 CPU 的配对回放验证。
- **Purpose**: 降低设备实测时的 CPU、内存带宽、磁盘和排障成本，避免调试逻辑与实验路径静默影响主链路；确保默认配置不引入系统性轨迹偏置。
- **Target Users**: 在 RK3588/x86 上运行方案 A、进行数据集回放和点云着色的开发者。

## Goals
- 一个统一的 `debug.enable` 开关及明确子开关；默认关闭逐帧诊断、环境变量探针、转储和额外校验。
- 提供 `production`、`color-only`、`visual-debug` 三种运行档位；默认 `production` 以纯 LIO 位姿着色，不执行视觉定位更新。
- 修复空视觉约束仍 accepted、ESKF 固定增量迭代重复施加、回灌时间戳错配、位姿查询失败回退、轨迹文件口径混用和回放时间保护问题。
- 删除或旁路已证实无收益且非必要的每帧工作；保留现有 WIP `texture_refine`/`fl2_compat` 源码，不扩展其算法。
- 验证使用 CPU 逻辑核 **8-13**，节点全部线程、OpenMP/OpenCV、bag 回放和评测均限制在该集合；不与其他实验核集合重叠。
- 以硬盘上既有 FAST-LIVO2 轨迹为参照，报告绝对/形状轨迹误差、相对运动误差、分段偏差、跳变、覆盖率和资源耗时。

## Non-Goals
- 不调参追求某一数据集上的最低 ATE，不把 FL2 轨迹宣称为严格真值。
- 不重写 Super-LIO、OctVox、点云着色器或方案 B/C；不修改其他实验的运行脚本与参数。
- 不删除用户未提交的 `texture_refine`、`fl2_compat` 工作，不将其设为默认启用。
- 本轮不承诺恢复视觉定位的显著纠正力；若受控验证显示净负收益，保持默认关闭并明确记录。
- 不做全量数据集批量统计、多轮显著性排名或 RK3588 实机基准；x86 结果只用于回归和相对比较。
- 不创建 git commit，不清理其他子模块的未提交状态。

## Background & Context
- 静态审查确认：空 `H/b` 可返回 accepted；ESKF 注入回调按当前位姿重复计算固定增量；`inject` 与 `reinject` 可能同时生效；回灌会覆盖时间不完全一致的最新缓存样本；非 reinject 定位查询受 `color.use_own_odom` 影响且失败可能留下单位矩阵。
- `savePose()` 始终保存原始 LIO 位姿，而发布的是修正后位姿，现有 TUM 文件不能直接代表 A 的修正轨迹。
- 当前存在 `WCM_DEBUG` 环境变量探针、texture dump、延迟统计、高频日志和重复 dense 钩子等额外工作。
- 历史同版本附近结果：Bright A 相对既有 FL2 的全轨迹 SE(3) ATE RMSE 约 0.051 m、P95 约 0.099 m；Retail 约 0.212 m、最大 2.27 m。上述数字仅用于设定检查起点，不是新代码的验收证据。
- 两组数据没有可靠连续位置/姿态 GT。用户指定以 FL2 结果作参照：Retail 较可靠；Bright 有少数异常帧，需先做参考轨迹健康检查并单独标记，不把异常帧当成 A 的误差。
- 当前工作树已有 A 源码 WIP 和 `tools/run_livo_retail.sh` 修改；实施前需保存 diff 证据，不得覆盖或回退无关改动。
- 验证机器 WSL 可见 0-13；本轮固定 8-13，物理核 4-6。所有被测 SLAM 串行执行，其他实验若存在则保持其原亲和性，不主动杀进程。

## Functional Requirements
- **FR-1**: `debug.enable=false` 时，所有逐帧 debug 日志、WCM/DBG 探针、位姿对比、纹理转储、图像/点云额外诊断和同步调试输出关闭；正常运行的低频状态日志与错误/警告保留。
- **FR-2**: 子开关至少覆盖 `debug.visual`、`debug.pose`、`debug.texture_dump`、`debug.timing`；只有总开关与对应子开关同时打开才执行额外工作。`texture_dump` 原有独立参数在总开关关闭时不得产生文件。
- **FR-3**: 运行档位通过 `runtime.mode` 配置。`production` 不运行 KLT/深度/重投影/视觉更新，使用原始 LIO 位姿；`color-only` 同义于 production 的着色语义，但可显式关闭彩色地图/点云输出；`visual-debug` 启用完整视觉定位和诊断。未识别档位必须启动失败，不能静默退回高开销模式。
- **FR-4**: `inject`、`reinject` 必须互斥。显式同时开启时拒绝启动或强制关闭 ESKF 注入并产生显著错误；默认两者均为 false。
- **FR-5**: 只有达到最小有效约束数、`H/b` 有限且更新可求解时才允许 accepted；无有效约束不得产生注入或协方差压缩。
- **FR-6**: ESKF 外观测必须使用固定观测/固定目标的一致迭代口径；一次完整更新的总修正与期望观测一致，不得随迭代次数成倍增加。
- **FR-7**: 回灌修正按图像时刻保存和查询，不得覆盖时间不匹配的最新 LIO 样本；定位位姿源与 `color.use_own_odom` 解耦；无有效位姿插值时跳过本帧视觉更新。
- **FR-8**: 原始 LIO 与 A 修正轨迹分别可保存，文件名和日志明确语义；默认生产模式下二者应逐位一致。
- **FR-9**: 回放配置显式关闭墙钟过期图像门限和在线时钟标定；实时配置可保留。未声明/拼写错误的关键参数应打印生效值或告警，不得静默忽略。
- **FR-10**: dense 云只提交一次；输入复制、地图投影、轨迹构造和图像保存不得引入已确认的重复工作。关闭彩色输出时不得继续维护彩色地图、中位体素表、去重表和 NN 数据。
- **FR-11**: 提供 CPU 亲和性配置 `runtime.cpu_set`（默认空=不改变现有设备行为）；验证配置为 `8-13`。启动后节点自身、worker/color/save/img 线程及 OpenMP/OpenCV 线程均在该集合内。
- **FR-12**: 验证输出独立 attempt 目录，保存 commit/diff 哈希、关键生效参数、CPU 亲和性、输入/输出帧数、耗时统计和轨迹指标；不覆盖历史结果。

## Non-Functional Requirements
- **NFR-1**: 默认 production 相对同配置纯 LIO 的位姿应无改变；若仅关闭视觉支路，LIO 数值路径必须一致。
- **NFR-2**: Release 构建无新增编译警告错误；关键数学路径有可重复的单元测试或数值回归。
- **NFR-3**: 在 Retail/Bright 完整回放中不得因本轮修改引入崩溃、死锁、无法退出或产物丢失。
- **NFR-4**: 性能比较采用同 bag、同速率、同 CPU 集合和同落盘策略；报告中位数/分阶段耗时，不用排队墙钟代替算法耗时。
- **NFR-5**: 所有新增临时验证脚本、日志和构建测试文件放在仓库外临时目录或指定实验输出目录；不主动新增 Markdown 文档（本规格文件除外）。

## Constraints
- **Technical**: ROS2 Humble、C++17、Eigen、OpenCV、PCL；Super-LIO 是独立子模块。若必须修 `ESKF` 或其钩子，只做最小加法式修改，并同时重建主工作区与 Super-LIO 子工作区。
- **Business**: 不影响用户其他并行实验；不杀非本轮进程，不改全局 CPU 调度，不用 `taskset` 修改其他任务。
- **Dependencies**: 两组 bag 已在 `/home/ywj/slam_data/livo_bag/`；FL2 参照位于 `/home/ywj/slam_data/pcd/retail_street_livo_official/` 与 `/home/ywj/slam_data/livo_bag_runs_20261128/bright/fl2/bright_fl2.txt`。
- **验证环境**: WSL 14 逻辑核，本轮只用 8-13；串行运行被测 SLAM，bag 播放与节点使用同一亲和性集合；必要时降低播放速率并单独报告，不把丢帧导致的轨迹差异归因于算法。

## Assumptions
- 现有 FL2 轨迹与 bag 使用同一时钟域和相近的 LiDAR 坐标系；若时间戳/外参口径不一致，先通过刚性对齐和共同起始段检查确认，不强行比较。
- FL2 不是严格真值；Bright 的离群帧在参考健康检查后单独标记，采用稳健误差指标和剔除已识别参考坏帧的敏感性报告，不删除 A 的失败时段。
- “结果可接受”首先指轨迹不劣于同主干 LIO 的跨跑噪声范围、无新增跳变/方向偏差，其次才是与 FL2 的绝对接近程度。
- 历史跨跑存在非确定性，单轮结果只能作为本轮回归证据；不宣称统计显著优于旧版本。

## Acceptance Criteria

### AC-1: 调试输出受控
- **Type**: `rule`
- **Given**: `debug.enable=false` 且所有原有 dump/timing 参数保持非零或路径非空
- **When**: 启动并处理至少 30 帧图像与点云，然后正常退出
- **Then**: 不生成 texture dump/调试图，不输出 WCM/DBG 逐帧探针；正常错误/警告和必要状态日志仍存在
- **Pass Condition**: 日志与输出目录检查无调试产物、无 `DBGCOLOR/DBGACC/WCM`，且无因 debug 关闭导致的崩溃；打开 `debug.enable+debug.texture_dump` 后原有转储能力仍可用（若 WIP 路径可执行）
- **Evidence**: 两组 bag 的节点日志、输出目录清单、参数快照

### AC-2: 生产默认轻量且轨迹不变
- **Type**: `rule`
- **Given**: `runtime.mode=production`、`inject=false`、`reinject=false`
- **When**: 同一 bag 分别运行修改后的 A production 与关闭视觉嵌入的 LIO 对照
- **Then**: 不调用 KLT/深度/重投影/视觉更新；输出位姿来自同一 LIO 状态
- **Pass Condition**: 共同时间戳位置差 ≤1e-6 m、旋转差 ≤1e-5 rad；日志显示视觉定位未运行；彩色功能开启时仍正常输出
- **Evidence**: 配对 TUM/odom 比较、运行日志、单元或集成检查

### AC-3: 空约束与互斥保护
- **Type**: `rule`
- **Given**: 有效深度块少于 `min_constraints`、H 非有限，或 inject/reinject 同时开启
- **When**: 调用更新入口或加载配置
- **Then**: 不返回有效修正、不产生待注入观测；非法组合被明确拒绝
- **Pass Condition**: 回归测试中 `accepted=false`、`dx` 为空、`takeCorrection=false`；互斥配置启动失败或按约定强制注入关闭并记录明确错误
- **Evidence**: C++/Python 回归测试输出、启动日志

### AC-4: ESKF 单次更新一致性
- **Type**: `rule`
- **Given**: 已知固定小位姿增量（例如 0.05 m、0.5°）和可控测试状态
- **When**: 执行完整 ESKF 外部观测更新
- **Then**: 最终位姿收敛到固定目标/等价固定观测，修正不随迭代次数成倍放大
- **Pass Condition**: 平移目标误差 ≤2 mm、旋转目标误差 ≤0.2°；4 次与 8 次迭代的最终增量差小于上述容差；无 NaN
- **Evidence**: 数值测试程序输出及独立代码审查

### AC-5: 回灌与时间查询正确
- **Type**: `rule`
- **Given**: 非单调/不同时间戳的 LIO 样本、图像时刻位于两样本之间、插值空洞和 `color.use_own_odom` 切换
- **When**: 处理视觉帧并接受一次修正
- **Then**: 修正写回正确时刻，不覆盖最新无关样本；视觉基准位姿不受着色开关影响；无效插值导致跳过而非单位矩阵投影
- **Pass Condition**: 构造样本测试通过；最新原始样本保持不变；两种 color 开关下视觉输入位姿一致；无效缓存无修正输出
- **Evidence**: 单元测试/离线小例子、代码差异审查

### AC-6: 回放时间与轨迹语义明确
- **Type**: `rule`
- **Given**: Retail/Bright 旧 bag 和回放配置
- **When**: 使用提供的验证入口启动
- **Then**: 不因墙钟差丢弃全部旧图像，不启用伪时钟标定；保存的轨迹明确区分 lio 与 visual
- **Pass Condition**: 实际图像输入/处理数与 bag 图像数覆盖率 ≥95%（扣除主动抽帧），无“全部过期”日志；输出文件名/表头与内容来源一致
- **Evidence**: 配置快照、输入计数、轨迹文件头/首末行

### AC-7: CPU 隔离有效
- **Type**: `rule`
- **Given**: `runtime.cpu_set=8-13`，通过本轮验证入口运行
- **When**: 节点运行中采样所有 `/proc/<pid>/task/*/status` 的 Cpus_allowed_list，并检查 bag 播放进程
- **Then**: 所有本轮进程和线程的允许集合均为 8-13（或是其子集），OMP/OpenCV 不创建超出该集合的线程
- **Pass Condition**: 连续采样无越界线程；其他实验进程的 affinity 不被修改；资源记录可追溯到本轮 attempt
- **Evidence**: affinity 采样 CSV/日志、启动命令、`taskset` 输出

### AC-8: 完整回放与产物可靠
- **Type**: `rule`
- **Given**: Retail_Street 与 Bright_Screen_Wall 完整 bag
- **When**: 以最终 production 配置各完成一次有效回放并正常退出
- **Then**: 节点不崩溃、不死锁，PCD/轨迹可读取，输入与输出覆盖满足要求
- **Pass Condition**: bag 播放完成；odom 覆盖有效 LIO 帧 ≥95%，非预期空洞 ≤5 s；正常退出且最终地图保存完成；无新增 NaN/段错误
- **Evidence**: play/node 日志、coverage 报告、PCD 头与轨迹行数

### AC-9: 轨迹结果可接受且无新增系统性偏置
- **Type**: `rubric`
- **Dimension**: 相对同主干 LIO 的零偏置与相对 FL2 的轨迹可接受性
- **Scale**: 1-5
- **Anchors**: 1 = 出现明显跳变、持续单向漂移或轨迹覆盖失败；3 = 无新增跳变，RPE/分段偏差与历史 LIO 跨跑噪声同量级，FL2 差异可解释；5 = 指标稳定低于预定阈值且分段方向一致、无系统性偏置
- **Pass Threshold**: >=4；其中“无新增跳变/持续单向漂移”为硬门槛
- **Evidence**: 同时间支持的 SE(3) ATE、前 10 s 固定初始对齐误差、5 s/20 s RPE、四段平均残差、逐时刻跳变、参考异常帧剔除敏感性报告
- **量化门槛**: production 与 LIO 对照满足 AC-2，本身不得改变轨迹；若测试 visual-debug/inject，则相对同 run LIO 的 5 s 平移 RPE RMSE 增量 ≤20% 且绝对值 ≤0.10 m，20 s 位移误差中位增量 ≤0.10 m，不得出现 >0.5 m 单帧位置跳变或 >10° 单帧旋转跳变。相对 FL2：Bright 稳健 ATE P95 ≤0.20 m、Retail ≤0.35 m，且无连续两段同方向增长的明显偏差；FL2 已识别坏帧不计入其误差，但不得删除 A 的对应时段。

### AC-10: 轻量化有可量化收益
- **Type**: `rubric`
- **Dimension**: 默认路径资源消耗与代码/配置复杂度改善
- **Scale**: 1-5
- **Anchors**: 1 = 仍执行全部视觉与调试工作；3 = 默认可跳过视觉定位和调试，但彩色地图仍全量累积；5 = production 按需跳过定位/未染色/高光/NN/调试，且有分阶段耗时和内存证据
- **Pass Threshold**: >=4
- **Evidence**: 同一 CPU 集合下 production vs visual-full 的前端/深度/更新耗时、端到端队列延迟、RSS 峰值、输出大小；关闭彩色输出时的地图内存计数
- **量化目标**: 无图像定位/无彩色输出的 LIO-only 相对现状 A full，视觉 worker 的 KLT+深度+重投影耗时降为 0；production-color 相比 visual-full 的视觉算法平均耗时下降 ≥80%，且不增加输入丢弃率。若磁盘/内存峰值未下降，必须明确原因，不能宣称全面轻量化。

## Open Questions
- [ ] 是否允许为 ESKF 固定观测一致性修改 `third_party/Super-LIO` 的 `UpdateObserveFull` 或 A 的注入实现？默认优先在 A 侧使用现有 `UpdateObserve` 固定信息项，避免改公共滤波器。
- [ ] 历史 Retail FL2 `retail_street_livo_poses*.txt` 存在多个版本；实施时需以时间覆盖、轨迹连续性和既有评测记录选定一个基准，并保存选择理由，不能取结果最好的版本。
- [ ] 设备默认是否需要保留彩色地图？默认建议保留彩色、关闭未染色/高光/NN/调试；若用户要求更极致，可通过 `color.enable_output=false` 全部关闭。
