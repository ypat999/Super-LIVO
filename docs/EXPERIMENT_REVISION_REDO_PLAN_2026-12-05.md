# 实验修订、重做与新增验证方案

- 日期：2026-12-05
- 状态：**待评审、待执行**。本文只制定方案，不代表已经重跑或重新得到结论。
- 适用范围：当前仓库中的主要定位、视觉融合、退化防护、OctVox、点云质量、性能与标定实验。
- 历史材料定位：历史日志和数字用于提出假设、估计效应量和选择测试序列，**不能直接作为当前代码的性能证明**。

## 0. 为什么必须成体系修订

当前仓库 HEAD 为 `074b48954049e398aeeb53b36fdee12e4258f5b0`，Super-LIO 子模块为 `ce4966a911e34c9b4424cb28f5570797b9bc9e81`，FAST-LIVO2 子模块为 `33c003c2a536ae670cb4dd62147b758406c4e01f`。审查时工作树仍有未提交修改和子模块状态变化，因此该状态本身也不是一个可直接复现的冻结版本。

更重要的是，当前实验协议仍有以下问题：

1. **历史结果可能被覆盖。** [run_one.sh][run_one] 在每次运行和 `FORCE=1` 时删除旧的 `odom/`、`pcd/`、`latency.csv`、`meta.txt` 和 `done`，没有按 attempt 归档。代码更新后，旧结果可能已无法与当时的二进制和参数对应。
2. **完成门控不足。** 当前主要检查 odom 非零，B 臂额外检查 IMU 初始化日志；没有检查播放覆盖率、有效时间段、最长空洞、源帧接收率和持续积压。“有 done”不等于“完整有效”。
3. **各臂不总是同一主干。** NTU 的 A/B 会额外打开退化检测，而 SL 没有相同覆盖；RTK/room 的 SL 与 A/B 使用不同的 LIO 配置。这样的矩阵可以比较“完整系统”，不能把全部差异归因于 A/B 视觉算法。
4. **输出位姿语义需要逐臂确认。** A/B 的自身估计输出、写回 ESKF 后的主干状态和 `/lio/odom` 不是天然同一条轨迹。若把 `own`、`fused/post-update`、`lio reference` 混用，ATE 和逐点差会失去意义。
5. **历史评测样本不一致。** NTU 各臂帧数、时长不同，却分别做有效 GT 筛选和 SE(3) 对齐；RTK 各臂可能只覆盖部分时段和不同检查点。单次、不同样本上的毫米级排名没有判决力。
6. **统计单位错误。** 相邻帧、相邻 patch、同一次运行中的体素不是独立重复。用它们做 Wilcoxon、给出极小 p 值，只能说明局部样本不同，不能证明跨序列、跨运行稳定。
7. **无 GT 指标被误作绝对精度。** 首末差、闭环差、内部拟合残差、地图自洽和相对 LIO 轨迹差都不是绝对 ATE；地图厚度、文字间隙和颜色指标也不能单独证明位姿更准。
8. **精度与实时性互相污染。** 播放积压、丢帧、同步等待和 PCD 落盘阻塞会改变轨迹。把包含排队的“雷达到 odom 墙钟差”当作单帧算法耗时，或在这种状态下比较精度，都可能得到错误结论。
9. **历史产物与分析脚本存在版本漂移。** [fl2_img_ablation_result.json][fl2_result] 中 NTU 的 `steady_list` 与 `ate_list` 逐值相同，而当前 [05_analyze.py][fl2_analyze] 已显式计算去前 15 s 的 ATE。不能直接修改旧 JSON 充数，必须找回生成版本或从原始轨迹重算。
10. **当前代码已经变化。** B 的选轨、单体化、注入和守卫，Super-LIO 的信息量门、地图参数，以及方案 C 的多轮迭代都使旧数字不能自动外推。方案 C 应以当前迭代 30 重新建立基线，而不是停留在迭代 15 的 `6.363 m`。

---

## 1. 先分清五类结论，再决定是否重做

| 等级 | 含义 | 处理方式 |
|---|---|---|
| R0：可保留的事实 | 有原始日志或源码直接支持，且不外推到未测范围 | 保留，但注明版本、序列和口径 |
| R1：需重新表述 | 观察可能真实，但被写成了普遍排名、绝对精度或统计显著收益 | 不重跑也可先降级表述 |
| R2：需统一重评 | 原始轨迹、检查点或日志仍在，只是旧评测口径不一致 | 先只读重评，不重跑 SLAM |
| R3：必须修订后重跑 | 代码、配置、时间覆盖、对照或运行污染使原实验无法回答主问题 | 冻结当前版本，按新协议重跑 |
| R4：停止或仅作探索 | 问题已被否定、证据不足，或继续调参的成本高于收益 | 不进入主线；若重启，按新假设做独立实验 |

### 1.1 不应继续直接引用的强表述

在新证据产生前，以下表述应撤回或严格限定：

- “四臂 ATE/RTK 数值可以直接排名”“A 比 SL 差 7 mm、B 比 SL 好 1 mm”。
- “B 为 8/8 不劣于 LIO，并把跨跑散布从 55× 压到 15×”。其中旧记录 `y12fix5` 为 B `14.19 m`、LIO `14.12 m`，不能写成字面上的全部不劣；均值和范围也不能替代方差检验。
- “旋转精修离线 0.051° 已证明可上线”“自报 σ 可信”“达到天花板 1.10 倍”。
- “InfoGate/GICP/Trust 状态机已经解决 home1/home3 漂移”“某组 K、sub_div、huber、trust 参数是最优参数”。
- “FL2 图像的稳态增益为 0”或“室外图像一律有害”。
- “B 比 A 固定慢 3–8 倍”“B 视觉平均 41.8 ms”。
- “C 的 APE 下降是某一迭代或某一单项修复造成的稳定提升”。
- “OctVox 的 B/C 代表点策略显著劣于 A”“闭环 fit/match 提升等于定位精度提升”。

### 1.2 可以有限保留的方向性质

以下最多作为**特定历史版本、特定数据上的观察**：

- 视觉约束是否有效取决于可用特征、深度、几何信息和时间门控；“链路打通”不等于“有足够信息改善位姿”。
- B2/B3 旋转通道在已测序列上没有稳定 yaw 收益，且错误观测可能造成跳变；不能推广为所有视觉旋转都无效。
- 方案 C 当前不应直接融合进主链路；共享 IMU 的两路估计误差不独立，不能把其协方差当作独立观测。
- OctVox 代表点策略的差异高度依赖输入位姿和评价方式；内部地图残差不能证明绝对定位收益。
- FL2 原图常驻与图像金字塔持有会造成显著内存增长；滚动淘汰能降低内存，但会放弃长期视觉重观测，两者是权衡。
- 无 GT 数据上的首末差、相对 LIO 差、墙厚和文字指标只能作为诊断，不能替代绝对精度。

---

## 2. 实验族总表与优先级

| ID | 实验族 | 当前判断 | 动作 | 优先级 |
|---|---|---|---|---|
| E0 | 版本、产物、评测与完成门控 | 不可追溯、可能覆盖历史、样本不统一 | **先修协议与清单，不先调算法** | P0 |
| E1 | 论文四臂：FL2/SL/A/B | 旧矩阵是系统混合比较，不足以精确排名 | 先重评现存轨迹；关键臂补跑 | P0 |
| E2 | B 的退化对抗与跨跑稳定性 | 旧 8 次实验只有单场景、旧代码，结论过强 | 当前代码、配对 placebo、多序列重跑 | P0 |
| E3 | home1/home3、InfoGate、GICP、守护 | 单包反复调参，阈值在同序列标定和评价；旧状态机已多次反转 | 当前生产路径做 on/off 与跨序列验证；旧状态机单独归档 | P0 |
| E4 | 时间同步、相机/雷达外参 | 软件时间轴、设备时间和物理曝光相位曾混用；远场外参证据不足 | 新增事件语义、原始 UDP 和远场目标验证 | P0 |
| E5 | FL2 有/无图像消融 | 历史 JSON 与脚本版本不一致，结论超出单序列范围 | 先找回/重算；再在当前 fork 上做同版本配对重跑 | P1 |
| E6 | OctVox A/B/C/D 与闭环 | 邻近帧泄漏、同轨迹自证、密度差异和帧级统计问题 | 若用于论文则重做严格留出；否则停止强结论 | P1 |
| E7 | 旋转精修、B2/B3、协方差门 | 离线正结果不能外推在线；自报 σ 曾严重低估 | 只有重启该方向时才做独立姿态 GT 的在线验证 | P1/R4 |
| E8 | 当前 A/B 性能、内存和 RK3588 | 旧测速来自双节点、旧选轨和约 1 Hz 采样 | 当前单体、全帧、分阶段重测 | P1 |
| E9 | 点云几何与颜色质量 | 多套指标受密度、渲染、跨跑噪声和自拟合影响 | 固定观测离线重评 + 在线端到端复核 | P1 |
| E10 | 方案 C 独立 VIO/VIO 融合 | 已迭代到新版本；旧参考主要是 LIO，不是独立 GT | 当前版本建立独立 GT 基线；达标前不融合 | P2 |
| E11 | A 的约束质量与可选注入 | 可用约束少、历史结论与当前代码形态可能不同 | 先做健康/退化分段诊断，再决定是否重跑注入收益 | P1 |
| E12 | 数据集与 GT 覆盖 | NTU 无姿态真值，RTK 只有离散检查点，自采序列多无 GT | 新增连续位置/姿态或测量场验证 | P1 |

---

## 3. 统一实验协议（所有重做必须遵守）

### 3.1 每次运行建立不可变 manifest

每次运行使用独立 attempt 目录，建议至少保存：

```text
<OUTROOT>/<seq>/<arm>/<rep>_<YYYYmmdd_HHMMSS>/
  manifest.json
  params_effective.yaml
  params_overrides.txt
  source_inventory.json
  coverage.json
  node.log
  play.log
  probe.log
  timing.csv
  odom/
  pcd/
  metrics.json
  status.json
```

`manifest.json` 至少记录：

- 主仓库、Super-LIO、FL2、A/B/C 相关子模块的 commit；
- 工作树 diff 哈希、未提交文件列表、二进制构建时间与构建类型；
- 所有 YAML 的 SHA256、命令行 override、代码实际读取到的关键参数；
- bag 路径、大小、修改时间或内容哈希、话题清单、消息数、时长、时钟域；
- 标定文件哈希、`img_time_offset`、外参、内参和任何时间平移；
- 回放速率、是否降采样/裁剪/重排、RMW、DOMAIN、传输配置、绑核、环境变量；
- 运行机器、CPU、内存、GPU/相机是否在线、后台负载和落盘策略；
- 分析脚本 commit、评测代码版本和 GT 文件哈希。

**禁止 `FORCE=1` 原地删除历史产物。** 新运行应写入新 attempt，`latest` 只作为指针；失败 attempt 也保留。若磁盘不足，应归档压缩或转移，而不是在重跑前删除唯一证据。

### 3.2 先确认“实际生效”，不能只看命令行

rclcpp 对未声明参数的 override 可能静默忽略。每个实验必须从以下三处交叉确认：

1. YAML 和命令行；
2. 节点启动时打印或导出的生效参数；
3. 代码中 `getOrDeclare`、`declare_parameter` 和实际分支日志。

重点核对：`inject`、`embed`、`use_own_odom`、`photo_map_anchor`、`degeneracy_detect_en`、`degen_trans_only`、`lam_min`、`cond_max`、地图分辨率、`filter_rate`、保存间隔、视觉时间偏移和共享内存开关。

特别是 B 臂：当前 `visual_b_app.cpp` 的 `inject` 代码默认值为 `true`，而 [retail_lio.yaml][retail_yaml] 显式写了 `super_livo_visual.inject: false`；[run_one.sh][run_one] 只在 `INJECT=1` 时追加 `inject:=true`，没有在 `INJECT=0` 时统一追加 `false`。因此 **`INJECT=0` 不能在所有序列上直接解释为“未注入”**。A 臂代码默认虽为 `false`，新实验也应显式指定。每个 A/B run 必须在命令行或生成配置中明确 `inject:=true/false`，并从生效参数和实际 `[Inject]`/桥接统计确认。

### 3.3 臂的定义必须与问题匹配

建议至少区分以下角色，而不是只写 A/B/SL：

| 臂 | 定义 | 用途 |
|---|---|---|
| LIO | 当前 Super-LIO 主干，关闭所有实验视觉支路 | 基线 |
| Compute-sham | 视觉前端和估计器照常运行，但不写回 ESKF；保留 CPU、内存和通信负载 | 区分“视觉计算/调度副作用”与“视觉观测收益” |
| Visual-on | 同一主干、同一视觉模块，允许约束写回 | 测总效应 |
| Own-estimator | B/C 自身估计器输出，单独标记 | 诊断，不与 post-update 主干混用 |
| System-best | 每个系统使用各自推荐参数和完整功能 | 系统级对比，不作单因素归因 |
| FL2 | 指定 fork、内存策略、相机配置和版本 | 外部系统参照，不与 A/B 共用主干作因果解释 |

对于“视觉是否改善 LIO”的主检验，应比较 **LIO、Compute-sham、Visual-on 三者的同一 post-update 状态轨迹**。对于“B 自身估计器好不好”，另设 own-estimator 指标。两种结果不能互相替代。

### 3.4 两套矩阵：因果对照与系统排名分开

1. **单因素/主干控制矩阵**：A/B 与 SL 使用相同 LIO 地图、滤波、退化检测、输出坐标系和保存策略，只改变视觉计算与注入。若某项配置是视觉门控所必需，应在所有臂上统一开启，并验证它不改变估计；若有数值影响，则作为共同因子或单独消融。
2. **最佳系统矩阵**：允许 FL2、SL、A/B 使用各自推荐配置，但必须称为“系统级对比”，并公开所有差异，不能把结果解释为某一视觉模块的净收益。

RTK/room 尤其要先统一或明确分离 [livox_360_visa.yaml][visa]、[livox_360_visa_off.yaml][visa_off] 与当前生产配置的差异，不能再把不同地图和观测配置的结果直接当作视觉算法差异。

### 3.5 回放有效性与算法失败分开处理

播放后根据原始 bag 和实际接收/输出统计生成 `coverage.json`：

- 输入：各话题期望帧数、实际接收帧数、接收率、首末时间、最大空洞；
- 输出：odom 帧数、相对雷达帧覆盖率、首末时间、最大空洞、重复/倒退时间戳；
- 时间：bag 播放是否完成、是否有长时间暂停、队列年龄和结束排空时间；
- 健康：进程存活、初始化是否成功、IMU/图像/点云是否断供、是否 NaN/LOST/reset。

建议门控：

- **基础设施失败**：节点因 DDS、缺 IMU、缺图像、标定加载或启动竞态没有形成有效运行。保留日志，但修复后另开 attempt，不计入算法失败率。
- **算法失败**：发散、LOST、主动 reset、长时间无有效位姿或轨迹明显异常。必须保留在鲁棒性统计中，不能因为 ATE 不可算就删除。
- **完整精度 run**：输入播放完整，且源帧覆盖、odom 覆盖和最大空洞达到预注册要求。建议主表要求输入覆盖不低于 99%，odom 覆盖不低于 95%，并无超过 5 s 的非预期空洞；不满足者标为“不完整”，只能进入覆盖率/失败分析。
- 对故意降帧或跳过 LIO 帧的算法，不能简单把低 odom 覆盖判为基础设施失败；应将“主动丢帧”作为性能/鲁棒性结果，并单独给出共同时间支持上的精度。

### 3.6 重复、随机化和统计单位

- 先做 3 对 pilot 估计配对差和跨跑方差，再按预注册的最小有效效应决定正式重复数。
- 筛选性实验每个序列每条件至少 **5 个有效配对 run**；作为论文主结论的退化/强鲁棒性实验建议 **10 个以上配对 run**，并覆盖至少 3 个独立退化序列和 3 个健康序列。
- 同一轮内按随机或 ABBA 交错顺序执行条件，避免温度、磁盘缓存和后台状态系统性偏向某一臂；禁止并行跑竞争 CPU/DDS 的 SLAM 臂。
- 统计单位是 **一次 run、一个序列或一次独立扫描**。帧、体素、patch 和检查点用于描述 run 内分布；置信区间通过序列/ run 级 bootstrap、时间块 bootstrap 或 patch 级聚类获得。
- 小样本优先报告配对差值、中位数、Hodges–Lehmann 估计、精确符号/置换检验和 bootstrap 95% CI。不要对相邻帧直接做普通 Wilcoxon。
- 多指标时预先指定一个主指标，其余为次要/诊断指标；多重比较使用 Holm 或 FDR 控制。
- “等效/不劣”必须预先给出 margin。可由应用需求和同配置重复运行噪声共同确定，不能继续统一使用事后的“±0.05 m 内都不算改善”。当重复运行噪声本身达到 0.2 m 时，应承认实验无法分辨厘米级效应，而不是修改 margin 让结果通过。
- 对重尾的终点误差和 ATE，同时报告原始值、对数误差、中位数和 IQR。比较“压缩随机性”时，应对 `log(error)` 的方差、MAD 或 bootstrap CI 做检验，不能只比较最大值/最小值的倍数。

---

## 4. 统一精度与鲁棒性指标

### 4.1 时间与轨迹预处理

所有评测统一执行：

1. 使用 odom header 时间，而非 rosbag 记录顺序；按时间排序，重复时间戳保留规则需明示。
2. 检查时钟域和常量偏移。任何 `time_shift`、`img_time_offset` 或 GNSS 初始航向估计都必须记录，并作为独立敏感性分析。
3. 不按消息索引配对两条轨迹。使用固定时间网格或区间插值；超过允许空洞的区间不得插值补值。
4. 明确位姿是 IMU、body、base_link 还是 prism 补偿后的位置，外参只允许施加一次。
5. 同时报告全时段和共同时间支持结果。共同支持用于配对比较，但不能通过交集把某一臂的失败时段悄悄删掉。

### 4.2 有连续位置 GT：NTU 等数据集

继续以 [odom_vs_gt.py][odom_gt] 的官方 NTU 协议为基础，但增加：

- 每臂有效 GT 样本数、输入/输出时间范围、GT 覆盖、最大缺失间隔；
- 同一组固定评测时刻上的 paired ATE；
- 全程 SE(3) Umeyama ATE（官方形状口径）；
- 固定初始对齐或前一段共同轨迹对齐的敏感性结果，避免“每臂用全轨迹分别拟合变换”掩盖整体刚体/累积漂移；
- ATE RMSE、median、P95、max，以及按预注册时间段或距离分段的漂移；
- 不同时间基线的位置 RPE：建议 `0.1/1/5/10 s`，报告 RMSE、median、P90 和每米漂移；
- 首次失败时间、最长无有效输出区间、跳变次数、LOST/reset 次数；
- 时间偏移敏感性曲线。主结果使用独立标定的公共偏移，不允许每臂挑选最优 shift 后再比较。

NTU 的四元数列为恒定值，**不能提供独立姿态真值**。IMU 积分参照可用于局部旋转诊断，但它包含陀螺偏置、积分和外参拟合误差；必须报告参照不确定性，不能把它写成绝对 yaw 精度。需要强旋转结论时，增加光学动捕、高精度姿态系统或带姿态 GT 的序列。

### 4.3 RTK/全站仪离散检查点

以 [rtk_traj_prep.py][rtk_prep] 和 [rtk_per_checkpoint.py][rtk_cp] 为基础：

- 提取每个方法实际匹配到的检查点 ID、环境类别、匹配时间差和缺失原因；
- 历史汇总中的“16 个检查点”不能默认每臂都实际覆盖 16 个；
- 主表分别给出：官方全量结果、所有方法共同检查点交集、共同时间覆盖内结果；
- 对缺失检查点单独计为“无覆盖/失败”，不能从排名中静默消失；
- 报告每个检查点的三维误差和 ENU 分量、RMSE、median、P95、max，以及 outdoor/transition/indoor 分层；
- 保留“不做全轨迹 SE(3) 对齐”的绝对位置口径；`rtk_se3_m` 只作为形状/刚体偏差诊断；
- 初始原点和前 30 s GNSS 定 yaw 的规则对所有臂一致，并测试 15/30/60 s 初始窗口的敏感性；
- 由于检查点数量少且空间相关，置信区间只能按检查点/区域 bootstrap，并明确证据等级；不能把 16 个点当成大量独立样本。

如果 FL2 或其他臂只覆盖前约 128 s，就只比较该时段内实际存在的检查点，并单独报告完整序列结果；不得把其部分段成绩与其他臂近 600 s 的全段成绩放在同一列排名。

### 4.4 无独立 GT 的自采序列

只能报告：

- 相对固定参考轨迹的差异，并给出参考自身的跨跑噪声；
- 同起点同终点且确有闭环时的闭环误差，同时说明闭环不等于全程 ATE；
- 已知测量点、墙面/轨道等外部几何约束下的误差；
- 首次 LOST/reset、跳变、覆盖和存活时间等系统鲁棒性指标；
- 地图覆盖、密度和几何质量。

不得把“与 FL2/LIO 的 P90 差”称为绝对轨迹误差，也不得用首末差给毫米级算法增益背书。

### 4.5 新增协方差与退化诊断

在有位置或姿态 GT 的共同时间段，新增：

- 位置 NEES、95% 椭球覆盖率和协方差随时间的校准曲线；
- `n_eff`、`λ1`、条件数、退化方向、实际接受/跳过的激光更新数；
- 视觉约束生成数、接受数、拒绝原因、过期比例、注入 `dt`、修正量范数；
- 从首次几何退化到首次明显漂移的提前量、健康段误报率、退化段漏报率；
- 最长仅靠 IMU 传播的时间，以及恢复观测后的跳变量。

`λ1`、条件数和 `n_eff` 是**内部诊断量**，不能同时充当“是否真退化”的唯一真值。退化标签应来自独立场景设计、测量几何或外部 GT 误差分析。

---

## 5. 各实验族的具体修订方案

### E1. 论文四臂矩阵

**先重评，后补跑。**

#### 第一步：只读重评现有轨迹

1. 为每个 run 找到原始 bag、odom 话题、`meta.txt`、节点日志、参数和 `done`。
2. 按第 4 节重新计算覆盖率、共同时间段、共同 GT/检查点、位置和旋转 RPE。
3. 输出 `run_audit.csv`：哪些 run 完整、哪些仅有前段、哪些积压或丢帧、哪些配置不一致。
4. 不覆盖 [metrics.csv][metrics_csv] 和 [REPORT.md][paper_report]；新结果写入独立目录，例如 `experiments/paper_compare_v2/`。

#### 第二步：仅对关键缺口补跑

优先顺序：

1. NTU03/NTU01：补齐相同主干配置、完整 GT 覆盖和至少 3 次重复；
2. RTK：确认 600 s 完整覆盖和实际检查点集合，解决 FL2 内存窗口、播放积压和落盘干扰；
3. retail/room/move/test4：先做无 GT 的配对一致性和性能测试，不强行给绝对精度排名；
4. 论文主表若需精确排名，至少在 3 个有独立 GT 的序列上完成每臂 5 个有效 run，并报告 run 级不确定性。

#### 主指标

- 有 GT：官方 ATE、共同支持 paired ATE、RPE、首次失败时间；
- RTK：共同检查点绝对误差与覆盖率；
- 无 GT：相对差异和鲁棒性，不进入绝对 ATE 主榜；
- 系统：延迟、丢帧、内存和地图产出单独成表。

#### 可推翻旧结论的条件

若共同样本和重复 run 上，臂间配对差的 CI 落在预注册等效区间内，则应写成“在当前数据上不可区分”，而不是保留名次。若某臂因覆盖不足缺失关键时段，则该臂不能参与全序列排名。

---

### E2. B 的退化对抗与跨跑稳定性

旧 8 次实验只能作为 pilot。当前必须重新回答三个问题：

1. B 的视觉观测是否真正改善了 post-update 主干轨迹；
2. 改善是否来自视觉信息，而不是额外 CPU/线程/落盘变化；
3. 效果能否跨真实退化序列和重复运行复现，并降低失败率或误差离散度。

#### 实验设计

- 使用当前单体 B、当前 LIO 和统一标定；禁止把旧双节点结果与当前结果混算。
- 至少包含：原有裁剪 NTU 走廊作为历史桥接、未裁剪真实长廊/楼梯/开阔退化段、至少一个健康序列。
- 所有包从相同的 0 起点播放，不从bag中部直接初始化。
- 条件：LIO、B-compute-sham、B-inject-on。若当前代码支持，再单独做持久锚点开关和守卫开关的机制消融；不支持则先只做总效应，不同时改多个模块。
- 每序列先 3 对 pilot；主结论建议 10 对以上。按 ABBA 或随机顺序交错，串行执行。
- 关闭或隔离大规模 PCD 同步落盘对精度 run 的影响；地图保存另做 I/O 条件实验。

#### 主指标

- 预注册的全程 ATE 或基于 GT 的轨迹误差；若没有 GT，则以首次失败/LOST/reset 和外部测量为主；
- 终点误差只作为次要指标，必须保留统一定义、有效时段和异常帧处理；
- `t_fail`、最大跳变、最长无更新时间；
- 逐次配对改善率、对数误差方差和 MAD 的 bootstrap CI；
- 视觉接受率、过期率、实际注入次数、`dt`、修正量和速度异常；
- Compute-sham 与 LIO 的差，用于估计负载和调度噪声。

#### 判定

- 只有 B-on 相对 LIO 和 sham 都改善，且配对 CI 排除等效区间，才能称视觉观测有净收益。
- 若 B-on 与 sham 无差异，应优先检查约束是否生成、是否过期、是否被门控拒绝，而不是继续调大权重。
- 若只有均值下降、log 方差 CI 跨 0，不能再宣称“显著压缩不可复现性”。
- 健康序列需做非劣检验；若出现更大跳变或更早失败，即使退化段平均误差下降，也不能总体推荐。

---

### E3. home1/home3、InfoGate、GICP 与守护

必须把三个问题分开：

1. 近奇异 H 的数值爆炸是否被信息量门阻止；
2. 阻止坏更新是否能避免轨迹发散；
3. 旧 GICP/Trust 状态机的收益是否真实、可跨序列复现。

#### 当前生产路径：InfoGate on/off

- 固定当前代码和参数，只切换 InfoGate；若没有干净开关，增加一个仅控制该门的可回退参数，不改其他逻辑。
- 在 home1 上做多次配对，因为旧阈值是在该序列上诊断和标定的，所以 home1 只能算“拟合集复核”，不能作为泛化证据。
- 另选至少 2 个未参与阈值标定的退化/健康序列作为 holdout。
- 记录 `λ1`、cond、`n_eff`、H 求解结果、跳过帧、IMU 传播时长、Trust/LOST/reset、跳变和首次失败时间。
- 没有独立 GT 时，不得用“轨迹最终看起来正常”证明绝对精度；应使用已知检查点、外部几何或至少报告存活与内部安全事件。

#### 旧 GICP/Trust 状态机

旧状态机的参数和结论不能直接移植到当前生产分支。若决定重启，必须：

- 从对应历史 commit 重建可运行版本；
- 固定一个主要假设，例如“冻结期是否保护 Anchor”或“重锚种子年龄是否影响跳变”；
- 每次只改一个因素，并在未参与调参的序列上验证；
- 将“没有误触发”“没有把冻结轨迹钉死”“恢复时无跳变”作为独立安全指标。

否则只保留“该套复杂状态机在测试中净负收益，不应直接合入生产”的否定结论，不再继续引用单次 `59.9→28.4 m` 等数字。

#### 特别复核

连续少量帧“修正量为 0”就退出 LOST 的逻辑，需要单独做状态机单元测试和回放：构造持续近奇异、观测恢复、短暂误匹配和长时间无有效更新四类输入，确认不会把“没有求解”误判为“已经恢复”。

---

### E4. 时间同步、内外参与远场投影

这是所有视觉实验的前置测量，不应继续用算法 ATE 反推唯一时间偏移。

#### 时间同步

按 [LIDAR_CAMERA_TIME_SYNC_TIMESYNC_2026-12-04.md][time_sync] 的后续顺序执行：

1. 开启并记录相机 `ExposureStart`、`ExposureEnd`、`FrameStart/FrameEnd`（以固件实际支持为准），先确认 `nDevTimeStamp` 的事件语义和 tick 单位；
2. 绕过 ROS 驱动抓原始 UDP，记录 `udp_cnt`、`frame_cnt`、`time_type`、包时间戳和接收时刻，确定协议包组边界，不把它命名为物理扫描帧首；
3. 若仍需绝对物理相位，用逻辑分析仪同步记录 PPS、相机 Line2、ExposureActive 和必要的雷达 Sync 输入；
4. 在共同时基上估计时钟偏移、漂移和不确定度，并保存每次 bag 的标定结果。

主机回调时间只能诊断传输/调度延迟，不能当作曝光发生时间。完成前，不再反复用纸板命中率拟合“物理帧内 offset”。

#### 外参和远场验证

- 内参、畸变和 LiDAR–相机外参分别按图像区域和距离层报告重投影误差；
- 至少设置近场（约 2 m）和远场（建议 ≥8 m，并增加 15–30 m 检查点）；
- 目标应具有可独立测量的位置/法向，不能只用当前地图自身拟合；
- 报告 P50/P95 像素误差、系统性方向偏差、深度分层偏差和不同视场边缘的误差；
- 对时间偏移和外参做联合敏感性分析，避免把时间误差误吸收到外参或反之。

2 m 标定板结果只能证明板附近投影，不能证明远场精度。远场误差超过应用阈值时，应先修正标定，再解释视觉算法收益。

---

### E5. FL2 有/无图像消融

#### 先重评已有数据

1. 找到生成旧 JSON 的脚本版本；保留旧 JSON，不做覆盖式修补。
2. 若原始 `m1r*/m0r*_pose.txt` 和 GT 仍在，用当前评测库重新计算全程、去前 15 s、去前 30 s 和 10 s 分箱 ATE。
3. 为每个 run 输出 `ate_full`、`ate_steady`、`n`、时间范围、对齐变换和时间偏移；确认旧 `steady_list == ate_list` 是字段复制、旧脚本逻辑还是后处理造成。
4. 核对 [06_ate_by_time.py][fl2_bytime] 的分箱实现。当前它先计算全轨迹统一 SE(3) 对齐，再按 10 s 分箱，因此后段误差会受全程对齐影响；解释“增益全部来自起步段”时必须同时给出固定初始对齐或局部 RPE 的结果。

#### 当前版本重跑

- 使用同一 FL2 fork、同一 `vio.visual_map_window_sec`、同一保存策略和同一 bag；`img_en=1/0` 是唯一主变量。
- 先复现 NTU eee03 的 3 轮配对作为桥接，再扩展到至少 3 个有 GT 或独立外部参照的序列，每序列 5 对以上。
- 播放速率和 I/O 必须保证没有持续积压；若研究 1× 实时能力，则另设容量实验。
- 主指标建议为全程 ATE 和位置 RPE；起步 0–15 s、15 s 后和 30 s 后为预注册次要分段。
- 同时记录视觉特征数、跟踪失败、有效更新、轨迹覆盖、延迟和峰值内存。

#### 结论边界

即使重跑后仍显示稳态增益接近零，也只能说明这些序列和配置；不能写成“图像对稳态精度没有作用”。若有图像组主要改善起步锚定或防止跑飞，应把结论写成具体的失败模式和工况，而不是简单的“有用/无用”。

---

### E6. OctVox 代表点与闭环

若不再继续该方向，可以只保留“未证明有可测定位收益”并停止。若要用于论文或决定默认地图策略，必须重做。

#### 离线阶段

1. **严格留出**：至少实现两级：
   - 时间隔离：测试帧及前后预注册保护窗内的观测均不建图；
   - 访问/序列隔离：用另一趟、另一时间段或另一场景建参考图，避免同一轨迹前后帧共同看到同一表面。
   仅排除当前时间块不够，因为紧邻帧仍可贡献同一表面。
2. **位姿来源独立**：使用外部 GT、经独立检查点验证的 FL2 轨迹或测量参考；不能只用 A 自己的 `/lio/odom` 变换点云再评价 A。
3. **区分两种估计目标**：
   - 策略总效应：允许 A/B/C 因合并门不同而接受不同点集；
   - 代表点本身效应：输入相同观测、相同接受集和相同顺序，只改变最终代表点计算。
4. **控制密度**：报告点数、体素占用、每体素观测数和近邻尺度；D 的全量点云只作高密度几何参考，不与 A/B/C 直接比较公平性。
5. **评价真实几何**：除点到局部平面/中心距离外，增加到独立参考表面的法向距离、覆盖率、墙面分层和跨趟一致性。增量均值对原始观测残差的天然平滑优势必须单独说明。
6. **顺序敏感性**：原顺序、逆序和固定随机顺序各重放多次，量化 B/C 的顺序依赖。
7. **统计**：以序列/趟为独立单位，按空间块或时间块 bootstrap；不再把相邻帧或体素当作独立样本。

#### 闭环阶段

- A/B/C 使用相同起始地图、相同输入轨迹和相同落盘策略，当前代码各重复至少 3 次；正式结论需更多序列和配对 run。
- `fit_res`、`match_ratio`、内点数只作诊断；主指标为外部 GT/检查点 ATE、RPE、首次失败、跨趟几何误差和地图覆盖。
- 若闭环模块会修改轨迹，必须同时记录优化前后位姿，不能把各自地图的内部收敛当作绝对精度。

#### 判定

换用独立位姿后若 B−A、C−A 的配对 CI 仍跨零，应维持“无可测收益”。只有在多个独立序列上方向一致、效应超过密度/位姿噪声底且聚类 CI 排除零，才考虑修改默认代表点策略。

---

### E7. 旋转精修、B2/B3 与协方差

该方向若不继续，无需为旧实验大规模重跑；只需撤回“可上线”和“σ 可信”的表述。若重启，按以下顺序：

1. **协方差标定**：在独立标定序列上估计噪声，在留出序列上验证。报告估计 σ 与实测稳健 σ 的比值、误差分布、NEES/区间覆盖率和 clip 帧比例；不能用拟合数据和评价数据同一段。
2. **离线到在线**：离线 dump 重放只用于调试算法。在线实验必须比较原始 odom 与 `odom_rot_refined` 的同一时间戳输出，并记录延迟和丢帧。
3. **独立姿态参照**：NTU 的 IMU 积分只能作辅助；需要动捕/高精度姿态 GT，或经过独立标定的光纤/战术级 IMU 等参考。
4. **安全指标**：最大角跳变、错误方向修正、clip 饱和度、连续修正和失败恢复；不能只看 RMS，因为离群值会主导 RMS，而中位/P90 可能掩盖危险帧。
5. **停止条件**：若在线 RPE/ATE 无显著改善，或自报协方差仍不能校准，就不再调窗口和 clip 参数。

B2/B3 的历史结论同样只适用于已测场景。χ² 门是否在退化段自动打开，应使用独立退化标签和逐段接受率验证；`P_rot ≤1.1 mrad` 时，不能把“门控有变化”解释为“有足够信息纠正 yaw”。

---

### E8. 当前 A/B 性能、内存与 RK3588

旧数据不能代表当前单体 B。必须做两种实验。

#### A. 无积压的算法服务时间

- 降低播放速率、必要时分段输入，并确认队列年龄有界；
- 地图保存关闭、异步化或单独列为 I/O 条件；
- 每帧记录 `t_stamp / t_arrival / t_dequeue / LIO_start / LIO_end / vision_start / vision_end / inject / publish`；
- 报告 LIO、视觉前端、跟踪、BA/估计、注入、着色、落盘和总端到端的 median/P95/P99/max；
- 不能再用约 1 Hz 的视觉采样日志代表全部视觉帧；若只能抽样，必须明确抽样规则和覆盖率。

#### B. 1× 实时/在线容量

- 按目标平台真实绑核、Release、传感器负载和后台环境运行；
- 记录输入帧率、输出帧率、队列长度/年龄、主动丢帧、超时、Watchdog、最大积压和恢复时间；
- 端到端 odom 延迟可以包含排队，但必须命名为“系统响应延迟”，不能命名为纯计算耗时；
- 精度 run 若出现持续积压，应标记为受污染，并另跑无积压精度条件。

#### C. 内存与长期运行

- 记录 RSS 峰值、每数据秒增长、视觉地图点数、持有图像数、关键帧/锚点数、prune 次数和 OOM；
- FL2 明确区分原版、用户 fork、滚动窗口 12 s/60 s 等配置；
- A/B 记录地图、锚点、观测队列和 PCD 缓存的上限；
- 至少一条长序列跑到目标时长的 100%，并报告尾段内存和延迟，而不是只看前几分钟。

#### D. RK3588

- 当前 A/B 都需重测；x86/WSL 数据不能外推到 RK3588。
- 至少 3 次有效重复，正式结论建议 5 次；记录温度、频率、功耗模式和散热间隔。
- 同时给“可用帧率/覆盖率”和“最坏延迟”，不要只给平均 ms。
- 若 1× 无法实时，应给出可验证的降帧、`decimate`、`filter_rate`、backlog 和分辨率组合及其精度/覆盖率代价，而不是只报告“跑不动”。

---

### E9. 点云几何与颜色质量

#### 固定观测集离线重评

利用已保存的逐帧观测、位姿、RGB、深度和投影质量，在不重跑 SLAM 的情况下比较融合策略：

- 固定同一组观测和同一位姿版本；
- 所有方法使用相同 ROI、相同体素和相同渲染相机；
- 密度下采样、深度分层和 patch 级配对按 [POINTCLOUD_QUALITY_METRICS.md][quality] 执行；
- 报告 Q1 邻域半径、Q2 粗糙度 CV、Q3 固定半径异常点比例及覆盖率；
- 颜色指标只在栅格/重投影域计算，并先区分可见皮、皮后层和遮挡混合；
- 以独立扫描/独立区域为聚类单位，给 patch 级 CI 和方向一致率。

#### 在线端到端复核

固定观测离线结果不能替代在线结果，因为重跑会改变位姿和可见点。每个条件需保留原始观测或至少保留可追溯的逐帧点云，并重复运行以估计跨跑噪声。

文字间隙 P50、笔画宽度和梯度能量在现有渲染方法下曾出现饱和或不可复现。重新启用前必须先做方法验证：已知间距的合成靶标、不同分辨率/点密度/曝光下的敏感性，以及人工标注的高/低重影样本。未通过前只作为目检辅助，不进主评分。

---

### E10. 方案 C

以当前仓库代码重新建立基线，不沿用迭代 15 的数字作为当前性能。

#### 首轮只做测量，不改算法

- 固定 Retail_Street 和至少一个额外序列，使用独立 GT；若暂时没有独立 GT，只能把 LIO 称为参考轨迹，并明确其误差和共享 IMU 相关性。
- 分别报告 Sim3 ATE、SE3 ATE、尺度误差、路径长度比、位置/姿态 RPE 和起步段假速度/假位移。
- 报告 track ok/fail、跟踪失败率、关键帧数、BA 求解次数、IMU miss、初始化/重建次数、真实有效输出时长和延迟。
- 同一配置至少 3 次重跑；若声称确定性，需比较逐轨迹或逐帧差异。
- 单元测试继续作为回归门槛，但不能替代真实轨迹精度。

#### 融合门槛

在以下条件满足前，不进入主链路：

1. 至少 3 个独立序列上尺度和局部运动误差达到预注册目标；
2. 起步静止、低视差、曝光突变和跟踪丢失时有明确安全行为；
3. 与 LIO 融合的配对实验使用相同主干和 compute-sham，证明改善来自独立视觉信息而非负载变化；
4. 不把 C 的协方差当成与 LIO 独立；若共享 IMU，应使用保守协方差交集或统一状态估计，并做相关性敏感性分析。

若连续迭代仍无法降低跟踪失败和尺度错误，应停止端到端融合投入，只保留测试和诊断资产。

---

### E11. A 的约束质量与注入

A 的问题不只是“注入开关是否打开”，而是是否存在足够的可观测约束。重做时先只做诊断，不调大权重：

- 按健康、退化、转弯、弱纹理和深度缺失分段统计：跟踪特征、有效深度、内点、重投影 RMSE、空间散布、约束数、条件数和拒绝原因；
- 核对 A/B 的外参、时间偏移、坐标系和深度关联是否一致；不能用 B 的 `obs=133–179` 推断 A 也应有同样约束；
- 比较 LIO、A-compute-sham、A-inject-on 的同一 post-update 轨迹；
- 只有在真实退化段且约束数、空间分布和新息均合理时，才评估注入权重和 sigma；
- 健康段必须做非劣和跳变检验，不能以“设计上不注入”代替实测。

如果多个真实退化序列上仍然 `n=0–33` 且大多数帧被质量门拒绝，应停止把 A 作为退化定位方案，而不是继续只调注入比例。

---

## 6. 需要新增的数据集与外部验证

当前最大的缺口不是再多跑同一批 bag，而是缺少能区分“位置、姿态、绝对漂移和地图形变”的独立参照。建议新增：

1. **小规模高精度姿态 GT**：光学动捕或等效系统，覆盖静止、旋转、平移、弱纹理和快速曝光变化，用于旋转 RPE、协方差 NEES 和时间标定。
2. **真实退化序列集**：至少 3 类，如长直走廊、楼梯/天井、开阔弱约束区；每类包含健康对照、明确退化段和返回起点段。保留完整 IMU、原始图像、原始点云和标定。
3. **远场标定场**：在 ≥8 m 及更远位置设置可测量目标，验证外参和深度相关投影偏差。
4. **连续位置参考**：在 RTK 离散检查点之外，增加全站仪追踪、高精度 GNSS/INS 或运动捕捉，使 ATE、漂移率和首次发散时间不必只依赖少量检查点。
5. **跨趟地图参考**：同一场景至少两次独立扫描，其中一次作为参考地图，用于严格 leave-one-pass-out 的 OctVox/颜色/重影评价。
6. **同步事件记录**：相机曝光事件、原始 UDP 包信息，必要时加入硬件波形；所有新 bag 同时记录驱动 `LIVOX_HOST_TS`、时间戳类型和时钟源。

新数据应先冻结并完成传感器 QA，再用于算法比较。不能在同一序列上反复调参后仍称其为独立测试集；阈值标定集、验证集和最终 holdout 必须分开。

---

## 7. 建议的实施顺序

### 阶段 0：停止证据损失（最高优先级）

- 修改跑批产物管理：新 attempt、禁止删除旧结果、保存 manifest 和实际参数；
- 给 `done` 增加覆盖与积压报告，但不要把算法失败直接等同于脚本失败；
- 备份现有 metrics、JSON、日志、配置和轨迹；
- 建立当前可复现构建：记录并冻结主仓库与子模块 commit、处理未提交修改、确认 Release 二进制与源码一致。

### 阶段 1：先重评，不重跑 SLAM

- 统一轨迹读取、排序、去重、坐标系和 GT 补偿；
- 重算 NTU/RTK 的样本覆盖、共同支持、RPE 和检查点交集；
- 重算 FL2 图像消融的 full/steady/time-bin 账目；
- 对现有点云做固定观测或固定 ROI 的离线重评；
- 输出“可保留 / 需限定 / 证据不足 / 应撤回”的旧结论清单。

### 阶段 2：打通最小可信闭环

- 选一个健康序列和一个退化序列；
- 每序列跑 LIO、compute-sham、visual-on 共 3 对；
- 验证时间戳、位姿语义、实际参数、覆盖率、内部计时和落盘干扰；
- 确认分析器能生成 `coverage.json`、`metrics.json` 和配对报告，再开始扩大跑批。

### 阶段 3：关键结论复核

按顺序执行：

1. B 当前版本的退化配对实验；
2. InfoGate on/off 与跨序列 holdout；
3. FL2 当前 fork 的有/无图像配对；
4. 四臂共同样本重评和必要补跑；
5. 当前 A/B 的无积压耗时、1× 容量和内存测试。

### 阶段 4：论文或产品定型前的完整验证

- 多序列、多 run 的正式统计；
- OctVox 严格留出（仅在继续该方向时）；
- 独立姿态 GT、协方差校准和远场标定；
- RK3588 长稳、内存和真实在线测试；
- 方案 C 的独立 GT 基线与融合门槛评审。

任何一轮如果发现时间同步、外参、GT 补偿或输出坐标系错误，应暂停该轮算法比较，先修复测量链；不能通过调算法参数去拟合错误评测。

---

## 8. 统一结果报告模板

每个实验最终只发布一张主表和必要的分段附表。每行至少包含：

| 字段 | 要求 |
|---|---|
| run / attempt / commit | 可定位到唯一代码、二进制和参数 |
| 序列与场景 | 训练/验证/holdout、是否裁剪、是否重排 |
| 条件与开关 | 只改变的主变量，其余配置哈希一致 |
| 重复与配对 | run 数、配对方式、随机/交错顺序 |
| 时间与样本覆盖 | 时长、有效帧数、GT 点数、共同支持、最大空洞 |
| 主精度指标 | 定义、对齐方式、数值和 95% CI |
| 鲁棒性 | 失败、LOST/reset、首次失败时间、覆盖率 |
| 时延与资源 | 服务时间或排队延迟明确区分，P50/P95/P99、RSS/峰值 |
| 地图 | 点数/密度、ROI、覆盖率和适用指标版本 |
| 结论边界 | 可推广的场景、未测场景和不能得出的因果解释 |

结论建议使用以下句式：

> 在代码版本 `<hash>`、配置 `<hash>`、序列 `<ids>`、`<n>` 个有效配对 run、共同时间/GT 覆盖 `<coverage>` 下，新方法相对基线的主指标配对差为 `<Δ>`，95% CI `<...>`。因此在预注册等效/优效标准下判定为 `<改善/不可区分/变差>`。该结论不外推到 `<未测场景>`。

---

## 9. 完成定义

一次“修订重做”只有同时满足以下条件才可关闭：

- [ ] 代码、子模块、二进制、参数、标定和 bag 版本可追溯；
- [ ] 原始 attempt 未被覆盖，失败和不完整 run 均保留；
- [ ] 位姿坐标系、时间基准、GT 外参补偿和对齐方式经过独立检查；
- [ ] 报告输入/输出/GT 覆盖和缺失原因；
- [ ] 主指标、统计单位、重复数和等效 margin 在跑批前确定；
- [ ] 精度 run 不受持续积压和同步落盘阻塞污染，或这些因素被明确作为实验变量；
- [ ] 给出 run/序列级不确定性，而不是只有单次均值和排名；
- [ ] 负结果和算法失败没有被剔除；
- [ ] 旧文档中的过强数字已更新为带边界的表述；
- [ ] 新结论列出适用范围、未测场景和仍需的独立验证。

---

## 10. 证据索引

以下文件是本方案的主要依据。链接均指向当前仓库版本；历史结论仍需回到各自原始 run 和日志核实。

- 跑批与评测：[run_one.sh][run_one]、[paper_eval.py][paper_eval]、[odom_vs_gt.py][odom_gt]、[rtk_traj_prep.py][rtk_prep]、[rtk_per_checkpoint.py][rtk_cp]、[latency_probe.cpp][latency_probe]
- 历史汇总：[experiments/README.md][exp_readme]、[paper_compare/REPORT.md][paper_report]、[metrics.csv][metrics_csv]、[exp_records.md][exp_records]
- FL2 消融：[05_analyze.py][fl2_analyze]、[06_ate_by_time.py][fl2_bytime]、[fl2_img_ablation_result.json][fl2_result]
- A/B/C：[visual_a_app.cpp][a_app]、[visual_b_app.cpp][b_app]、[visual_b_ntu.yaml][b_ntu]、[visual_a_ntu.yaml][a_ntu]、[方案 B README][b_readme]、[方案 C README][c_readme]
- 配置：[NTU.yaml][ntu_yaml]、[retail_lio.yaml][retail_yaml]、[lio_move.yaml][move_yaml]、[livox_360_visa.yaml][visa]、[livox_360_visa_off.yaml][visa_off]
- OctVox：[01_build_maps.py][oct_build]、[02_evaluate.py][oct_eval]、[05_closed_loop.sh][oct_closed]、[OCTVox_UPDATE_AUDIT.md][oct_audit]
- 方法学：[POINTCLOUD_QUALITY_METRICS.md][quality]、[REPLAY_REPRODUCIBILITY.md][replay]、[RK3588_DEPLOY_AND_BENCH.md][rkbench]
- 时间同步：[LIDAR_CAMERA_TIME_SYNC_TIMESYNC_2026-12-04.md][time_sync]

[run_one]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/scripts/paper_matrix/run_one.sh
[paper_eval]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/scripts/paper_matrix/paper_eval.py
[odom_gt]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/tools/odom_vs_gt.py
[rtk_prep]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/tools/rtk_traj_prep.py
[rtk_cp]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/tools/rtk_per_checkpoint.py
[latency_probe]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/tools/latency_probe_cpp/src/latency_probe.cpp
[exp_readme]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/README.md
[paper_report]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/paper_compare/REPORT.md
[metrics_csv]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/paper_compare/metrics.csv
[exp_records]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/exp_records.md
[fl2_analyze]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/fl2_img_ablation/05_analyze.py
[fl2_bytime]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/fl2_img_ablation/06_ate_by_time.py
[fl2_result]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/fl2_img_ablation_result.json
[a_app]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/solution_a_lightweight/super_livo_visual_a/src/app/visual_a_app.cpp
[b_app]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/solution_b_tight_coupled/super_livo_visual_b/src/app/visual_b_app.cpp
[b_ntu]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/solution_b_tight_coupled/super_livo_visual_b/config/visual_b_ntu.yaml
[a_ntu]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/solution_a_lightweight/super_livo_visual_a/config/visual_a_ntu.yaml
[b_readme]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/solution_b_tight_coupled/README.md
[c_readme]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/solution_c_high_precision_vio/README.md
[ntu_yaml]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/third_party/Super-LIO/src/super_lio/config/NTU.yaml
[retail_yaml]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/config/retail_lio.yaml
[move_yaml]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/common/super_livo_common/config/lio_move.yaml
[visa]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/config/livox_360_visa.yaml
[visa_off]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/config/livox_360_visa_off.yaml
[oct_build]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/octvox_ablation/01_build_maps.py
[oct_eval]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/octvox_ablation/02_evaluate.py
[oct_closed]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/experiments/octvox_ablation/05_closed_loop.sh
[oct_audit]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/docs/OCTVox_UPDATE_AUDIT.md
[quality]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/docs/POINTCLOUD_QUALITY_METRICS.md
[replay]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/docs/REPLAY_REPRODUCIBILITY.md
[rkbench]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/docs/RK3588_DEPLOY_AND_BENCH.md
[time_sync]: file:///wsl.localhost/Ubuntu-22.04/home/ywj/git/Super-LIVO/docs/LIDAR_CAMERA_TIME_SYNC_TIMESYNC_2026-12-04.md
