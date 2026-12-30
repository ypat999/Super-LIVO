# 方案 B 专利规划（供外部专利 agent 咨询）

> 检索日期：2026-12-30；修订日期：2026-12-30（第二轮：已对照源码核实外部 agent 长文本中的 B4/B5 数学与回滚疑点，并补充核实新增对比文件）。
> 以下为公开网络预检索与基于源码的创新点归纳，不等同于正式查新/FTO。定稿前建议在 CNIPA、Incopat/Wisdom、Espacenet 用分类号（G01S17/86、G01C21/16、G06T7/73 等）复核，并核对最接近专利的完整权利要求书与同族。

## 0. 本轮核实结论与布局调整（先看）

对照 `solution_b/super_livo_visual_b` 源码核实后，外部 agent 的建议总体成立，但有两处需按真实实现收窄口径：

1. **主申请转向 B4+B5**：不再以“双通道 LIVO 架构”或“体素 patch 地图”为申报主线，改为“等效光度观测压缩 + ESKF 状态安全提交”的完整处理链。B1 仅作观测输入背景，B3 不再作为核心创新点。
2. **B4 的准确表述**：实现不是逐像素相关噪声矩阵白化/Cholesky 白化，而是“逐像素按 `sigma_gray^2` 白化 + 按 patch 样本数（`correlation_inflation`，默认 25）做标量方差膨胀”；再做 6×6 信息矩阵特征分解、按 `lambda <= 1e-10*max(1, lambda_max)` 丢弃弱方向、最多保留 6 个等价行。保留子空间内 `Hbar^T Hbar = P_ret A^T A`、`Hbar^T rbar = P_ret A^T r_w`；白化全残差平方和单独以 `raw_cost` 保存并用于总代价与非增守卫。**避免在专利中声称“完整相关协方差白化”或“回到原始像素空间重算代价”**，改写为“基于 patch 样本数的相关方差膨胀 + 有效秩等效光度观测压缩 + 完整加权残差代价保留”。
3. **B5 的准确边界**：`state_before/P_before/gravity_before` 的恢复、`final_*` 重算、holdout/样本审计重算均完整；但 ESKF 的 `fw_R_/fw_p_/fw_v_/forward_time_` 仅条件重锚，`last_obs_time_/need_converge_/last_iters_/last_dx_inf_/last_qk_finite_` 不回滚，帧认领 `ImageClaimRegistry` 与 `colored_map_` 地图/锚点新增也不随回滚撤销。因此“事务式安全提交”限定为**视觉观测对 ESKF 主状态（R/p/v/bg/ba/g）与协方差的原子提交**，不宣称帧认领、地图写入、时间戳一并回滚（除非后续改代码补齐）。
4. **申报优先级**：
   - **P0 主申请**：B4+B5（等效光度观测压缩与安全提交）；
   - **P1 第二申请**：B2（持久锚点失配状态机，辅以 B10 时序约束）；
   - **P2 从属/储备**：B6 降为主申请/第二申请的从属特征（两档位姿修正信任域）；B7、B8 暂不优先单独申报；
   - **P3 不单独申请宽泛独权**：B1、B3、B9；A/B 分开布局。

## 1. 方案定位

B 方案（`solution_b/super_livo_visual_b`）是在 Super-LIO 主干的同一 18 维 ESKF 内引入视觉观测的紧耦合视觉辅助定位方案：不做独立 VIO、不维护第二套位姿估计器，视觉只产生带时间语义与协方差的残差/雅可比，更新主干 ESKF，由主干继续拥有唯一米制地图与主导航状态。

与 A 方案（轻量、可插拔、增量注入）相比，B 的特点：

- **双通道视觉观测**：持久 2D-3D 锚点几何重投影 + 固定参考 patch 直接光度；
- **多层安全机制**：NIS/秩/预算门控、非增代价约束、位姿增量守卫、失败回滚、shadow 模式；
- **LiDAR 退化签名驱动的视觉提交信任域**；
- **旋转修正支路**（深度辅助相对旋转 + 因果滑窗因子图）；
- **因果在线多视角着色**与有界世界系光度地图。

## 2. B 方案创新点拆解（基于源码）

| 编号 | 创新点 | 代码依据 |
|---|---|---|
| B1 | 几何 + 直接光度双通道视觉观测统一进 18 维 ESKF：持久 2D-3D 锚点重投影 + 固定参考灰度 patch 直接光度残差 | `include/super_livo_visual_b/visual_update.hpp`、`persistent_anchor_store.hpp`、`photometric.hpp` |
| B2 | 持久锚点失配状态机：弱接受（方差放大）→ 连续失配隔离 → holdout 检验恢复；帧级全局失配比例保护；`map_epoch` 管理 | `persistent_anchor_store.hpp` |
| B3 | 体素 patch 特征地图：世界点 + 固定参考 patch 按体素键存储，投影后局部 ZNCC 匹配得亚像素 2D-3D 对应，不跨帧维持 KLT ID、不重做深度关联，可选光度 GN 精修 | `voxel_patch_map.hpp` |
| B4 | 直接光度 patch 更新：曝光模型 `ref = gain·I + bias` 用全部非 holdout 地图 patch 的样本全局线性最小二乘拟合一次后冻结、不进 ESKF 状态；patch 像素先按 `sigma_gray^2` 白化并按 patch 样本数做相关方差膨胀（默认 25），再对 6×6 信息矩阵做特征分解、丢弃 `lambda <= 1e-10*max(1,lambda_max)` 的弱方向，压缩为 ≤6 维等价观测块，保留子空间内 `HᵀH`、`Hᵀr` 及完整白化残差代价 `raw_cost`；光度 H 仅前 6 列（位姿子空间）非零；源帧留出集（modulo split）防评估泄漏 | `photometric.hpp`、`patch_map_builder.hpp`、`visual_update.cpp` |
| B5 | 可回滚的安全更新机制：单观测 NIS、联合 NIS、位姿秩检查、最小观测数、patch RMS/NIS/预算门控；`require_nonincreasing_cost` 以完整白化代价判定非增；位姿平移/旋转增量守卫；失败调用 `RollbackToState` 恢复更新前状态、协方差、重力并重算 `final_*`/holdout/审计；shadow 影子模式；ExternalCallArbiter/ImageClaimRegistry 防一图多帧（注：认领/地图写入不在 ESKF 状态事务内） | `visual_update.hpp`、`visual_update.cpp`、`ESKF.cpp`、`types.hpp` |
| B6 | LiDAR 退化签名驱动的视觉提交闸门：对 LiDAR 6×6 位姿信息矩阵求特征值/条件数，健康时收紧视觉修正上限、退化时放宽（两档位姿修正信任域），无信息按退化处理 | `runtime/visual_commit_policy.hpp` |
| B7 | 深度辅助相对旋转 + 因果滑窗旋转因子图：已知帧间平移联立求解旋转与平面逆深度（避免纯旋转假设偏差）；滑窗内视觉因子 + 锚定 LIO 一阶先验 + 二阶差分平滑 + clip/slew 信任域，世界系左乘修正 | `rotation_estimator.hpp`、`rotation_refiner.hpp` |
| B8 | 因果在线多视角颜色融合：每点最多 9 个视角按相机中心距离 Top-K，中值融合 RGB，仅用已到达的历史图像 | `online_view_fusion.hpp` |
| B9 | RGB 联合 KLT 与位姿预测引导：三通道颜色结构张量角点检测（纯直边保持秩 1 避免误检）、LIO 位姿预测作 LK 初值并可回退标准 LK、LSSD patch 验证 | `image_frontend.hpp` |
| B10 | 固定源-宿主相对运动约束：图像/源位姿与宿主位姿的 `RelativeMotion` 在首次线性化时固定，随宿主修正一同变换，不改历史状态、不重传播 | `types.hpp` |

## 3. 现有专利/文献对照与覆盖评估

### 3.1 方案 B 主要对照

| B 技术点 | 最接近现有技术 | 重复风险 | 判断 |
|---|---|---|---|
| B1 几何+光度双通道 | R3LIVE / R3LIVE++、FAST-LIVO、ROVIO、Photometric Patch-based VIO（Zheng 2017）、**CN121804492B**（虚拟体素地图 + 直接/半直接视觉更新）、**CN119756351B**（自适应混合重投影+光度残差）、**CN119178427A**（待核验，外部 agent 称 ESIKF 重投影+光度优化） | 高 | 双通道联合进入激光惯性滤波本身已有较强现有技术，不宜单独作宽泛独权；作为主申请观测输入背景 |
| B2 持久锚点失配状态机 | 通用 2D-3D 锚点/PnP 地图、MSCKF、CN117876489B 滑窗特征深度管理 | 中 | 锚点持久化本身公知；“弱接受→连续失配隔离→holdout 恢复 + 帧级全局失配保护 + map_epoch”较具体，建议作为第二件申请核心 |
| B3 体素 patch ZNCC 地图 | FAST-LIVO/FL2 稀疏 patch、ZNCC 匹配、体素地图、**DGV-DLIVO**（LiDAR 锚定持久 patch+预测投影+ZNCC）、**CN121804492B**（虚拟体素地图+参考图像块） | 很高 | 不再作为核心创新；仅保留“体素键保存固定参考 patch、按体素直接生成 2D-3D 观测、不维持跨帧 KLT ID/不重做深度关联”作具体从属细节，待全文对照后再定 |
| B4 光度 patch 等效信息压缩 + 冻结曝光 | Photometric Patch VIO、ROVIO、在线光度标定 SLAM、CN121804492B（参考图像块光度误差） | 中低 | gain/bias 在线估计与 patch 光度残差已公知；但“patch 级相关方差膨胀 + 6×6 特征分解有效秩压缩 ≤6 维等价观测块 + 保留完整白化代价 + 冻结曝光不进状态”未见单篇完整覆盖，是主申请核心 |
| B5 事务式安全提交/回滚/位姿守卫/shadow | 鲁棒滤波中的卡方门控、回滚/一致性检查、CN121804492B（IESKF 更新） | 中 | 单个门控常见；“观测级/联合 NIS + 秩检查 + 原始完整代价非增 + 位姿增量守卫 + 状态/协方差/重力回滚 + shadow”组织为事务式更新流程较具体，与 B4 组合为主申请核心；回滚范围需按源码限定 |
| B6 退化签名驱动两档信任域 | CN120489109B（退化检测+视觉惯性/激光切换）、CN119758352B（待核验，置信因子自适应融合）、南开《自适应抗退化的激光惯性视觉融合定位方法》、可定位性融合专利、SA-LIVO、**DGV-DLIVO**（退化方向引导视觉子空间选择性融合） | 高 | “按退化调视觉权重/子空间融合/模式切换”已有较多现有技术；B 的窄区别是“不调权重/协方差，只切换视觉位姿修正上限（信任域）”，创造性风险中偏高，降为从属特征 |
| B7 旋转支路 | 滑窗因子图、旋转平滑先验、PnP+RANSAC | 高（单看） | 视觉因子+先验+二阶差分平滑是通用套路；“已知帧间平移联立逆深度求相对旋转 + clip/slew”可作从属细节 |
| B8 因果 Top-K 中值多视角着色 | CN117237789B、EP4086851、用于点云着色的方法和系统、多视角点云着色文献 | 中高 | 多视角融合着色成熟；“在线因果、逐点 Top-K 按相机距离选视角、中值融合、定长视角槽”是具体在线实现，宜作从属或单独小专利 |
| B9 三通道颜色结构张量角点 | 彩色 KLT/颜色梯度角点文献 | 中低 | “三通道结构张量求和、纯直边保持秩 1 避免误检”较具体且有可解释技术效果，值得补检后作为从属亮点 |
| B10 相对运动约束 | MSCKF 状态增广、外参/时延标定、A 的相对运动思路 | 中 | 工程化约束，适合从属 |

### 3.2 主要对比文件清单

- R3LIVE（arXiv 2109.07982）、R3LIVE++（arXiv 2209.03666）
- LIC-Fusion（arXiv 1909.04102）
- FAST-LIVO / FAST-LIVO2
- Photometric Patch-based Visual-Inertial Odometry（Zheng et al., ICRA 2017）
- ROVIO
- SA-LIVO（arXiv 2606.25699）
- DGV-DLIVO（arXiv 2611.22385）
- FREE-LIVO（arXiv 2611.07463）
- Rollvox（IEEE 10342172）
- OmniColor（arXiv 2404.04693）、LVBA（arXiv 2409.10868）
- 南开《一种自适应抗退化的激光惯性视觉融合定位方法》（公布 2026-06-04）
- 《一种基于可定位性融合的激光雷达-惯性-视觉紧耦合SLAM方法》（公布 2026-08-05）
- 《鲁棒的激光-视觉-惯性融合SLAM方法》
- 《一种基于多传感器融合的SLAM位姿估计系统及方法》
- 《一种基于多传感器融合的定位方法、装置和存储介质》
- 《一种基于视觉激光雷达惯性紧耦合的定位建图方法》
- CN117876489B《用于视觉惯性点云融合SLAM系统的滑动窗口优化方法》
- 《一种基于滑动窗口优化的RGBD和IMU混合跟踪注册方法》
- CN117237789B《基于全景相机和激光雷达融合生成纹理信息点云地图方法》
- EP4086851A1 Occlusion detection for laser scan-point coloring
- 《用于点云着色的方法和系统》（201980044783）
- 《点云着色处理方法、装置、设备和存储介质》（202510192701）
- 《一种激光雷达与摄像头协同处理系统》
- SA-LIVO 等 2026 年文献需作为学术现有技术同等对待。

#### 3.2.1 本轮新增/复核的对比文件（核实状态）

| 文献 | 公开/申请信息（已核实部分） | 与 B 的关系 | 核实状态与限制 |
|---|---|---|---|
| **CN121804492B**《基于虚拟体素地图的视觉-惯性-激光融合定位方法及系统》 | 杭州云箭智融；申请 2026-01-20，公布 2026-04-07，授权 2026-10-30 | 虚拟体素地图缓存相机可视性、投影分数选相机、成熟体素点投影建视觉误差模型；覆盖 B1/B3 基础结构 | 已核实存在、摘要/权利要求 1 概貌；**外部 agent 所称“参考图像块、直接法 IESKF 光度更新、半直接法光流/三角化/重投影”未从已获取摘要/权 1 文本完全确认，需补完整说明书/权利要求核验** |
| **CN119756351B**《基于自适应混合视觉残差的单目视觉惯性里程计定位方法》 | 河海大学；申请 2025-03-05，公布 2025-04-04，授权 2025-04-29 | 特征重投影残差 + 强梯度区域光度残差，按条件选择光度/混合残差，后端滑动窗口图优化 | 已核实（摘要/权 1）；说明 B1“几何+光度混合”非新组合，但其为图优化非 ESKF，未覆盖 B4/B5 |
| **CN120489109B**《一种应用于退化环境的LiDAR-惯性-视觉融合SLAM切换定位方法》 | 太原理工大学；申请 2025-07-17，公布 2025-08-14，授权 2025-10-13 | 退化检测 + 视觉惯性/激光位姿切换 + 因子图 | 已核实（摘要/权 1）；对 B6 宽泛“退化驱动”构成威胁，但未覆盖两档位姿修正上限信任域及 B2 锚点状态机 |
| **DGV-DLIVO**（arXiv:2611.22385） | arXiv abs 页面显示 Submitted on 17 Nov 2026（v1，cs.RO，Junrui Zhang），GitHub `0RayZhang0/DGV-DLIVO` | 利用 LiDAR 退化方向选择视觉区域、LiDAR 锚定视觉关联、退化子空间选择性融合 | 已核实 v1 标题/摘要；**外部 agent 所称“v2 2026-12-29”未在 abs 页面确认（仅见 v1）**；v1 已是检索日前现有技术，对 B3/B6 威胁高 |
| CN119178427A | 外部 agent 提供，称 ESIKF 中先重投影再光度优化 | B1 | **未检索到公开页，待补全文/公开页核验**，暂不作为已核实结论依据 |
| CN119758352B | 外部 agent 提供，称视觉/LiDAR/IMU 置信因子自适应融合 | B6 | **未核实，待补全文** |
| CN112384891B | 外部 agent 提供，称多图像视角点云着色+鲁棒融合 | B8 | **未核实，待补全文** |
| CN119579780A | 外部 agent 提供，称相机-LiDAR 时间同步+点云着色 | B8 | **未核实，待补全文** |

### 3.3 B4/B5 源码核实笔记（专利撰写的事实约束）

**B4（`photometric.hpp` / `visual_update.cpp` / `patch_map_builder.hpp`）**

| 核查项 | 源码事实 | 撰写建议 |
|---|---|---|
| 白化方式 | 逐样本方差 `sigma_gray^2 * max(1, correlation_inflation)`，对角白化；建图时 `correlation_inflation = (2r+1)^2`（r=2 → 25），是 patch 级全相关保守膨胀模型，非完整像素相关矩阵/Cholesky 白化 | 写“基于 patch 样本数的相关方差膨胀后的对角白化”，不要写“完整相关噪声白化” |
| 有效秩 | 对白化后 `A∈R^{n×6}` 求 `info=A^T A`，`SelfAdjointEigenSolver`；`max_eig=max(1.0, λmax)`；丢弃 `λ <= 1e-10*max_eig`；保留行 `sqrt(λ)v^T`，最多 6 行 | 独权限定“特征分解 + 相对/绝对下限阈值 + 保留维数不超过位姿维数 6” |
| 压缩保持量 | `Hbar^T Hbar = P_ret A^T A`、`Hbar^T rbar = P_ret A^T r_w`；正交残差分量不进入 `rbar`，但 `raw_cost = r_w^T r_w` 单独保留 | 写“保留被保留子空间的信息矩阵与信息向量，并额外保留完整白化残差平方和作为代价校验量”；不要说“保留全部 r^T r 在 rbar 中” |
| 代价定义 | `photometric_weighted_cost += info.raw_cost`；`photometric_eskf_cost += info.r.squaredNorm()`；`total_cost = geometric_weighted_cost + photometric_weighted_cost`；注释禁止用压缩 r 范数替代 raw_cost；`photometric_cost` 仅为未白化原始残差平方和（审计） | 非增代价守卫基于“压缩前完整白化代价（raw_cost）”；不是回到原始像素空间重算，但数学等价于白化残差平方和 |
| 状态维度 | `sample.H.block<1,6>(0,0) = gain*dI_du*J_center`，其余 12 列（v/bg/ba/g）为 0；仅 6 维位姿子空间被光度观测修正 | 独权明确“光度观测仅作用于位姿子空间，因此压缩维数上界为 6”；若将来扩展到其他状态需重新定义 |
| 曝光模型 | `I_model = gain*I_current + bias`；用全部非 holdout map patch 全部有效样本全局线性最小二乘（`reference ≈ gain*current+bias`），跳过 holdout 源帧；`n<16 || zz<=1e-6` 或退化/不合理时回退 `gain=1,bias=0`；`frozen=true`；`prepareVisualFrame` 拟合一次，迭代/最终评估/回滚后评估共用 | 从属限定“基于非 holdout 地图 patch 样本全局最小二乘拟合，单帧拟合一次并在该帧所有迭代与提交/回滚验证中冻结复用，不进入 ESKF 状态” |
| 鲁棒核 | 光度路径未见 IRLS/Huber 等鲁棒权重；顺序为：残差/雅可比 → 方差膨胀白化 → patch RMS 拒收 → patch NIS（基于 `P_before` 逐样本求和，阈值 app 2500）拒收 → 6×6 特征分解秩压缩 → 预算截断（app 48）→ 组装更新 | 不要写“先压缩后鲁棒加权”；可写“先做 patch 级 RMS/NIS 剔除，再对通过门控的 patch 做秩压缩” |

**B5（`visual_update.cpp` / `ESKF.cpp` / `runtime/visual_commit_policy.hpp` / `app/visual_b_app.cpp`）**

| 核查项 | 源码事实 | 撰写建议 |
|---|---|---|
| 保存/恢复范围 | 保存 `state_before/P_before/gravity_before/host_before`；回滚 `RollbackToState` 恢复 R/p/v/bg/ba/g 与 P（对称化）；重算 `state_after/P_after/gravity_after/final_*/holdout/样本审计`，`final_cost_at_restored_state=true`，保留 `candidate_*` | 独权限定“保存更新前状态、协方差与重力；失败时恢复并重算评估指标” |
| 迭代固定观测 | 首轮用 `P_before` 做观测级 NIS；之后固定已接受观测索引（`fixed_indices/fixed_photometric_indices`），不再重跑 patch RMS/NIS 门控；若观测变为非法则 `callback_ok=false` | 从属可写“首轮门控后锁定观测集合，后续迭代不再因位姿变化重跑观测级门控” |
| 非增代价容差 | `require_nonincreasing_cost`，tolerance `1e-9*max(1, |initial_total_cost|)`；`max_final_cost` 默认负值关闭；位姿平移/旋转守卫默认 `-1` 关闭（app 由 commit policy 覆盖） | 写“最终总代价不高于初始总代价（含数值容差），且位姿变化量不超过阈值” |
| 回滚边界 | `fw_R_/fw_p_/fw_v_/forward_time_` 仅在 `forward_time_<0 || current_obs_time_+0.2>=forward_time_` 时重锚（lag 大时不回头拉，避免时间断档）；`last_obs_time_/need_converge_/last_iters_/last_dx_inf_/last_qk_finite_` 不回滚；`UpdateObserveFull` 成功后 `last_obs_time_` 已推进不回退 | 权利要求只主张“ESKF 主状态与协方差的事务式提交”；时间/诊断缓存、帧认领、地图写入不在事务内，避免过度声称 |
| 应用层事务边界 | `visual_b_app.cpp` 调用 `apply` 后无论接受/回滚都会基于提交前 `host` 生成并添加 `PhotometricObservation` 到 `colored_map_`；`ImageClaimRegistry::claim` 为消费记录，回滚不撤销；`FrameUpdateController::onExternalObserve` 用 `ExternalCallArbiter`+claim 防重复，app 路径未使用 controller | 从属“图像帧唯一认领/一图多帧防护”可作为独立安全特征，但不要写“认领与地图写入随 ESKF 事务回滚” |
| B6 实现 | 6×6 LiDAR 位姿信息矩阵对称化特征分解；`min_eigen_ratio=max(0,min_eig)/max(1,|max_eig|)`；退化条件 `min_eig<=1e-12 || min_eigen_ratio<1e-3 || cond>1e3`；无信息按退化；健康/退化上限 0.10m/2° 与 0.50m/10°；默认 `enabled=false`；只覆盖 `UpdateOptions` 守卫，不改权重/协方差 | 作为从属：不改变视觉权重或协方差，仅切换候选更新可提交的位姿修正上限；必须在 `commit_policy.enabled` 启用后生效 |

## 4. “东西多点能否提高申请成功率”

**不能简单划等号，要分两层看。**

有利一面：
- 独权放入更多相互配合的技术特征，单篇对比文件更难整体覆盖，新颖性/创造性答辩空间更大；
- B 有多个可量化技术效果（退化方向补足、防误更新回滚、光度信息等价压缩降维、旋转漂移抑制、着色因果在线）；
- 实施例丰富，说明书支持度好，答辩时可从说明书提取特征修改权利要求。

不利一面：
1. 保护范围变窄，竞争对手少做一个特征即可规避，商业价值下降；
2. 单一性风险：B 实际包含视觉更新、旋转修正、在线着色、前端跟踪多条独立路线，塞进一件申请易被要求分案；
3. 清楚性与支持风险：特征越多，权利要求越难简要清楚，说明书需逐一支持，审查意见增多；
4. “常规组合”驳回风险：审查员会做组合检索；若每个子特征都有对比文件，仅靠简单叠加难说服创造性，必须证明特征间协同作用；
5. 必要技术特征问题：非必要特征写进独权会不必要限缩保护。

**结论**：B 的“东西多”是素材优势，不是授权率本身。正确做法是**分层布局**——挑 1 个协同性最强、单点对比文件覆盖最弱的组合做独权，其余做从属或分案。

## 5. 建议的核心保护点（按第二轮核实修订）

### 5.1 主申请独权（P0：B4+B5 等效光度观测压缩与安全提交）

建议名称：《一种基于等效光度观测压缩与安全提交的视觉辅助激光惯性状态更新方法及系统》。独权按处理链写，不按源码模块堆功能：

| 步骤 | 技术内容 | 对应 |
|---|---|---|
| S1 | 获取激光惯性系统的当前状态及关联图像观测 | B1 背景 |
| S2 | 构建几何重投影观测与光度 patch 观测，统一进入 18 维 ESKF 更新 | B1/B4 |
| S3 | 对光度 patch 在线估计增益与偏置，单帧拟合一次并在本轮更新中冻结、不作为滤波状态 | B4 |
| S4 | 对 patch 像素残差按 patch 样本数做相关方差膨胀并白化 | B4 |
| S5 | 对白化后的 patch 位姿雅可比做有效秩分解（特征分解、弱方向阈值剔除），压缩为不超过 6 维的等效光度观测块，保留所保留子空间的信息矩阵/信息向量，并单独保留完整白化残差代价 | B4 |
| S6 | 将压缩后的光度观测块与几何重投影观测共同生成 ESKF 候选更新 | B1/B5 |
| S7 | 对候选更新执行观测级/联合 NIS、有效观测秩、位姿变化量及基于完整代价的非增性检查 | B5 |
| S8 | 全部通过则提交候选状态；否则恢复更新前的 ESKF 主状态、协方差及重力并重算评估指标 | B5 |

该组合的协同逻辑：B4 把“大量 patch 像素行”变为低维等价信息块以降低矩阵开销，B5 用未压缩的完整白化代价做非增校验防止压缩后模型偏差放大，二者共同构成“信息等价压缩 + 完整代价兜底 + 事务式提交”，比单写双通道或单写门控更难被单篇覆盖。

### 5.2 从属权利要求（主申请内）

1. 像素相关方差膨胀：按 patch 采样点数确定 `correlation_inflation`（如 `(2r+1)^2`）并对该 patch 全部样本使用同一膨胀方差（B4）；
2. 有效秩阈值：`lambda <= 1e-10*max(1, lambda_max)` 方向丢弃，保留行构造为 `sqrt(lambda)*v^T`、残差投影 `rbar=(Av)·r_w/sqrt(lambda)`，保留维数 ≤6（B4）；
3. 完整代价：压缩前白化残差平方和 `raw_cost=r_w^T r_w` 作为总代价组成部分，非增守卫不得用压缩后的 `||rbar||^2` 替代（B4/B5）；
4. 曝光冻结：基于全部非 holdout 地图 patch 样本全局最小二乘拟合 `reference≈gain*current+bias`，样本不足/退化时回退 `gain=1,bias=0`，该帧迭代/提交/回滚评估复用同一冻结值（B4）；
5. 首轮门控后固定已接受观测集合，后续迭代不再因位姿变化重跑观测级门控，仅校验观测仍合法（B5）；
6. 事务式回滚：保存更新前 `state/P/gravity`，失败时恢复并重算 `final_*`、holdout 与样本审计，保留候选诊断字段（B5）；
7. 位姿增量守卫 + 影子模式：`shadow` 仅计算不提交，返回 `SHADOW_OBSERVATION_ONLY`（B5）；
8. 图像帧唯一认领/防一图多帧：`ExternalCallArbiter` + `ImageClaimRegistry`（B5，注明不随 ESKF 事务回滚）；
9. LiDAR 退化签名两档信任域（B6，见 5.3 降级说明）；
10. 固定源-宿主相对运动约束（B10）；
11. 源帧留出集 modulo split（B4）。

### 5.3 第二申请（P1：B2）+ 储备/降级点

- **第二申请独权**：《一种基于多级失配判定与独立验证的持久视觉锚点管理方法》，核心 B2：弱失配保留并放大方差 → 连续失配隔离 → 隔离后不立即重接纳 → 独立 holdout 观测检验恢复 → 帧级失配比例超限整帧不提交 → `map_epoch` 隔离旧地图锚点；辅以 B10 时序约束。需明确每个状态转换的判定条件与时间/次数窗口。
- **B6 降级**：不再单独主张“按退化调视觉权重/子空间融合/模式切换”。仅保留窄区别：**不改变视觉观测权重或协方差，仅根据 LiDAR 6×6 位姿信息矩阵特征值/条件数切换候选更新可提交的位姿修正上限（健康 0.10m/2°，退化 0.50m/10°，无信息按退化）**，作为主申请或第二申请的从属；是否足以支撑独立申请待补充对比实验后再定。
- **B7/B8 储备**：B7 的“已知帧间平移联立逆深度求相对旋转 + 因果滑窗 + 世界系左乘修正”、B8 的“在线因果 + 每点定长 Top-K 视角槽 + 中值融合”先写入说明书实施例/技术储备，不立即单独申请；B8 若商业价值足够可另案，但需实验证明相对均值/单视角在遮挡、曝光变化、位姿误差下的优势。
- **B1/B3/B9 不单独申请宽泛独权**：B1 仅作主申请输入背景；B3 仅保留“体素键保存固定参考 patch 并按体素直接生成当前帧 2D-3D 观测、不依赖跨帧 KLT ID/不重复深度关联”的具体从属细节；B9 仅作前端从属细节。

### 5.4 术语建议（替代旧表述）

| 旧表述 | 建议专利术语 |
|---|---|
| 秩感知白化压缩 | 有效秩等效光度观测压缩 / 基于有效秩的光度观测信息等价降维 |
| 像素相关噪声白化 | 基于 patch 采样点数的相关方差膨胀白化（保守膨胀模型） |
| 完整事务回滚 | ESKF 主状态与协方差的事务式安全提交（限定范围） |
| 非增代价回滚 | 基于完整白化残差代价的非增性校验与失败恢复 |
| 两档信任域 | 退化签名切换的视觉位姿修正上限（两档位姿修正信任域） |
| 冻结曝光 | 单帧拟合后冻结、非滤波状态的光度增益/偏置模型 |

## 6. 与 A 方案的申报策略对比

| 维度 | A 方案 | B 方案（第二轮修订） |
|---|---|---|
| 独立方案清晰度 | 较高（轻量注入、双形态写回、因子适配） | 中高（明确聚焦 B4+B5 处理链） |
| 单点被覆盖程度 | I1/I2/I3 高，I4/I5 中低 | B1/B3/B6/B7 高；B4/B5/B2 中低 |
| 最适合做独权 | 双形态互斥写回 / 因子序列适配 | 有效秩等效光度观测压缩 + 基于完整代价的事务式安全提交 |
| 单一性风险 | 低 | 中（B4+B5 主申请、B2 第二申请，其余从属/储备） |
| 建议 | 单独报“轻量视觉注入与因子适配” | 主报“等效光度观测压缩与安全提交”；B2 第二件；B6 从属；B7/B8 储备 |

直接建议：

- A、B 分开布局，不拼成一件大专利；A 覆盖“轻量化、可插拔”实施形态，B 覆盖“紧耦合 ESKF 内观测压缩与安全提交”；
- B 主申请只围绕 B4+B5 写独权，B1 作输入背景，B3 不进独权，B6 从属，避免单一性和必要技术特征问题；
- B2 单独组织第二件，围绕锚点生命周期与 `map_epoch`/帧级保护写清楚。

## 7. 对外部 agent 问题的核实答复与待补检清单

### 7.1 已核实答复（对应外部 agent 第六节）

1. **白化方式**：是逐样本对角白化 + patch 级标量方差膨胀（`correlation_inflation=(2r+1)^2=25`），不是完整像素相关协方差白化。专利按“基于 patch 采样点数的相关方差膨胀白化”撰写。
2. **有效秩**：`SelfAdjointEigenSolver` 对白化后 6×6 信息矩阵分解；`max_eig=max(1, λmax)`；丢弃 `λ <= 1e-10*max_eig` 的方向；保留维数最多 6；保留行 `sqrt(λ)v^T`，残差 `rbar=(Av)·r_w/sqrt(λ)`。
3. **压缩保持量**：保留子空间内 `Hbar^T Hbar = P_ret A^T A`、`Hbar^T rbar = P_ret A^T r_w`；正交残差不在 `rbar` 中。
4. **代价函数**：`raw_cost = r_w^T r_w`（压缩前完整白化残差平方和）被单独保留并计入 `photometric_weighted_cost`；总代价/非增守卫使用 `raw_cost`，未回到原始像素空间重算，但白化后 `r_w^T r_w` 等价于像素空间加权残差平方和；注释明确禁止用 `||rbar||^2` 替代。
5. **状态维度**：光度雅可比仅前 6 列（旋转+位置）非零，其余 12 列（速度/bg/ba/g）为零；因此压缩上界 6 成立。
6. **曝光模型**：用全部非 holdout 地图 patch 全部有效样本全局线性最小二乘拟合一次；在首轮线性化前冻结；不进 ESKF；迭代/提交验证/回滚后评估复用同一冻结值；样本不足或退化回退 `gain=1,bias=0`。
7. **鲁棒核与顺序**：光度路径无 Huber/IRLS 权重；顺序为残差/雅可比 → 相关方差膨胀白化 → patch RMS 拒收 → patch NIS（基于 `P_before` 逐样本求和）拒收 → 6×6 特征分解秩压缩 → 预算截断 → 组装更新。
8. **回滚完整性**：ESKF 主状态 R/p/v/bg/ba/g 与协方差 P 完整恢复并重算 `final_*`、holdout、样本审计；但 `fw_*` 仅条件重锚，`last_obs_time_/need_converge_/last_iters_/last_dx_inf_/last_qk_finite_` 不回滚，`ImageClaimRegistry` 帧认领与 `colored_map_` 新增也不撤销。故“事务式提交”限定在 ESKF 主状态与协方差层，不声称帧认领/地图写入/时间戳全回滚。

### 7.2 仍待补检/补强

1. **完整权利要求全文**：CN121804492B（核实是否披露参考图像块直接法 IESKF 光度更新/半直接光流三角化重投影）、CN119756351B、CN120489109B；以及外部 agent 提供但未检索到公开页的 CN119178427A、CN119758352B、CN112384891B、CN119579780A。
2. **DGV-DLIVO 版本**：arXiv abs 显示 v1 2026-11-17；外部 agent 所称 v2 2026-12-29 未确认，需查 arXiv 版本记录与全文，确认其对“退化方向引导/子空间选择性融合”的具体表述。
3. **专题查新关键词**：B4 检索 `rank-revealing QR/SVD visual measurement compression`、`information-preserving measurement reduction`、`sufficient statistics EKF measurement update`、`photometric residual Jacobian compression`、`compressed least-squares observation residual cost preservation`；B5 检索 `EKF candidate update rollback`、`state covariance atomic commit`、`posterior cost validation`、`rollback-safe sensor fusion filter`。
4. **消融实验**：未压缩 patch 像素基线、等效信息压缩、仅 NIS、NIS+秩检查、加入完整代价非增+回滚、关闭曝光冻结、完整方案；记录平均/P95 更新耗时、矩阵维数、patch 数、回滚频率、错误视觉更新的位姿增量、轨迹误差。
5. **公开风险**：确认仓库/源码/演示/论文/交付材料是否已公开，保留首次形成、实现、披露时间证据；DGV-DLIVO 为 2026-11 公开文献，B 申请需正面处理其作为现有技术。
6. **单一性/分案**：主申请（B4+B5）、第二申请（B2）；B6 若后续实验证明两档信任域独立效果显著，再评估是否分案；B7/B8 暂作说明书实施例。

## 8. 来源链接

- [Photometric Patch-based Visual-Inertial Odometry（Zheng et al., ICRA 2017）](http://www.ee.ucr.edu/~mourikis/papers/ZhengetalICRA2017.pdf)
- [ROVIO 光度误差综述](https://alida.tistory.com/87)
- [基于在线光度标定的单目直接视觉 SLAM](https://xk.sia.cn/cn/article/id/4640)
- [一种基于直接法与惯导融合的飞行器位姿估计方法](https://www.xjishu.com/zhuanli/52/201711190702.html)
- [CN117876489B 用于视觉惯性点云融合SLAM系统的滑动窗口优化方法](https://patentimages.storage.googleapis.com/eb/5a/de/07f8b5e2fc9c1c/CN117876489B.pdf)
- [一种基于滑动窗口优化的RGBD和IMU混合跟踪注册方法](https://qxb-img-osscache.qixin.com/patents_pdf_new/5add931b0432faeb90f87a7ba158de3b.pdf)
- [针对自动驾驶车辆的数据处理方法、装置和自动驾驶车辆](https://m.sme-gov.cn/zhuanli/1895230.html)
- [用于处理锚点的方法、装置、设备、介质和产品](https://zhuanli.tianyancha.com/dd9aaa3d6891fa9b8587fe6cd8c8e311)
- [一种基于点云与影像数据的三维可视化方法和系统](https://patent-image.qichacha.com/pdf/66864eb98fa84482f07f4f2325bcdc14.pdf)
- [EP4086851A1 Occlusion detection for laser scan-point coloring](https://data.epo.org/publication-server/rest/v1.0/publication-dates/20221109/patents/EP4086851NWA1/document.pdf)
- [CN117237789B 基于全景相机和激光雷达融合生成纹理信息点云地图方法](https://patentimages.storage.googleapis.com/0b/e0/65/c7e543e9711e4f/CN117237789B.pdf)
- [南开《一种自适应抗退化的激光惯性视觉融合定位方法》](https://www.xjishu.com/zhuanli/52/202610291473_2.html)
- [《一种基于可定位性融合的激光雷达-惯性-视觉紧耦合SLAM方法》](https://www.xjishu.com/zhuanli/52/202610639789.html)
- [SA-LIVO（arXiv 2606.25699）](https://arxiv.org/html/2606.25699v1)
- [R3LIVE](https://arxiv.org/pdf/2109.07982v1)
- [R3LIVE++](https://arxiv.org/html/2209.03666v1)
- [LIC-Fusion](https://arxiv.org/pdf/1909.04102)
- [DGV-DLIVO](https://arxiv.org/pdf/2611.22385)
- [DGV-DLIVO arXiv abs（核实为 v1 2026-11-17）](https://arxiv.org/abs/2611.22385)
- [CN121804492B 基于虚拟体素地图的视觉-惯性-激光融合定位方法及系统（Google Patents）](https://patents.google.com/patent/CN121804492B/zh)
- [CN119756351B 基于自适应混合视觉残差的单目视觉惯性里程计定位方法](https://patents.google.com/patent/CN119756351B/zh)
- [CN120489109B 一种应用于退化环境的LiDAR-惯性-视觉融合SLAM切换定位方法](https://patents.google.com/patent/CN120489109B/zh)
- [FREE-LIVO](https://arxiv.org/html/2611.07463v1)
- [Rollvox](https://ieeexplore.ieee.org/document/10342172)
- [OmniColor](https://arxiv.org/pdf/2404.04693)
- [LVBA](https://arxiv.org/pdf/2409.10868)

## 9. 交底书产出（2026-12-30）

已按精诚模板（`精诚模板.doc`）并参照往期《专利交底书_一种移动机器人三维地形自适应导航方法及系统_精诚模板版.docx》，以本规划 §5.1 的 P0 主申请（B4+B5）为基础生成交底书初稿：

- 文件：`docs/documents/专利交底书_一种基于等效光度观测压缩与安全提交的视觉辅助激光惯性状态更新方法及系统_精诚模板版.docx`
- 标题：《一种基于等效光度观测压缩与安全提交的视觉辅助激光惯性状态更新方法及系统》
- 已填写栏目：
  - 第 8 栏“与本专利方案有关的竞争对手”：R3LIVE/R3LIVE++、FAST-LIVO/FAST-LIVO2、Photometric Patch VIO、ROVIO、CN121804492B、CN119756351B、CN120489109B、DGV-DLIVO、SA-LIVO/FREE-LIVO、CN117876489B 及待核验线索；
  - 第 11 栏“技术领域及背景技术”：LIO 退化问题、现有紧耦合/直接法方案不足、近邻专利区别及待解决技术问题；
  - 第 12 栏“具体技术方案”：系统架构、18 维 ESKF 状态定义、S1—S8 流程、单帧曝光拟合冻结、相关方差膨胀白化、6×6 信息矩阵特征分解有效秩压缩（≤6 维）、完整白化代价 `raw_cost` 保留、迭代锁定观测集合、提交前统一校验、失败回滚与恢复态重算、影子模式、可选两档位姿修正信任域、流程示例及附图建议；
  - 第 13 栏“与现有方案不同之处及最想保护的技术点”：逐项对比现有紧耦合 LIVO、光度 VIO、CN121804492B、CN119756351B、CN120489109B、DGV-DLIVO、常规鲁棒门控/BA，并列有益效果与建议权利要求布局；
  - 第 14 栏“另外实施方式”：其他秩分解、曝光模型、相关矩阵白化、鲁棒权重、地图/帧认领联合事务、多相机及其他状态维度等变体。
- 说明：
  - 交底书聚焦 P0 主申请 B4+B5；P1 第二申请 B2 未混入本件交底书，后续单独组织；
  - 模板中“申请信息”勾选项（是否提前公开、是否实质审查、是否加快审查等）保持原模板状态，提交前需按实际情况勾选；
  - 专利撰写口径仍受 §3.3 源码核实约束：白化为“基于 patch 样本数的相关方差膨胀”，不写“完整像素相关矩阵白化”；事务回滚限定为 ESKF 主状态/协方差/重力与审计一致性，不宣称帧认领/地图写入随回滚撤销（交底书第 14 栏另列联合事务替代实施方式）。
