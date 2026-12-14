# 方案 B 冻结技术报告（2026-12-14）

## 0. 冻结决定与结论等级

**决定：自本报告起停止方案 B 的新功能扩展。** B 保留为紧耦合视觉约束技术验证、统一 ESKF 更新实验基线、持久化三维锚点来源、D 的对照基线和历史资产。此后只允许：

1. 修复阻碍复现的明确缺陷；
2. 维护构建环境；
3. 为 A/D 提取经过独立测试的模块；
4. 运行已定义的对照实验。

**这是“功能停止扩展 + 带未解决项冻结”，不是“所有技术问题均已解决”的验收声明。** r6 的 5873 s 大步长根因、完整 IMU/LIO/地图内部版本链、B/C 延迟历史更新仍未闭环；开启 state-stage CSV 时的退出析构缺陷也仍未解决。它们被明确列入第 8 节，不得从后续汇总中删除。

本报告中的证据分三类：

- **已验证**：有自动化测试、机器可读审计或同一次回放的完整产物支持。
- **仅相关/有限范围**：单次或少数回放中的时间关联、覆盖、轨迹和现象，不能外推因果或全序列。
- **未解决/blocked**：缺少必要内部状态、输入快照或确定性复现条件，不伪造完成结果。

所有路径均位于 `/home/ywj/git/Super-LIVO`（下称 `REPO`）或 `/home/ywj/slam_data/output/b_freeze_20261214`（下称 `OUTROOT`）。Windows 访问时分别使用 `\\wsl.localhost\Ubuntu-22.04\home\ywj\git\Super-LIVO` 和对应 output UNC 路径。

## 1. 基线与资产（AC-1、AC-2）

### 1.1 r5/r6/r7 固定

- 机器清单：[freeze_manifest.json](freeze_artifacts/freeze_manifest.json)
- r5/r6 差异：[r5_r6_differences.json](freeze_artifacts/r5_r6_differences.json)
- r6 源码基线补丁：[r6_source_baseline.patch](freeze_artifacts/r6_source_baseline.patch)
- r6 原 HEAD：`8ffaad78`；冻结清点时 HEAD 已由外部推进到 `ea5468f91cbd01489b4bc4232d567b0efd30627f`。未把该外部 HEAD 变化记为本轮提交。
- r6 的 18 个关键源文件哈希与冻结清单一致；r6 PCD SHA-256 前缀 `696e4f6e...1b982d`，全量审计已归档。
- r7 保持 `RECORDING_FAILED` / 无效分类，不进入有效结果统计；缺失运行证据在清单中显式标为 `available:false`，没有用空文件冒充。
- 冻结 Task 1/2 开始和结束均未新增 staged 或 commit；证据：[verification.json](freeze_artifacts/verification.json)。

### 1.2 模块处置

完整表：[module_assets.md](module_assets.md)。

关键事实：

- **Persistent Anchor**：提取给 A，思想供 D 使用。
- **FeatureTrack / KeyframeManager**：保留，供 D 参考或迁移。
- **MSCKF / PhotometricConstraint**：保留原型与测试，不是 D 最终实现。
- **UnifiedEstimator / MapCommitScheduler**：保留 B 历史实现；当前 pipeline/app 未调用，不能写成在线主链路。
- **实际 D/FL2 代理因子**：`VisualPipeline` 虽计算 MSCKF/光度项用于质量统计，实际投递取 `lv_residuals`（LiDAR/持久锚点），见 `visual_pipeline.cpp:1924-1934`。
- **Degeneracy Prior**：只与 A 共用已验证纯算法；`directionalPositionInformation` 的调用证据在 A，旧 B `buildLidarPrior` 描述已勘误。
- **Colorizer**：继续作为公共模块；不属于 B 新算法扩展。
- **诊断/评测工具**：优先提取无 ROS 回放依赖的审计、几何和扰动部分。

## 2. 本轮诊断构建与测试

r12 使用的是**诊断适配器构建**，不替换或冒充 r6 原冻结二进制：

| 目标 | SHA-256 |
|---|---|
| `fl2_lio_node` | `a4422b485b729f4eee9c525cf50950b48179183fe3f36e092b8bf774f2aa7c73` |
| `fl2_vio_node` | `6c79746ebf207df8fa00f7f246d9bffc474ef2b13a065bbdd010e7da06092a22` |

精确源文件哈希见 [diagnostic_run_index.json](freeze_artifacts/diagnostic_run_index.json) 的 `diagnostic_build.source_sha256`，测试输出见 `freeze_artifacts/final_tests/`。

最终无回放测试：

- Python 配置/录制/审计/退出分类：**25/25 通过**。
- `test_diagnostic_point_recorder`：通过。
- `test_state_stage_recorder`：通过；覆盖固定容量、淘汰、顺序、36 列和 `valid`。
- `test_vio_match`：通过；输出固定几何投影差 `454.529 px`。
- `test_split_types`：通过。

runner 现将 post-SIGINT SEGV/ABORT 显式归为 `INVALID_EXIT`。旧 r1/r2 的原始 `validity.json` 仍保留 `DEGRADED`，但索引按当前规则追溯标为 `INVALID_EXIT`，同时保留 `original_status` 和 `original_exit_class`，没有改写历史文件。

## 3. B-01：录制链路（AC-3，常规通道通过）

### 已修复

- `record_trajectory.py` / `record_lio_points.py` 将外部 SIGINT/shutdown 视为正常 signal shutdown；真正回调异常仍失败。
- TUM metadata 记录 rows/bytes/complete/close_error/exit_kind。
- 新增进程内 C++ `DiagnosticPointRecorder`，直接消费 LIO `raw_frame`，有界异步队列、标准 ZIP-store/NPY NPZ、JSONL 索引和 `recording_complete.json`。
- runner 校验 complete、write errors、队列丢弃、accepted/saved、NPZ 数和索引行数；失败标 `LIO_POINT_RECORDING_INCOMPLETE`。
- 队列溢出、写错误、complete=false、accepted≠NPZ、缺关闭 manifest 均有故障注入测试。

### 全段证据

**r12 = `OUTROOT/b_freeze_full_r12`，`VALID` / `CLEAN_EXIT`。**

- 完整 Bright bag：66.681504 s，start=0、window=0、rate=1.0。
- `recording_failed=false`，无污染、无停滞，退出码正常。
- C++ 点录制：received=644，stride=2，accepted=saved=322；drop=0、write error=0、invalid=0；322 NPZ = 322 索引行，`complete=true`。
- pre/post/vio/image-state TUM metadata 均完整；空的 `/LIVO2/imu_propagate` 是 `uav.imu_rate_odom=false` 导致的可选诊断不可用，不拖垮必需轨迹审计。
- **结论：常规 TUM + C++ 点录制的完整 Bright 回放稳定性和文件关闭已验证，TR-3.3 对该通道关闭。**
- state-stage CSV 是另一条诊断路径；其开启时的退出异常见 U1，不能包含在上述“全部诊断稳定”的表述中。

## 4. B-02：状态分段与异常（AC-4，根因未闭环）

### 有效数据

新增固定 65536 容量环形 `StateStageRecorder`，退出写 CSV。首版样本因跨编译单元携带 Eigen 类型发生布局错位，**r1 不得用于数值分析**。修复为 `std::array<double,N>` 并增加：

- bit0：完整状态/P 有限；
- bit1：四元数归一化。

时间语义也已纠正：

- `lio_posterior`：native LIO 更新后、本主机视觉因子前；
- `visual_enter` / `visual_iteration`：使用 host 时间和 raw scan ID；
- `host_post_visual`：发布前 host 状态；
- `state_version`：仅 LIO 扫描后递增，**不是异步 IMU 推进次数，也不是地图提交版本**。

r3 短窗：684 行，image=182、LIO=180、host-post=180、visual enter/iteration=71；全部 `valid=3`、非有限=0、坏四元数=0、ring dropped=0。

r9 全段（虽然退出无效，状态文件已完整 flush）：2075 行，image=581、LIO=579、host-post=579、visual=168；全部有效、零丢样，最大 LIO dt=0.500 s、dp=0.225 m。

r10 全段：2191 行，image=595、LIO=589、host-post=589、visual=209；全部有效、零丢样，最大 LIO dt=0.300 s、dp=0.196 m。

### 异常与排除

- r2 曾出现 scan 4→5 的 **5.799 s** event-time 空洞，跨洞 dp=0.912 m、dr=4.232°；r3/r9/r10/r12 未复现同类长空洞。
- 原始 bag 只读审计：`input_audit/raw_imu_summary.json`，13515 条 IMU，header dt 最大 **10.997 ms**，>100 ms 为 **0**，非正 dt=2。
- 因而可排除“bag 内 IMU header 长时间断流”，但不能排除回放调度、DDS/队列、处理阻塞或内部同步问题。
- 无视觉进入的主机也存在约 `1e-6 deg` 的 LIO→host 四元数差，不能把该区间全部状态变化归因于视觉。
- **r6 约 5873 s 大步长根因仍未解释，也未在本轮复现。** 现有证据只覆盖 image-cut/LIO/visual/host 边界，不包含每次内部 IMU 传播前后、点面迭代内部约束/残差/完整 19 维增量、地图提交 scan/map version。此项按“证据不足/未解决”归档，不声称完成完整因果链。

## 5. B-03：延迟因子（AC-5）

详细报告：[delayed_update_feasibility.md](delayed_update_feasibility.md)。

A（当前 host `T_image_from_host` 映射）统计：

- r6 accepted=187：host−factor P50/P90/max = **100.27 / 199.68 / 199.99 ms**。
- 图像时刻−host 位置差 P50/P90/max = **4.41 / 10.05 / 27.67 cm**；旋转差 = **1.19 / 2.09 / 4.64°**。
- 图像位姿查询 age 全为 0 ms，说明“查询插值年龄”与“图像到 host 的状态跨度”不是同一指标。
- r5 accepted=412：延迟 P50/P90/max = 100.12/100.63/200.00 ms；位置差 4.13/6.17/14.83 cm；旋转差 1.08/2.05/3.65°。

B 标为 **blocked**：缺少可回滚完整 19 维状态/协方差、后续 IMU+LiDAR 消费顺序、同刻地图/关联快照和确定性异常段 runner。禁止以 IMU-only 重放或跨 run TUM 差代替“包含后续 LIO 更新的完整历史基准”。

C 不实现：缺少历史克隆与当前状态交叉协方差、状态转移和边缘化记录；不得直接克隆位姿套当前 P，也不得在相关性不明时放大视觉权重。默认视觉权重未修改。

## 6. B-04：非线性扰动恢复（AC-6）

报告：[nonlinear_perturbation_report.md](nonlinear_perturbation_report.md)；有效结果目录由报告指向 `perturbation_host_v2/`。

- 固定 r8 前 6 个成功因子，在线 used=6/6。
- 图像 H/b 经 `T_image_from_host` 映射到 host 后，H 相对差 `8.63e-7–4.93e-5`，b 相对差 `0.0688%–0.5400%`。
- Jacobian 最大绝对误差 `4.04e-8`；无扰动 b 范数为 0；已知合成 0.01 rad（约 0.573°）旋转和独立 3 cm 平移自检可收敛。
- 每种模式 144 条：
  - `visual_only`：135 收敛，9 条达迭代上限；
  - `host_P_sensitivity`：48 收敛，96 条达迭代上限。
- 恢复参考是原记录 host 位姿而非真值；负恢复率和失败均保留。
- 早期 `perturbation_visual/`、`perturbation_host/` 因先验中心误设为未扰动参考，**不是有效结果，禁止引用**。
- `host_P_sensitivity` 只是先验中心位于扰动 T0 的记录 P 敏感性实验，不是历史图像时刻协方差更新。

## 7. B-05：严格扫描几何（AC-7）

### 离线固定集

`vioScanGeometry` 回归覆盖非单位 `T_il`、非零杆臂、非对称协方差和不同图像位姿：

- strict 世界点、法向、无状态协方差不随 `T_wi_image` 改变；
- `point_i`、`point_crossmat`、`body_var_i` 保持扫描局部语义；
- legacy 世界量随图像位姿改变；
- 原测试的固定单点 strict/legacy 投影差为 `454.529 px`。
- 另存 8/8 有效观测的固定集 A/B：`freeze_artifacts/geometry_ab/fixed_observation_ab.json`，包含逐点世界坐标、UV、残差、3×3 协方差和完整 6×6 H/b。仅几何模式不同、无robust加权时，H 相对 Frobenius 差约 `1.46673`，SSE 为 `1.02477e7`（strict）与 `272`（legacy）px²。观测是合成的，巨大差异只说明几何/线性化模型改变目标函数，**不代表在线精度或 strict 更差**。

### 在线自然复用

未增加复用年龄、位移或旋转门限。

- r8：9134 行，exact=170、reject=8963、no_data=1，reused=0；只能证明 strict 字段/路径执行。
- r9 出现 6 次复用，但旧 trace 补填条件错误，reused 行的 `scan_pose_time/T_wi_scan/has_extrinsic_il` 为默认值，**r9 复用行不用于字段验收**。
- 修复为从 donor `left.msg` 快照填充后，r10 的 4 次、r12 的 1 次自然复用均通过字段审计：scan ID、scan/image 时间、scan pose time、非零 `T_wi_scan`、`has_extrinsic_il=1`、`geometry_mode=strict_scan`，issues=0。
- r12 donor scan=10，image−scan 时间约 **98.80 ms**，`scan_pose_time == scan_time`。

trace 只证明身份、时间、几何来源和执行路径，**不证明点云质量改善或 ATE 提升**。本轮没有执行同在线输入的 strict/legacy 质量 A/B。

## 8. 未解决问题与禁止推断

### U1：state-stage 开启时的退出异常（SIGABRT/SIGSEGV，未解决）

- r1 在 SIGINT 后先出现 `free(): invalid pointer`，随后 `fl2_lio_node` 以 `-6`（SIGABRT）退出；r2/r3/r9/r10/r11 出现 `-11`（SIGSEGV）。状态 CSV 和点记录均先 flush/close。r1 原始 `exit_class=CLEAN_EXIT` 是旧分类漏判，归档索引已依据日志追溯改为 `INVALID_EXIT/POST_SIGINT_ABORT`，不重写原始 validity。
- r4 GDB 捕获主线程：`__libc_free -> _Sp_counted_ptr<pcl::PointCloud<PointXYZINormal>> -> LIVMapper::~LIVMapper -> main`；当次 GDB 未复现 `-11`。
- r5 关闭 state CSV 后干净退出；r11 尝试取消 timer 并释放 node 引用，仍复现，故该修改已撤回，不宣称有效修复。
- r12 关闭 state CSV 后全段 `CLEAN_EXIT`。
- 这是时序相关的退出竞争/所有权缺陷，尚未确定根因；不能用 `_Exit` 或忽略 `-11` 伪装正常退出。后续只允许按“阻碍复现的明确缺陷”继续定位。

### U2：r6 5873 s 大步长 / 跨回放分叉

根因未确定；本轮未复现。原始 IMU header 长断流已排除，其他阶段仍证据不足。

### U3：B-02 内部字段不完整

每次 IMU 传播前后精确状态/dt、点面迭代内部约束/残差/完整增量、地图提交 scan/map version 仍 unavailable。不得用现有 host 状态差或 factor CSV 反推并冒充这些量。

### U4：B-03-B/C

保持 blocked，解锁条件见第 5 节和 `delayed_update_feasibility.md`。

### U5：精度与质量结论边界

本轮无真值、无同口径完整 ON/OFF 精度对照。**不报告 ATE，不宣称超过 native/FL2，不宣称颜色、STD、梯度、点数、轨迹变短或平面代理指标代表精度提升。** r12 的 PCD 完整性、轨迹覆盖和局部平面残差均不是精度排名。

## 9. r12 完整产物与交付口径

目录：`OUTROOT/b_freeze_full_r12`。

| 项目 | 结果 |
|---|---|
| validity / exit | `VALID` / `CLEAN_EXIT` |
| bag / 回放 | 全 66.681504 s，rate 1.0，start 0，cpus 2-13，domain auto |
| pre / post / vio TUM | 644 / 644 / 624 行 |
| image-state 可选 TUM | 644 行 |
| 必需轨迹覆盖 | pre 96.55%、post 96.55%、vio 93.55%，全部 pass |
| 最大轨迹间隔 | pre 0.2005 s、post 0.2005 s、vio 0.4005 s |
| 最大单步 | pre/post 0.1230 m；vio 0.1662 m；运动合理性检查 pass |
| factor 覆盖 | 264 residual frames / 264 accepted，coverage=1.0；仅诊断口径 |
| 彩色 PCD | 8,680,630 点，138,890,266 bytes |
| PCD SHA-256 | `49de025815a3678c21a08e6f72b594b8374a03037f4a240fa3386b8120fa734e` |
| PCD 载荷 | 长度完全匹配；8,680,630/8,680,630 行读全；非有限 XYZ=0；非黑 RGB=100% |
| 输出体素/去重 | `pcd.median_voxel_size=0`、`split.rgb_voxel_size=0`；未做输出体素降采样、空间合并或去重，跨帧重复投影保留 |
| B exporter | 收到 frames=627，body/world cloud fail=0；最终彩色帧=616；无图=11、无可靠位姿=3、延后=50、输入丢弃=0；在线 KNN=off |
| 诊断 NPZ | stride=2，322/322，仅诊断抽样，不是彩色 PCD 降采样 |

轨迹语义：`pre.tum` 为视觉更新前 IMU-origin LIO host；`post.tum` 为外部因子更新后 IMU-origin host；`vio.tum` 为 VIO 图像时刻 IMU-origin 状态。r12 染色相机位姿 topic 为 `/lio/fl2/visual_post_odom`，`color_cam_pose_is_lidar=false`；世界几何与相机采样位姿不可混称同一轨迹口径。

r12 路径长度约 21.5658 m、末端距起点约 0.0237 m（post），只用于运行/运动合理性检查，**不是回环或 ATE 精度证据**。

### 产物链接（Windows）

- 全量彩色 PCD：`\\wsl.localhost\Ubuntu-22.04\home\ywj\slam_data\output\b_freeze_20261214\b_freeze_full_r12\super_livo_visual_b_colored.pcd`
- 固定机位预览：`...\b_freeze_full_r12\pcd_views\fixed_reference_end.png`
- 三视角预览：`...\b_freeze_full_r12\pcd_views\three_views.jpg`
- 俯视与轨迹：`...\b_freeze_full_r12\pcd_views\top_xy.png`
- PCD 全量审计：`...\b_freeze_full_r12\pcd_full_audit.json`
- 运行 manifest / validity：同目录 `manifest.json`、`validity.json`

固定机位沿用 `b_online_knn_20261213/fixed_compare/metrics.json` 的 `camera_center_wc`、`r_wc` 和 K=`(1293.56944,1293.3155,626.91359,522.799224)`；只做显示投影，没有重新染色、滤波或空间合并。

## 10. 有效/无效实验归档

机器索引：[diagnostic_run_index.json](freeze_artifacts/diagnostic_run_index.json)。

- `b01_cpp_recorder20_r1`：20 s 短窗，DEGRADED，只证明当时录制机制。
- `b02_state_stage20_r1`：首版 Eigen 布局错位，禁止数值分析；另有 SIGABRT，追溯为 INVALID_EXIT。
- `b02_state_stage20_r2`：5.8 s 空洞 + SEGV；按统一规则 INVALID_EXIT。
- `b02_state_stage20_r3/r11`：INVALID_EXIT，状态数据可作有限诊断。
- `b02_state_stage20_r4_gdb`：GDB 下 CLEAN，仅作退出栈证据。
- `b02_exit_control20_r5`：关闭 state CSV 的 20 s CLEAN 对照。
- `b_freeze_full_r8`：INCOMPLETE，VIO 覆盖不足；只用于离线 6 因子和字段检查，不是完整精度轮。
- `b_freeze_full_r9/r10`：完整覆盖、PCD/诊断完整，但 INVALID_EXIT。
- `b_freeze_full_r12`：唯一本轮全段 VALID/CLEAN 交付轮。
- r7 仍保留在 Task 1 的历史无效清单；任何汇总不得将其算作有效精度或完整录制实验。

## 11. 冻结后维护边界

允许：

- 修复 U1 或其他阻碍复现的明确缺陷，但必须保持 `validity` 的异常退出判定；
- 维护 ROS/PCL/Eigen 构建和依赖；
- 提取、独立测试 Persistent Anchor、FeatureTrack、KeyframeManager、Colorizer 和诊断审计；
- 运行已定义的 r5/r6/r12 对照、固定观测扰动和扫描几何回归。

禁止以“收尾”名义继续：

- 直接光度 BA、全局优化、回环、纹理融合；
- 新的大规模 MSCKF/滑窗或历史状态重写；
- 无正确交叉协方差的延迟权重调整；
- 为增加复用数量而放宽门限；
- 用短窗、颜色指标或单次 PCD 观感发布精度排名。
