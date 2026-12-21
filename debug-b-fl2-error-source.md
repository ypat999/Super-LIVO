# Debug Session: b-fl2-error-source
- **Status**: [PAUSED]
- **progress_status**: handoff_ready
- **Issue**: 用户要求对 B 图像/紧耦合方案与 FAST-LIVO2 的 LIO/VIO 前后端做排列组合，定位组合误差来源；不是 Super-LIO × A/B/C 矩阵，也不以 injected/applied 计数代替精度评价。
- **HANDOFF**: 用户已要求停止自行修改，由其在 D 方案下统一调整对接方式。完整修改清单、证据、接口与数据需求见 `solution_d_fastlivo2/.trae/documents/b-fl2-error-source-handoff.md`。
- **Evidence Source**: existing ROS logs / bag / TUM trajectories; runtime structured logs if instrumentation is needed
- **Evidence Directory**: /home/ywj/slam_data/output/trae-debug/b-fl2-error-source
- **Debug Server**: not started; existing local ROS logging is the preferred transport

## Reproduction Steps
1. 静态核对 FL2 原生 LIO+VIO、split LIO、split VIO、B exporter 的输入输出和现有 launch/script 支持。
2. 在同一 bag、时钟、外参、回放窗口和轨迹口径下，运行可比较的前后端组合。
3. 对比 LIO-only、原生 FL2、split 链路和 B 接入的轨迹/帧状态/残差/时间戳。
4. 先用现有日志区分坐标外参、观测质量、组合数据流和评估口径；证据不足时只增加诊断日志。

## Hypotheses & Verification
| ID | Hypothesis | Likelihood | Effort | Expected signal | Evidence |
|----|------------|------------|--------|-----------------|----------|
| H1 | B 与 FL2 的 T_il/T_ic、图像时间偏移或 IMU/LiDAR 坐标口径不一致 | High | Low | 同一时刻位姿/点投影系统性偏移，外参/时间戳诊断异常；固定外参后残差随姿态/运动方向变化 | Pending |
| H2 | B 前端跟踪、深度/尺度或世界点质量是主要误差源，而非后端组合 | High | Medium | 不同 LIO 后端下 B 均出现少有效点、大重投影残差、跟踪丢失或尺度跳变；LIO-only 轨迹稳定 | Pending |
| H3 | FL2 split 前后端帧/状态/因子时间戳、重复处理或 VIO 回注链路引入误差 | Medium | Medium | 原生 FL2 正常而 split 异常，伴随 stale/duplicate/frame mismatch、状态跳变或缺失帧 | Pending |
| H4 | 轨迹 topic、坐标系、时间对齐或短包丢帧/Guard/CPU 负载造成“组合误差”假象 | Medium | Low | 同一轨迹换对齐/时间关联后差异显著，或误差与 Guard、播放丢帧、负载同步 | Pending |

## Log Evidence
### 静态拓扑核对（2026-12-06）
- `solution_b_tight_coupled/README.md:20-22`：B 不引入第二套 EKF/滑窗，统一状态估计器仍是 Super-LIO ESIKF；其前端产生重投影约束。
- `solution_d_fastlivo2/launch/compose.launch.py:103-104`：`enable_fl2_vio` 的启动条件包含 `source == fl2`，所以当前 `lio_source=superlio/ros` 并不会启动该 VIO 节点，尽管文件头注释仍写 optional。
- 同文件 `:42-45`：通用 VisualFactor 注入只支持 Super-LIO；FL2/ROS 来源明确拒绝 `inject=true`。
- `ws_src/fast_livo_split/src/fl2_vio_node.cpp:354-367`：外部 LIO 默认只提供位姿作为 VIO 线性化起点；速度/bias/重力/协方差不复制，随后由 FL2 `VIOManager::processFrame` 做光度更新。
- 因此“B 后端”和“FL2 后端”不是可互换模块；完整的 B 前端×FL2 19 维状态更新、FL2 VIO×Super-LIO ESKF 均未由现有 compose 实现。
- Super-LIO `/lio/odom` 当前是 `base_link/odom_robo` 口径，B 自己的 `/super_livo_visual_b/odom` 是 IMU 状态转成的 `T_wl`，FL2 `/aft_mapped_to_init` 是 IMU 位姿；跨轨迹比较前必须统一 body 定义和时间域。
- 既有 `debug-frame-projection-error.md` 已在 Bright 上确认：10 Hz 后验位姿插值/帧间姿态修正噪声可解释大部分帧间投影误差；统一时间偏移、畸变和共同外参不是该数据的主因。该结论不能直接外推到 Retail 或定位 ATE。

## Verification Conclusion
尚未运行完整的 B×FL2 精度矩阵；不能把本轮链路/基线结果写成 B 算法优劣结论。

### 2026-12-07 统一契约与 Retail 基线证据
- Super 的 `NavState/world_cloud` 按 `T_wl` 使用，桥生成 `T_wi=T_wl*T_il^-1`；
  D/C 默认 `super_state_pose_is=lidar`，并优先读取实际 `lio.extrinsic.lidar_imu`。
- `factor_time_mode=image` 已统一到 FL2/Super/C：在曝光时刻历史位姿线性化，
  再用 `imageErrorFromHostPerturbation` 传输到扫描尾宿主。Super 首帧实测
  `NavState=438.794`、raw image=`438.699`、offset=`0.1`，二者同域，禁止再次减偏移。
- A 统一默认 `image_time`；旧 Super 帧缺该字段时回退 header/scan end。
  C exporter 与 D 使用同一实际 T_il，C 桥不再拒绝 imu→lidar 转换。
- D/C 桥在 LIO 线程按 `NavState.timestamp` 与雷达观测结束时间共同索引同一帧 P
  （不扩展 `OutputData`，避免改变 A/B 单体 ABI），允许 20 ms 内有界最近匹配。
  `fillState` 在完整 P 有效时发送 18×18；若非位姿块无效但前 6×6 可用则降级为
  `covariance_dim=6`，不把 `has_full_state` 置真。代理 VIO 只使用经过
  `lidarImuPoseCovarianceJacobian` 变换的 6×6 位姿协方差；Super 的速度/bias/重力
  因 IMU 简化轴约定未核实，不复制。位姿/非位姿互协方差置零，但保留 FL2 自己的
  非位姿 P 子块；缺失/非有限/非正定 P 不再导致整份 P 被重置为 `0.01I`。
  D/C 桥强制链接 standalone third_party `liblio.so`，C 已验证 link.txt、RPATH、
  ldd 三者一致；修改 CMake 路径时必须先 `REALPATH` 包目录再计算 `../..`，
  不能对含 `/tmp` 符号链接的路径直接 `REALPATH "${src}/../.."`。
- 从 bag 0 秒启动的 Super 轨迹与历史完整 run 一致：约 `66.9 m`、终点近原点。
  从 20 秒中途启动会反复 Trust/LOST，不能用于和 0 秒初始化比较终点。
- VIO 关闭时，独立 RGB 与 proxy RGB 的 5 cm 体素交集占独立链路约 `79.6%`，
  证明外参/扫描原位恢复基本一致。
- **协方差证据更正（重要）**：`vio_cov_on_fix11_201740` 等旧 run 不能再作为
  “P 映射改善”的证据。当时 `fillState` 要求整个 18×18 有限，实际缓存因
  非有限值全部 miss，消息 `covariance_dim=0`，VIO 一直使用默认 `0.01I`。
  2026-12-07 后续诊断才定位并修复这一静默回退；旧 run 的轨迹差异只能视为
  运行负载/时序差异。`vio_cov_full_202338` 同样未证明使用了外部 P。
- 缓存修复后短测 `vio_p_on_215101`：`superlio_6x6_mapped=285`、
  Super 端 `hits=269 misses=0`，P 对称且位姿块特征值为正；前 28.6 s
  Super path `12.41 m`、VIO path `12.28 m`。这只证明链路生效和短序列稳定，
  不证明精度提升。保留非位姿 P 子块后的完整 135 秒结果需单独记录，
  不得与上述旧 P 标签 run 混用。
- 保留 FL2 非位姿 P 子块后的完整 run `vio_preserve_full_221022`：
  Super `1299` 帧/path `66.89 m`，VIO `1274` 帧/path `67.10 m`，
  终点分别约 `(-0.03,0.01,0.00)`、`(-0.07,-0.01,0.03)`；
  `61` 次视觉更新中位 `dr=0.00576 rad/dp=0.0333 m`。
  约 45 s 处 Super 信任域曾把位姿 P 放大到 `rot_diag≈0.00263`、
  `pos_diag≈1.06`，单次 VIO 更新 `dr=0.07134 rad/dp=1.024 m`，随后恢复；
  该事件与 Super 自身异常/信任域状态有关，不能简单归为 P 变换错误。
  PCD `1,485,027` 点，全量校验 `xyz_finite=rgb_nonblack=1485027/1485027`。
  与旧完整 VIO PCD 的 5 cm 体素交集为 `457,606`（占旧图 `72.8%`），
  与 Super-only 前段图交集占前者 `76.1%`；覆盖范围不同，不能当作精度指标。
- 禁用外部 P 的回退冒烟 `vio_fallback_check_223505`：
  实际来源 `disabled_keep_vio_pose_diag`，位姿对角 `0.01`，
  137 帧并保存 `97,599` 点 PCD。
- 历史完整 Super-only/默认先验结果：Super path 约 `66.87 m`。
  旧 `2,609,428` 点 PCD 可作覆盖参考，但其中“P 生效”的标签不成立。
  上述结果均不是 ATE 精度证明。
- 仍有限制：cloud-proxy 无 FL2 八叉树平面；外部 LIO 不复制完整 IMU 状态；
  CPU/播放积压造成 0.3–3.2 s 处理空洞与漏帧；尚未完成 A/B/C 全组精度/色彩评价。

## Final Evidence Gate
- **Evidence Sources**: `vio_preserve_full_221022`, `vio_fallback_check_223505`,
  `vio_p_on_215101`, `vio_p_audit_214906`, `vio_cov_probe2_213826`,
  `vio_cov_diag_212807`, `super_cache_smoke2_210459`,
  `super_start0_fix6_183105`, `vio_prior_start0_fix7_183545` under
  `/home/ywj/slam_data/output/superlio_fl2_rgb/`;
  D 3/3、adapter 1/1、D-Super 桥 2/2、C 桥 2/2、A pose bridge 1/1 通过；
  C link.txt/RPATH/ldd 一致。旧 `vio_cov_*` 仅保留为历史输出，
  不作为外部 P 生效证据。
- **progress_status**: interface_unified_covariance_verified_full_rgb_complete;
  ABC accuracy matrix still pending
- **Hypothesis Conclusions**: H1 外参/ABI 混链有实证并修正；H3 时间/状态先验不一致有实证并修正；H2/H4 对精度的相对贡献仍需完整矩阵与真值评估。
