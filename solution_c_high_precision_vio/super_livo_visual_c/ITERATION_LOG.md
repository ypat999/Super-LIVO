
## 迭代 2（2026-11-30）：track_fail 压降——5 个真缺陷修复，核心结构问题定位

### 已修复（均有实测证据）
1. **IMU acc 单位错误**：Retail bag 静止段 |acc|≈1.0 → g 单位。onImu 按 imu.acc_scale(9.80665) 换算（尺度 0.371 根因之一）。yaml 新增 imu.acc_scale。
2. **rectify 缺失**：onImage 从未调用 cam_.rectifyGray（头注释声称 rectify 口径但代码缺失），带畸变原图直接进纯针孔前端。已接 rectifyGray。
3. **T_imu_cam 单位阵错误（关键）**：真实外参是 ~90° 旋转。由 retail_fl2.yaml 的 Rcl/Pcl(=T_cam_lidar, p_cam=Rcl·p_lidar+Pcl) + extrinsic_R/T(=T_lidar_imu) 推得 R_i_c=Rclᵀ, t_i_c=-Rclᵀ·Pcl+extrinsic_T=[0.067,0.041,0.076]。方向约定经 FAST-LIVO2-ROS2 vio.cpp:58 (Rci=Rcl*Rli) 与 move_fastcalib.yaml 语义注释双重确认。用单位阵时陀螺传播旋转加错坐标系 → 每帧 10-20px 系统性漂移（日志特征：uv_y max 每帧降 ~10px）。
4. **粗层光度伪残差地板（GN 漂移根因）**：锚定图案色取全分辨率（±2px 纹理方差 ±30），当前帧粗层重度模糊 → err 地板 ~200 拟不掉 → GN 把投影滑向平滑/暗区、平移随机游走（远深度视差约束弱）→ 聚集塌缩。修复：TrackPoint 增加 host_pyr，锚定侧按当前金字塔层同层采样（direct_tracker.hpp/cpp + pipeline 填充）。实测：帧 1 err 190→57 正常收敛、前 9 帧 err 35-64 位姿稳定、used0 16→279。
5. **KF 选择器门序死锁**：inlier_ratio(<0.4) 质量门在强制项之前 return false，堵死可见性/曝光强制建 KF 通道 → 锚陈旧→质量差→更拒绝→死锁。已改为强制项优先、质量门只限 flow/rot 判据。yaml: kf.min_flow_px 25→12、min_rot_deg 6→3（步行 10Hz 单帧光流 ~11px）。

### 诊断基建
- TRACK_DEBUG=1：[gn] 每迭代 used/err/dxn/T、[aff] 亮度拟合 a/b/cm_med/val_med、[gn] FAIL lvl/used（lvl0 it0 used<10 提前返回是主要失败路径）
- 脚本：vc_diag_track.sh（短时 TRACK_DEBUG 回放）、vc_check_imu.py（bag IMU 量级/时域验证）、vc_calc_tic.py（外参推导）

### 遗留核心问题（下一步）
- **bootstrap 运行间方差大**：median_flow≥25px 门限导致每次锚定对不同，unit-baseline 尺度与深度质量差异巨大；同代码两次 diag 一次前 9 帧健康、一次从帧 1 即发散（lvl0 used≈0，obs 全部采样失败）。
- **unit-baseline 世界 + 平移可观测性弱**：纯光度 GN 对远深度点平移约束弱；下一步方向：用 IMU 加速度积分给 bootstrap 基线定米制尺度（anchor→kf1 的 Δp 幅值），把世界放到米制域，同时为 vio_aligner 触发铺路。
- expSE3（平移含左雅可比 V）与 targetPointJacobian（假设 V≡I）存在二阶不一致，低优先级。
- 全量指标尚未重测（track_fail 仍 1230 量级，因为上述 4/5 修复后仍未端到端稳定）。

## 迭代 3（2026-11-30）：米制尺度路线修正 + 端到端首次对齐成功

### 关键结论：bootstrap 单窗口 IMU 定尺度物理上不可行
预积分 Δp = R0ᵀ(Δp_w − v0·T − ½gT²)：扣掉重力项（用锚定前静止段均值 acc 近似
R0ᵀg，含 dR 梯形修正）后仍剩未知初速 v0。实测：参考轨迹显示全程在走
（0.5s 位移 0.3-0.5m），但 |Δp − ½T²acc_static| ≈ 0.00-0.05m——匀速段
Δp_w≈v0T 使残差恒近零，无法定尺度。已回退该实现；**尺度交给 vio_aligner
（多窗口闭式解 s,g,v_i 联立）**，bootstrap 保持单位尺度。

### 已修复（均有实测证据）
1. **跟踪器 host 图案采样坐标错误（真 bug，本迭代核心）**：direct_tracker 在
   `o.uv_ref`（latest KF 观测像素）处采样 host_pyr 图案，但 host≠latest 时
   （bootstrap 地标 host=kf0、uv_ref=uv1，差 ~25px）采到完全错误的图案 →
   首帧 err=330、曝光拟合钳死 a=0.5/b=60、逐层发散。修复：TrackObs 增
   uv_host = project(p_h)，三处 host 采样（仿射预拟合/GN 主循环/[aff] 诊断）
   全部改用 uv_host。实测：首帧 err 330→92 且可下探到 lvl0，kf 2→5。
2. **平移激励门**：旋转主导窗口（本迭代实测 |dp|≈0.02m 而 flow=23px）的
   recoverPose t 方向与三角化深度不可信——迭代 2"运行间方差大"的根源。
   门：median_flow ≥ 1.6×θ_rot×200px（θ_rot 陀螺预积分，无需 v0/重力），
   不足则 bootstrap_.restart 重锚定等待。BootstrapResult 增 median_flow_px。
3. **连续失败重置回路 resetToBootstrap**：地标池坍缩（如 11 点）后每帧在
   lvl3 即失败 → 不建 KF → searchDepth 不补点 → 永久死锁。修复：VO 阶段
   连续 20 帧失败即整体重建 estimator（杜绝残留参数块引用）+ 新 bootstrap。
   对齐成功（kVio）后不再重置，防止撕裂已收敛尺度。
4. **边缘化两处崩溃修复**：
   a) marginalize() 的 marg_blocks 恒含 leaving KF 位姿，但其 hosted 地标全部
      退役时该参数块从未注册进临时 Problem → Evaluate CHECK-fail（abort）。
      修复：剔除未注册 marg 块（无信息可消）。
   b) VO 阶段退化窗口下消元产生不一致先验 → 堆损坏（corrupted size vs
      prev_size）。修复：对齐前完全不边缘化（marg_enabled = stage==kVio），
      与 yaml delay_marg_kfs 注释本意一致。
5. **vio_aligner 尺度下限**：s∈(1e-4,1e4) 接受过 s=0.014/0.000 的退化解
   （反复"对齐成功"又崩）。收紧为 s∈[0.02,100]。
6. **DirectTracker 细层回退**：某层 used<10 时不再整帧失败，沿用上一层收敛
   结果（stop_descend），仅最粗层失败才判失败。

### 端到端首次对齐（Retail_Street 全量，rate 1.0）
- [align] 第 31 次尝试成功：**scale=0.173**（单位基线→米），此后全程保持
  kVio，kf=30、marg solves=29、无崩溃、重置仅 1 次（迭代前为 39 次）。
- 指标：APE RMSE **9.15m**（v1: 8.27m，未改善）、track_fail **1200/1352
  (89%)**、RPE trans rmse 1.25m、Umeyama 路径尺度 38（轨迹形状仍差）。

### 遗留（下一迭代入口）
- **跟踪失败率 89% 是第一瓶颈**：对齐虽成功但 err 水平仍高（90-230），
  深度质量/曝光模型仍有系统性问题。建议：全量日志按 [gn] FAIL 签名分桶，
  区分"点少"与"err 高"；检查 lvl1 复审阈值 outlier_photo_ssd*9 是否过杀；
  考虑建 KF 的绝对内点下限（防弱 KF 使 latest_kf 观测池骤减）。
- 对齐后 VIO 的 IMU 因子/BA 质量未验证（cost=107871 偏大）。
- 诊断脚本：/home/ywj/p2_tmp/vc_show_gn.sh（bootstrap 后 GN 轨迹+FAIL 签名）。

---

## Iteration 4 · Task(4) 跟踪可靠性（Retail_Street，240s@0.35x，~839 帧）

### 根因拆解（两类，均有日志证据）
- **(A) 启动对齐双峰**：`applyAlignment` 盲接受对齐解。VO 窗口相对旋转 vs 陀螺
  预积分残差 `|rR|`：健康≈0.012 rad，崩坏≈0.046–0.070 rad。修复：对齐前加
  旋转一致性门 `kMaxRotResid=0.035`（对均值 |rR| 判定；超阈记 `[align] 拒绝对齐`
  并继续积累重试）。**收紧非放宽**，accept_err=14 与边界保护未动。
- **(B) 中途崩坏**：~帧 146 处发生**全局光照/曝光阶跃**（Tracker 仿射 a 0.98→0.76、
  b≈42 可补偿并继续跟踪），但 `searchDepth` 用**原始灰度 SSD** 无增益/偏置补偿 →
  阶跃后**最优深度假设的误差地板 > accept_err=14**（reanchor 在 2.09m 基线下
  最优 err_min=19.1 亦无法通过，几何正确时不可能如此 → 证明是光度偏移而非几何）
  → 新地标 `n_new` 由 242 塌缩到 ~0（见产物②）→ 点池失血 1301→9 → 位姿漂移
  （有限差速 |v| 冲到 7.8 m/s、KF 速度 v_kf 被污染到 2.2 m/s）→ 全部点 behind → 永久失败。

### 单因素修复（按序，各自可解释）
1. **深度搜索光度归一**（stereo_depth.cpp）：每个深度假设先拟合 (增益 a, 偏置 b)
   再取残差（仿射不变），平坦图案/Svv 过小回退 raw SSD，增益越界(a∉[0.2,5])回退。
   阈值 accept_err=14、边界保护不变。效果：`n_new` 由塌缩到 0 恢复为持续 100–400。
2. **边缘化越界堆损坏修复**（marginalization.cpp）：CRS `num_cols` 偶比
   `marg_tangent+keep_tangent` 多 1 → 旧实现按清单和分配 J 列宽 → 写 col=109 越界
   → `malloc(): invalid size`（曾致 core dump）。改为以 Ceres `num_cols` 为准校验，
   不一致则 `[marg-skip]` 打明细并安全跳过（防越界）。
3. **Tracker 仿射绝对有界**（direct_tracker.cpp）：GN 中 a,b 仅步长限幅，跨帧可漂到
   a≈0（预测≈常数 b 退化解）。对初值+每步更新做绝对 clamp（a∈[0.3,3.0], b∈[-80,80]），
   拒绝退化常数解；真实曝光差超范围则按高残差干净失败。

### 实测（同一 bag，track_fail 帧占比）
| 配置 | ok | fail | fail% | 崩溃 |
|---|---|---|---|---|
| ab12 基线（raw SSD） | — | — | 97.0% | 无 |
| ab14 基线+旋转门 | 146 | 693 | 82.6% | **core dump** |
| ab15 +光度归一+边缘化护栏 | 176 | 554 | 75.9% | 无 |
| ab16 +仿射绝对有界 | 267 | 463 | 63.4% | 无 |

### 三张产物（docs/）
- `iter4_01_track_fail_classification.png`：失败分类 before/ab15/ab16 对照（behind/
  photometric/projection…）。
- `iter4_02_exposure_depth_normalization.png`：每 KF `n_new`（raw SSD 塌缩 vs 仿射
  归一恢复）+ 总 fail% 对照。
- `iter4_03_imu_rotation_gate.png`：对齐窗口 |rR|（ab9 健康 0.012 vs ab12 崩坏 0.046）
  与门限 0.035。
- CSV 归档：`/home/ywj/p2_tmp/ab{12,15,16}_*track_fail_stats.csv`。

### 遗留（下一迭代入口）
- **中途发散未根除**：仿射归一使 n_new 恢复但质量偏松（9 点拟合 2 参数可接受错误
  深度），behind 仍占 460 帧。需给深度搜索加**纹理/视差可靠性判据**或对
  `q`/边界更严，避免"假深度"进池。
- **reanchor 空转**：`reanchored` 达 4.3 万次（每失败帧反复重建且严格 accept_err 下
  必然失败），应改为**一次性受控重初始化**（重置地标池/Host/关联图，保位姿/速度/
  Bias/尺度，P2 允许），并加退避，避免每帧空转。
- APE SE3/Sim3+RPE（参考=Super-LIO 输出）、P3 边缘化三类测试未做。

---

## Iteration 5 · 规划实验序列 C1/C2/C3：外部基准 DM-VIO + 退化场景 + 同口径对比（2026-12-01）

### 范围与声明
- DM-VIO（GPL-3.0，commit e306328）**仅外部运行**于 /home/ywj/third_party/，未并入本仓库。
- Retail 参考轨迹 = Super-LIO 输出（/home/ywj/slam_data/pcd/retail_street_superlio_poses.txt，
  1317 帧 TUM，dt 中位 0.1s），**非独立 GT**，绝对精度结论受限。
- BSW（Bright_Screen_Wall）无参考轨迹 → 仅内部诊断（楼梯间/走廊 bag 本地不存在，
  经用户确认以 BSW 替代）。
- **评测链两处口径修复（本轮发现，影响所有旋转类指标）**：
  1. c_eval.py 四元数顺序：TUM 文件 xyzw → evo PoseTrajectory3D 需 wxyz（此前旋转类
     指标全部无效，本轮重跑修正）；
  2. DM-VIO resultScaled.txt 本身已是 IMU 系 TUM 8 列，直接评测；不得再乘 T_cam_imu
     （否则 body 系多转一个外参旋转 → RPE rot 无效；APE 平移与相对旋转**角度**不受影响，
     c_check_rotseq.py 数值验证两份转换 max|Δangle|=0.0002°）。
- 评测脚本：/home/ywj/p2_tmp/c_eval.py（APE 双口径 align+scale / align only、RPE
  trans/rot、旋转 HF=δ1s 旋转 RPE 减 11 样本滑动平均后的 std）。

### C1：原版 DM-VIO 跑 Retail_Street（1351 帧处理完成，mode=1 preset=0）

| 指标（vs Super-LIO 参考） | DM-VIO metric (resultScaled) | DM-VIO visual (result.txt) | visual_c (c3_c3_full 重评) |
|---|---|---|---|
| APE RMSE（align+scale） | 9.12 m | 9.12 m | **7.82 m** |
| APE RMSE（align only） | 664.1 m | 117.3 m | **9.05 m** |
| 估计路径长 | 2316 m（真 66.7 m，**错 34×**） | 414 视觉单位 | 7.76 单位 |
| RPE rot d1.0 RMSE / mean | **0.376° / 0.249°** | 0.376° / 0.249° | 15.88° / 9.71° |
| 旋转 HF（1s，std） | **0.149°** | 0.149° | 5.95° |
| RPE trans d1.0 RMSE | **0.60 m** | 0.60 m | 1.45 m |

结论：
1. **旋转链质量达标**：DM-VIO 1s 旋转误差 mean 0.25°、HF 0.15°——该相机+IMU 硬件与
   标定足以支撑高精度旋转，solution_c 的 IMU 紧耦合路线物理上可行。
2. **DM-VIO 尺度估计在该 bag 灾难性失败**：metric 路径 2316 m vs 真 66.7 m（scale=5.59
   被一致应用但错误）。佐证：bavel 积分 ~2050 m（mean|v|=17.1 m/s×120.5 s）、
   CoarseIMUInit normalized error 持续增长 1500→3087、aff_light a=-204/b=120 极端
   （图像统计本身正常 mean=133.8/std=52.3）。视觉轨迹形状正确（411 单位 ≈ 6.16 单位/m，
   合理量级）。
3. **visual_c 短板正是旋转**：HF 5.95° vs DM-VIO 0.15°（差 40×），rpe_rot max 122°
   存在跳变段；平移 ATE 反而略优（7.82 vs 9.12 m）→ solution_c「IMU 融合压旋转 HF」
   的动机得到量化验证。
- 脚本：c_run_dmvio.sh、c_run_vc_full.sh、c_eval_dmvio2.sh、c_decisive.sh；
  结果 /home/ywj/third_party/results/retail_dmvio_run1/。

### C2：退化场景 Bright_Screen_Wall（667 帧 ~67 s）
- 标定：BSW 与 Retail 在 bag 内官方 calibration.yaml 为同一组（Rcl/Pcl/fx 全同，同机
  采集），参数沿用 retail_street 数据目录。
- 提取注意：BSW bag 内图像 1280×1024（Retail 已是 640×512），须按官方 scale 0.5 流程
  全分辨率去畸变→INTER_AREA 缩放（c2_extract_bsw.py）；IMU 13515 样本，g→m/s²（z≈9.8）。
  亮度 mean 63.7 无全局过曝 → 退化性来自屏幕墙面纹理/反光而非全局曝光。
- **DM-VIO：初始化阶段确定性崩溃**（~帧 104，PGBA 建图后抛 Sophus
  "Quaternion is (near) zero!"，exit 134；preset=1 在同一位置复现）。
  CoarseIMUInit normalized error 1771–2125、光度能量 A~1.5M 异常大 → 开箱即用不可用。
- **visual_c：跑完但大面积失效**：track_fail 446/668（67%），591 帧轨迹呈"冻结+跳变"
  形态（步长中位数 0、70 次跳变 max 94.6 单位、相邻旋转 p95=116°）。
- 结论：**退化场景下外部 SOTA（DM-VIO）与自研 visual_c 均不可靠** → solution_c 需要
  专门的退化处理：旋转由 IMU 支撑、光度异常检测、退化感知初始化。
- 脚本：c2_prep.sh、c2_run_dmvio.sh、c2_run_dmvio_p1.sh、c2_run_vc.sh、c2_vc_check.py；
  数据 /home/ywj/third_party/data/bsw/。

### C3：同时间戳轨迹对比 + 遗留
- C3 量化口径（旋转 HF / ATE / 局部相对运动误差）已在 c_eval.py 固化，上表全部指标
  由其产出；三方=DM-VIO / visual_c / Super-LIO 参考。
- 遗留（下一迭代入口）：
  1. BSW 无参考轨迹，visual_c 在 BSW 仅内部诊断；可跑 Super-LIO 生成参考后补同口径对比。
  2. DM-VIO 尺度失败根因未深挖（候选：aff_light 异常、gamma/vignette 标定缺失、
     初始化窗口平移激励不足）。
  3. 多轮分布（n≥5）未做：DM-VIO / visual_c 各 5 轮取 mean±std 再下最终结论。
  4. FAST-LIVO2 本体未跑（C3 规划含之），以 Super-LIO 参考代替。

---

## Iteration 6 — 旋转 HF 攻坚：IMU 链路修复与"假好"的发现（D1 收尾）

日期：2026-12-02。目标：visual_c 旋转 HF 5.95° → <1°（DM-VIO 0.149°）。

### 改动清单（全部保留）
1. **失败帧旋转陀螺推进**（visual_c_pipeline.cpp propagateTo/handleVoVio）：
   跟踪失败帧不再整体冻结 last_T_w_i_，旋转由 IMU 预积分推进、平移保持。
2. **静止段陀螺 bias 估计**（kWaitAnchor）：gyroStats 返回值严格校验后取
   1s 窗口陀螺均值为 bg_init_（Retail 实测 0.003 rad/s）；修复此前
   "gyroStats 失败时误用未初始化 mean"的 bug。run3 验证 bg=[0.0028,-0.0007,
   -0.0008] 与 sqlite 直读 bag 独立测量一致。
3. **vio_aligner 闭式解 bg 污染防护**（applyAlignment）：静止段估计与对齐
   闭式解差 >0.02 rad/s 时强制用静止段值（闭式解曾被短窗口视觉旋转误差
   污染到 0.0559，错 18 倍）。
4. **成功帧旋转 IMU 一致性门**（rot-gate，vio.rot_gate_deg=1.0）：视觉 GN
   旋转与陀螺预积分差 > max(5σ, 1°) 时旋转取 IMU 值、该帧不落 KF。
5. **propagateTo 尾部 IMU 缺失零阶外推**：图像 stamp=header+0.1s
   （img_time_offset）+ 离线按 stamp 序回放 → 处理图像瞬间 IMU 恒缺尾部
   0.1s → range() 恒失败（无IMU 曾达 51%）。用最后陀螺样本外推补齐后
   无IMU=0。
6. **跟踪点深度过滤**：收集跟踪点时跳过 rho<=0 与超界深度地标
   （stereo.min/max_depth），消除负深度 warp 的 projection 失败源。
7. 参数成员化：pyramid_levels 等从硬编码改读配置（实验开关）。

### 实验记录（Retail_Street 全量 1355 帧）
| run | 配置 | ok | kf | 无IMU | HF | rpe_rot d1.0 mean | path_len |
|-----|------|----|----|-------|----|-------------------|----------|
| run2 | bg=0、失败帧冻结 | 198 | 141 | 51% | 5.46° | 6.74° | — |
| run3 | bg 修正+rot-gate | 39* | 141 | 51% | — | — | — |
| d1_...3734 | +外推 | 167 | 0 | 0 | 32.4° | 17.1° | 804m |
| d1_...3990 | +外推+深度过滤 | 165 | 2 | 0 | 34.1° | 18.1° | 815m |
| d1_...4131 | +6 层金字塔/40 迭代 | 88 | 33 | 0 | 未评 | — | — |

*run3 icost=545940 为既有问题（与 run2 分项逐位一致，bg 无关）。

### 关键诊断结论
1. **imu-cost 暴增与 bg 无关**：run2/run3 的 pos=1.44e6 分项逐位一致。
   根因是 VO 阶段视觉平移已坍缩（对齐窗口 KF 间距 p50=0.005m vs
   对齐速度 1.1 m/s），IMU 因子如实报告矛盾（raw pos 0.68m）。σ_pos
   （acc_noise 口径 ~mm 级）下白化残差上千、8 次迭代无法收敛 → ok 骤降。
2. **HF 5.46° 是"假好"**：前端 ok 率仅 12-15%，ok 帧之间位姿跳变
   （path_len_est 815m vs ref 67m）。失败帧冻结把跳变"抹平"（误差被
   隐藏），失败帧旋转推进则让跳变多帧延续计入 RPE → HF 反而变大。
   真正瓶颈是**前端跟踪可靠性**，不是旋转链路。
3. **跟踪失败主导原因**：帧间视差 ~40px（10Hz×1.1m/s×深度 1.8m）+
   4 层金字塔/每层 4 次 GN 迭代不足；6 层金字塔实验失败（全分辨率下
   顶层 20px 宽，pattern 采样越界，点失败暴增 8 倍）——DSO 原版金字塔
   起始为半分辨率，不能直接照搬层数。
4. **projection 失败占 56%**：深度初始化质量差（bootstrap depth_med
   波动 6.7B-80B，max 241m 远超 30m 上界）。

### 下一步（Iteration 7 方向）
按用户授权大篇幅移植 DM-VIO coarse tracking 精神：
1. **光度 GN + IMU 先验联合求解**帧间增量（CoarseTracker computeCoarse-
   Update 模式）：旋转块加 IMU 正则 λ·I，光度差时 IMU 兜底，ok 率与
   初值敏感性同时解决——这是 ok 率 12% 的根治方向。
2. 深度初始化重做：DSO 式深度滤波器/金字塔半分辨率起步。
3. 评测口径修正：HF/RPE 应在剔除前端失效段的"有效轨迹"上报告，避免
   "冻结=假好"的指标幻觉。

---

## Iteration 7 — DM-VIO 式光度 GN + IMU 旋转先验联合求解：ok 率 12%→100%，HF 5.03°→0.32°（目标达成）

日期：2026-12-02。目标（用户授权"大篇幅参考 DM-VIO"）：前端 ok 率 12%→>50%，
旋转 HF（1s std）5.46°→<1°。

### 7a 改动（IMU 旋转先验，参照 DM-VIO CoarseTracker.cpp:600-630 精神）
1. **DirectTracker 旋转 IMU 先验**（direct_tracker.cpp track()）：GN 循环内旋转块加
   `λ·I` 正则、g 加先验残差 `λ·logR(R_priorᵀ·R_cur)`，R_prior=帧初值（含陀螺预积分
   旋转）；体扰动约定下 ∂r_rot/∂θ≈I。λ = imu_rot_weight/max(σ_rot,0.01)²
   （weight=100 → λ≈1e6，yaml `vio.imu_rot_weight`）。
2. **分级判定 imu_dominant**：光度内点 kept≥10 = 全信任；kept<10 且 λ>0 = IMU 主导
   （仍判 ok，旋转=先验主导，平移=光度/衰减外推）；kept==0 回退初值。
   handleVoVio 对 imu_dominant 帧：发布+setPropRef(observed=false)+consec_fail_++，
   **绝不落 KF/不记观测**。
3. 失败路径/统计：TrackResult.imu_dominant、[diag] track_imu_dominant_frames 行。

### 7a 实测（run1，d1_1796150189）
- track_fail=0（1246 帧，ok 率 12%→100%）；imu_dominant=1170、光度全信任仅 76。
- **相邻帧相对旋转误差 median 0.061° / p90 0.334° / p99 0.851°（DM-VIO 量级 0.249°）**；
  对齐 scale=0.966、path 63.6m vs ref 67.0m（Iteration 6 曾 815m）。
- 但评测 rpe_rot rmse 11.45°、HF 5.03°——被两处**轨迹撕裂**污染（非跟踪问题）：
  ① bootstrap 占位帧 publishPose(Identity,false) 写进 TUM → bootstrap→锚定切换处
  120.06° 跳变；② applyAlignment 世界系重基准只变换窗口 KF、未变换已发布历史
  → 85.48° 跳变。剔除撕裂对后旋转精度已达标。

### 7b 改动与实证（撕裂消除 + 一次失败实验）
4. **TUM 占位门**（visual_c_pipeline.hpp/cpp）：新增 tum_active_，bootstrap 成功置位、
   resetToBootstrap 复位；publishPose 仅 tum_active_ 时写 TUM。修复撕裂①。
5. **TumWriter::rewriteTransform(Rg,s)**（tum_writer.hpp）：已发布历史按与窗口 KF
   同一变换 R→Rg·R、p→s·Rg·p 重写；applyAlignment 中调用。修复撕裂②。
6. **实验 7b1（已回退）**：尝试让 imu_dominant 帧走正常 KF 判定以缓解地标饿死
   （run1 KF 只能建于 76 个全信任帧，池 425→15）。实测 inl=2-8 的帧建 KF 产生
   空锚（id=38 n_new=0、仿射 a=0.655/b=68.7）→ 候选点池瞬间归零 → 之后 1155 帧
   全 points=0 死亡（ok 91/1246，rot-gate 39 帧 1.2-1.6° 拒绝、reanchor 因窗口 KF
   基线毫米级全部推迟）。**结论：imu_dominant 帧禁建 KF 是正确设计**，回退 7a 语义。

### 7b2 终测（d1_1796151464，Retail_Street 全量 1355 帧，vs Iteration 6 / DM-VIO）
| 指标 | Iter6（改前） | DM-VIO 参考 | **7b2** |
|---|---|---|---|
| track_fail | ~88% | 0 | **0（1246/1246 ok，imu_dom=1151）** |
| 旋转 HF（1s std） | 5.46° | 0.149° | **0.321° ✅ <1°** |
| rpe_rot d0.5 rmse / max | 15.88° / 122° | 0.376° / — | **0.863° / 2.72°（无撕裂）** |
| rpe_rot d1.0 rmse | 15.88° | 0.376° | **1.26°** |
| path_len_est | 815 m | 2316 m（尺度错） | 48.1 m（ref 67.0） |
| APE RMSE（align+scale） | 9.15 m | 9.12 m | 8.24 m |
- 对齐一次成功 scale=0.966、|g|=9.795；rot-gate 39 帧兜底正常。
- 两项验收目标均达成：ok 率 100%（≥>50%）、HF 0.321°（<1°）。

### 遗留（下一迭代入口）
1. **平移欠行程 28%**：path 48.1 vs 67.0 m、eval Umeyama scale 2.09——VO 平移坍缩
   老病（KF 间距毫米级 → 深度搜索不可观测 → imu_dominant 段 coasting）未根治，
   与 icost=4.9e7 偏大同源（IMU pos 因子如实报告矛盾）。这是平移精度/APE 8.2m
   的主因，也是与 DM-VIO（RPE trans 0.60m vs 我们 1.49m）的主要差距。
2. 地标池饿死仍在（KF 仅建于光度全信任帧）：7b1 证明不能靠 imu_dominant 帧建 KF
   解决；正确方向是提高光度全信任率（深度初始化质量/仿射模型），或 reanchor 放宽
   参考 KF 基线下限（当前 0.06m 在平移坍缩段永不满足）。
3. Bootstrap Identity 不再入 TUM 后，TUM 首帧从锚定帧起算（1133 行）——评测脚本
   时间戳同步不受影响。

----

## Iteration 8 — 地标饿死根治（点池清理 + 重建自愈）：跟踪/PCD 打通，平移仍欠行程

日期：2026-12-02。目标（用户授权"B"）：①后 90% 路径恢复光度跟踪与地标创建 →
PCD 全程覆盖；②改善平移欠行程（7b2 path 48.1 vs ref 67.0）。硬约束：**必须先清
死点再允许建 KF**（7b1 空锚死循环教训）。

### 8a–8b 点池清理 + 环境健康门
1. **地标退役**（`SlidingWindowEstimator::retireLandmark`）：前端对连续
   `kPoolCleanConsecFail=8` 帧跟踪失败的地标移出活跃图（in_backend=false），对象
   保活 parked 池防边缘化先验参数地址复用。实测每 run 退役 2367–2884 个死点。
2. **健康门**：`inliers≥30` 才累计 consec_fail（避免低内点帧误退役）；BA 后
   `syncPropVelFromBA` 把 BA 平移速度同步到传播器，消解"BA 已收敛但死推不变速"。

### 8c 传播速度状态机（VelMode）
`VelMode{kDiff, kKeep, kDecay}`：健康帧差分定速；`imu_dominant`/重建帧保速
（不污染）；完全失败帧衰减。另加"无参考锚兜底重建"与空图不衰减（避免空帧把
减速冻结）。修复 7b2 遗留的 reanchor 无参考 KF 永久推迟（原 0.06m 基线下限在
平移坍缩段永不满足）。

### 8d 低产强制重建
`kRebuildStreak=4`：连续 4 帧建点产出为 0 则强制重建地标池（锚定当前最佳 KF），
打断"点池空 → 无观测 → 无法建点"的静默死亡。

### 8e 首次全量结果（kf=383 / fail 12.5% / PCD 0 / path 195.6）
地标饿死主链已断：kf 383、fail 仅 12.5%、健康段全程建 KF。但暴露两个新问题：
①PCD 仍为 0 点（关机只导出"现池"，末次低产重建清池后为空）；②path 195.6m
（ref 67.0）严重过冲，逐帧跳变 47 帧 >1m（max 80.8m）。

### 8f 历史累积 + 传播位姿 + 确定性修复（含一次回退实验）
3. **PCD 历史累积**（`accumulateLandmarksToDump`）：每次重建清池前把成熟地标
   （in_backend/mature/ρ>0/深度在 stereo 区间/host 在窗）投到世界系，0.05m 体素
   去重存入 `pcd_hist_`；关机 `writeLandmarksPcd` 写 ASCII PCD。实测 1677–6020 点。
4. **imu_dominant 发布传播位姿**：该分支原用 `tr.T_w_c*T_c_i`（含低内点 GN 的
   4–6m 平移跳变），改为发布 `T_w_i_prop` 并把 `T_w_i_cur` 传给 reanchor。
5. **实验回退（8f1）**：`trimWindowToHostAfterRebuild`（重建后窗口裁到 host 单帧）
   → 深度重建参考基线恒 0.000 → 每 3 帧"无参考"重建死循环，kf=63、fail 82%
   （1113/1355）。**已彻底删除该函数**（保留 marginalizeOne 原裁剪逻辑）。
6. **确定性缺陷修复**：`visual_c_app.cpp` 图像回调 `submitImage` 缺 keepalive，
   `cv_ptr` 析构后 worker 读已释放图像内存（use-after-free）→ 改传 `cv_ptr` 作
   keepalive。修复后 run 间仍不稳定（kf 58–347），另有未定位的浮点级微差源。

### 8i 发布合理性门 + 速度上限（path 195.6 → 58.8，跳变 47 → 2）
根因证据：退化段 `|v|=3.00`（kDiff 差分 4–6m/帧被钳到 3m/s 死推 60s）是 path
过冲主因；低内点帧（inl 22 / flow 470px / 曝光跳变 a=0.300 b=80.0）GN 平移跳变
是逐帧跳变主因。三处最小修复：
7. **发布平移门**（健康帧）：`dp=|T_w_i_cur.t − T_w_i_prop.t| > 2.5·dt+0.15` →
   平移取传播值（日志 `[pub-gate]`，实测触发 4–11 次/run）。
8. **kDiff 速度门**：差分速度仅当 `0.12≤|v_new|≤2.5` 才更新传播器（上限防跳变
   炸速、下限防冻结）。
9. **BA 速度同步上限**：`syncPropVelFromBA` 中 `vn>2.0` 保留旧速度。
结果：path 195.6→58.8m、逐帧跳变 47→2 帧（max ≤1.5m）、PCD 4251–6020 点。

### 8j 速度下限防冻结（当前版本）
10. 绝对钳制块补下限：`1e-6<vn<0.25` 缩放到 0.25m/s（kMaxPropVel 仍 3.0）。
   针对 8i 冻结段（[10-20]s、[110-130]s 位移 0）。效果有限：仍存在冻结段。

### 终测（Retail_Street 全量 1355 帧，ref path 67.0m）
| 指标 | 7b2（改前） | 8e | 8i | **8j-1** | **8j-2** | **8j-3** |
|---|---|---|---|---|---|---|
| kf / fail | — | 383 / 12.5% | — | 245 / 520 | 58 / 987 | 115 / 828 |
| rpe_trans d0.5 rmse / max (m) | 1.49 / — | 0.342 / — | 0.355–0.370 / — | **0.351 / 0.712** | 0.444 / 1.449 | 0.382 / 1.497 |
| rpe_rot d0.5 rmse (°) | 0.863 | 1.238 | ~0.9 | **1.159** | 0.813 | 0.932 |
| path_est (m) | 48.1 | 195.6 | 19–39 | **45.9** | 24.9 | 28.8 |
| Umeyama scale | 2.09 | — | — | 0.475 | 1.235 | 0.917 |
| 逐帧跳变 >0.5m | 撕裂 2 | 47 帧>1m (max 80.8) | 2–3 | 2 | 2 | 3 |
| PCD 点数 | 0 | 0 | 4251–6020 | 4631 | 1677 | 5062 |
- 达成：地标饿死主链断开（点池清理 + 重建自愈生效）、PCD 全程非空（1.7k–6k）、
  path 过冲（195.6m）与逐帧跳变（47 帧）已修。
- 未达成：平移欠行程仍在（path 24.9–45.9 vs 67.0）；冻结段未根治。

### 遗留（下一迭代入口）
1. **run 间混沌不稳定**：同二进制 kf 58–347、fail 12.5%–73%，单跑评测失真。已修
   UAF、固定 cv::theRNG/OpenCV/Eigen/Ceres 线程，但首个分歧仍出现在 VO 期 KF6
   （n_new 224 vs 223，1 个地标差 → 混沌放大）；需继续定位残余非确定性（未初始化
   内存/浮点归约顺序），再用多次跑中位数做验收。
2. **平移欠行程 24.9–45.9 vs 67.0**：与 7b2 同源（KF 间距毫米级 → 深度不可观测 →
   imu_dominant coasting），8j 的下限只缓解冻结、未恢复行程；需从深度初始化质量/
   仿射模型/BA 平移弱约束方向继续。
3. **冻结段**（8i [10-20]s、[110-130]s 位移 0）：kDiff 下限 0.25 效果有限，需查该
   段是否 imu_dominant 持续 + 传播速度被 kKeep 长期锁在低速。
4. PCD 点数仍随 run 波动（1677–6020），依赖健康段比例，稳定后应固定体素/上限。

## Iteration 9：run 间混沌根治（两处非确定性源 + 全程位级一致达成）

### 9a [init-fp] 指纹定位第一处：queue 背压误杀 IMU（9a-1 → 9a-2）
11. **kWaitAnchor 的 bg_init_ 赋值处加 [init-fp]**（gyroStats 窗口样本数/fg/bg %.17g）。
    双跑结果：`n=204 vs 203`、t0/t1/front 位级相同、fg 差 0.017、bg 差 2.1e-5——
    静止段 IMU 缓冲差 1 条样本。bag 头部 437.51s 起为纯 IMU 段（~40 条），第一帧
    图像 submitImage 入队时队列积压 >30 → `queue_.size()>30 → pop_front()` 丢掉
    **最旧的 IMU**（submitImu 本身无丢弃逻辑，但图像丢弃会 pop 掉之前积压的 IMU）；
    丢哪条取决于 producer/consumer 竞速 → bg_init_ 差 2e-5 → #110 起混沌放大。
12. **修复（9a-2）**：背压只丢最旧的图像事件（从队头找 kImage erase），IMU 绝不
    丢弃；新增 `[queue-full]`（队列全为 IMU 不丢）/`[queue-drop]` 日志。修复后双跑
    [init-fp] 位级一致（n=205/205，fg/bg 完全相同），前 ~136 帧全部指纹（[fp]/
    [fp-prop]/[fp-kf]）位级一致——bootstrap、VO 全程、对齐全部确定。

### 9b [marg-fp] 定位第二处：Ceres GetParameterBlocks 遍历序（9b-1 → 9b-2）
13. 首分歧推迟到**第一次边缘化**：`[marg] lam_min=-1.24e-07 vs -8.73e-08`（H 不同）
    → 曝光 b 差 1 ULP → 混沌放大。而 #136 [fp] R/p/affine 一致（solve 输出一致）
    → marg 输入状态无指纹覆盖部分分叉。加 [marg-fp]（marg/keep 逐块 sum %.17g）：
    **marg_sum 位级一致、keep 块数值集合完全一致但块排列 run 间不同**——keep_sum
    差 7e-15 纯粹是累加序不同。keep 顺序来自 `tmp.GetParameterBlocks()`，Ceres
    ProblemImpl 用 unordered_map<double*,…> 存参数块，遍历序随指针地址变化。
14. **修复（9b-2）**：keep 块改为按 window 确定顺序重建（逐 KF：pose→affine_a→
    affine_b→[v,bg,ba]，HasParameterBlock 过滤 + marg 排除 + 去重），不再依赖
    GetParameterBlocks 返回序。ordered_ptrs（J 列序）同源自该清单，一并确定。

### 9c 确定性验证（同二进制 taskset -c 0 单线程离线）
15. 双跑：噪声（queue-full/时间戳/计时）过滤后 diff **仅剩 4 行**（solve_ms=332
    vs 319 计时）；2515 条 [fp]、45 条 [marg-fp]、23 条 [kf] 全部位级一致，
    **全程零状态分叉**。
16. **3 连跑验收：两两 diff = 0 行**，轨迹/评测完全可复现——遗留项 1（run 间
    混沌）根除，单跑评测不再失真。

### 终测（Retail_Street 全量 1355 帧，3 跑位级相同，下列为该确定轨迹）
| 指标 | 8j 分布（3 run 混沌） | **i9 确定轨迹** |
|---|---|---|
| 两两 log diff | 数千行 | **0 行** |
| kf / track_fail | 58–347 / 12.5%–73% | 53 / 661（48.8%） |
| rpe_trans d0.5 rmse / max (m) | 0.351–0.444 / 0.71–1.50 | **0.308 / 0.762** |
| rpe_rot d0.5 rmse (°) | 0.813–1.159 | **0.798** |
| rot_hf std (°) | — | 0.316 |
| path_est (m) | 24.9–45.9 | 16.9（ref 67.0） |
| Umeyama scale | 0.475–1.235 | 0.533 |
| APE rmse (m) | — | 9.13 |
| PCD 点数 | 1677–6020 | 1589 |
- 说明：修复 2 改变先验块排列 → 求解数值路径变化 → 落在原混沌分布的另一条实现
  路径（对 ULP 敏感的结构问题不变）。局部精度（RPE/rot_hf）处于 8j 分布最好
  水平，但欠行程（path 16.9）与 fail 占比（48.8%）处于分布低端，全局 APE 大。
- 达成：**run 间混沌根除**（两处非确定性源修复 + 全程位级一致 + 多跑可复现）。
- 未达成：平移欠行程（遗留项 2）、冻结段（遗留项 3）仍在——现在是确定性代码
  路径上的真·结构问题，可按单轨迹稳定调试，不再被评测失真干扰。

### 遗留（下一迭代入口）
1. ~~run 间混沌~~（已根治：queue IMU 误杀 + GetParameterBlocks 遍历序，两处修复）。
2. **平移欠行程 16.9 vs 67.0**：确定轨迹上的结构问题。fail 48.8% + scale 0.533
   表明行程被 imu_dominant coasting 吃掉大半；从深度初始化质量/仿射模型/BA 平移
   弱约束方向继续。
3. **冻结段**：kDiff 下限 0.25 效果有限；单轨迹上可直接定位 [10-20]s/[110-130]s
   的分支走向。
4. PCD 1589 点偏少且与 fail 高相关：先解决 2/3，再固定体素/上限。

---

## Iteration 10（2026-12-02）：欠行程根因链——searchDepth 增益归一 + 两处自愈死锁修复

### 目标（承接 9 遗留 2/3）
确定轨迹（单跑可信）上定位平移欠行程（16.9 vs 67.0）与冻结段的结构根因，最小修复。

### 证据链（d1i9v_1796208722，全程归一化日志 + 逐秒速度对比）
1. **速度时间线 vs 参考**（分段均速 m/s）：
   - [0-10]s est 0.50 / ref **0.01**（静止段虚走）
   - [10-58]s est **0.00 / ref 0.61**（丢 ~29m——主冻结段）
   - [58-118]s est 0.19 / ref 0.53（0.25 = kKeep 死推下限钳制值，巡航）
   - [118-124.6]s est 0.00 / ref 0.45（再次冻结）
2. **全部失败帧 `points=0 behind=0 oob=0 photo=0 used0=0`**（34 帧抽样 100%）——
   候选点池空，不是匹配质量差。
3. **重建日志**：曝光跳变段（kf-gate a=0.300 b=80.0）searchDepth err
   min/mean/max=21.1/4.5e17/1e18（阈值 14）→ n_new=0-4/900 ×6 次 → 强制低产重建
   **清空 3241 健康地标、新点 0**（t=10.9s）→ 点池全灭。
4. **定量解释 err 爆炸**：searchDepth 原只做偏置归一（增益固定=1）。当前图案对比
   度是参考的 0.3 倍（a=0.3）→ 残差 ≈ (1−a)²×对比度² → min err 21.1 ≈ 0.49×43
   （典型 Svv/kPatternSize），与 21-216 区间吻合。
5. **死锁闭环**：池空 → 全帧失败 → 死推速度被锁 0（近零 BA 速度 sync + kKeep
   不抬 + 下限钳制不覆盖 vn≤1e-6）→ 位置冻结 → 与参考 KF 基线恒 3.93m → 后续
   重建沿错误位姿搜索 err=1e18 → 自愈永久失效（29 次强制重建无效）。

### 修复（3 处，均最小）
1. **searchDepth 增益归一**（stereo_depth.cpp L70+）：最小二乘拟合 g=Svc/Scc，
   SSE = Svv − Svc²/Scc（ZNSSD），仅 g∈[0.25,4] 时采用，否则退回偏置归一。
   → 实测 err min 21-216 → **1.0-5.7**（曝光段重建恢复产出 68/779 新点）。
2. **syncPropVelFromBA 拒采近零 BA 速度**（visual_c_pipeline.cpp）：vn < 0.15 m/s
   不覆盖死推速度——点池全灭/窗口退化期 BA 速度 ~0（窗口 KF 全由死推锚成、
   平移无观测），采纳即冻结（[10-58]s v=0.00 的直接来源）。
3. **锚重建整窗重置**（visual_c_pipeline.cpp L486+）：窗口里漂离 host >6m 的 KF
   必须清理，否则参考基线恒 22m（实测）→「无可用参考 KF」每 3s 锚重建循环到
   轨迹结尾（26 次锚重建、6539 地标二次清空）。漂离块若是**锚定帧**（pose_fixed，
   k=0 永不可边缘化——实测 22m 老锚正是视觉健康期 KF，死推冻结期锚 KF 全堆在
   host 同点基线 0.000）则逐个边缘化不可能，整窗重置：window.clear() +
   clearPreintCache()（新增公开方法），dropPrior 已执行，host 即新锚定帧。

### 验证（d1i10v_1796210150/182 = 增益归一+sync 门槛版；10554/10586 = 含整窗重置）
| 指标 | i9 基线 | i10（增益归一版） | i10（含整窗重置） |
|---|---|---|---|
| rpe_t0.5 rmse/max | 0.308 / 0.762 | 0.338 / 0.877 | 0.338 / 0.877（rot rmse 0.955） |
| path est/ref | 16.9 / 67.0 | **29.2 / 67.0** | 29.2（行为质变，路径巧合抵消） |
| APE rmse | 9.13 | **7.88** | 7.88 |
| scale | 0.533 | 0.506 | 0.506 |
| 确定性（2 连跑 diff） | 0 | **0** | **0** |
| 强制低产重建 | 29 | 2 | 2 |
| 锚重建死循环 | — | 26 次到结尾 | **0 次** |

分段速度（增益归一版）：**[20-58]s est 0.66 vs ref 0.62——视觉恢复真实跟随**（i9
时该段完全冻结）。含整窗重置版暴露下一层问题：
- [0-33]s 近停 0.02-0.07（比 i9 虚走 0.50 更接近真值 0.01，但对齐后死推速度偏低）
- [34-47]s IMU 主导过速 1.76 m/s（ref 0.62，钳制上限 2.0 附近饱和）
- [48-124]s 冻结 v=0.00（视觉池再空后死推速度仍归零——sync 门槛挡住了 BA 拷贝，
  但速度本身无来源可保持）

### 结论
- 欠行程主根因实锤：**曝光跳变段 searchDepth 无增益归一 → 深度初始化全灭 →
  强制重建清空健康池 → 点池死锁**。增益归一是本轮核心收益（path +73%、APE −14%、
  [20-58]s 真实跟随）。
- 锚重建「无参考」死循环结构性根除（整窗重置），自愈链路不再有永久卡死分支。
- 残余问题已从「视觉系统死亡」转变为「对齐/IMU 主导期速度状态失真」——三类
  模式（近停/过速/冻结）都是死推速度初始化与保持策略问题，视觉池空时的速度
  维持需要锚定到 IMU 积分而非上次 BA/差分值。

### 遗留（下一迭代入口）
1. **死推速度状态机重设计**：池空期速度来源应为 IMU 预积分速度增量（或对齐后
   速度），而非 kKeep 保持+下限钳制；[34-47]s 过速（1.76 vs 0.62）说明钳制上限
   2.0 过宽、[48+] 冻结说明速度无源可保。
2. **[0-33]s 对齐后速度偏低**（0.02-0.07 vs ref 起步 ~0.3）：对齐闭式解的
   v_k = Rg·r.v[i] 缩放后偏小，检查 r.v[i] 来源（VO 窗口平移偏小 → scale 归一
   后速度压扁）。
3. 曝光段 KF 建立后仍见 err mean 1e17/1e18：增益归一只救回 min 部分，mean 巨大
   说明多数假设仍出画/无效（p_ref.z<0.05 或投影出画）——检查假设深度范围与
   基线几何有效性过滤是否过严。
4. PCD 点数与 fail 占比随视觉恢复期延长应自然回升，暂不调参。

### 同口径基准对比（DM-VIO C1 复评 vs i10，c_eval.py d0.5，2026-12-02）
DM-VIO（Iteration 5 C1 已跑，resultScaled.txt）以 i10 相同口径重评：

| 指标 | DM-VIO metric | visual_c i10 | visual_c i9 |
|---|---|---|---|
| APE align+scale (m) | 9.12 | **7.88** | 9.13 |
| path est/ref (m) | 2316/66.7（34× 错，scale 0.003） | 29.2/67.0 | 16.9/67.0 |
| RPE trans d0.5 rmse/max | 0.303/0.540 | 0.338/0.877 | 0.308/0.762 |
| RPE rot d0.5 rmse (°) | **0.379** | 0.955 | 0.798 |

- 结论 1：原版 DM-VIO 在 Retail_Street 尺度估计灾难失败（Iteration 5 已归因），
  对齐后 APE 9.12m——当前 visual_c APE 7.88m 已略优于它；考虑到参考轨迹为
  Super-LIO 输出（非 GT），7-9m 很可能接近该相机+IMU+该参考口径下纯视觉方案的
  可达成上限区。
- 结论 2：真正落后的单项是**旋转**（0.955° vs 0.379°，2.5×）：池空期死推衔接
  破坏旋转 HF——与遗留 1（死推速度状态机重设计）同一入口。



---

## Iteration 11：死推速度状态机重设计（kImu 锚定 IMU 预积分）+ 闭式解速度门控

日期：2026-12-03 ｜ 包：super_livo_visual_c ｜ 数据：Retail_Street（1355 帧）
入口：i10 遗留 1/2——池空期速度三类失真（[34-47]s 过速 1.76 冻结、[48-124]s 冻结
v=0、[0-33]s 近停 0.02-0.07）与对齐后速度偏低（v_k = Rg·r.v[i] 来源）。

### 根因定位（i11-1，日志证据）
- kKeep：失败帧速度=上次发布值保持 + 下限钳制 → [48-124]s 冻结 v=0.00（无源可保）；
  差分速度在锚重建瞬间冲 2.41 m/s 并保持 13.3s（kKeep 拒绝更新）。
- 闭式解 v_k = Rg·r.v[i]：量测 |v| ∈ [0.03, 2.07]，视觉单位速度直接乘 s 后
  未做合理性校验 → [0-33]s 近停 0.02-0.07（VO 窗口平移偏小被 scale 压扁）。
- v_kf 冻死 0.11：BA 速度在曝光退化段贴近 0，直接拷贝拖累死推。

### 修复（i11-2，四处入码）
1. **VelMode::kImu**（visual_c_pipeline.hpp/cpp setPropRef）：stage==kVio 且
   dt∈(1e-3,0.5) 时用 imu_buf_.range(prop_ref_stamp_,stamp) 预积分，
   bg/ba 取 window.back()（空窗回退 bg_init_/ba=0），
   `v += R_ref·dv + g_w·dt`（dv 为区间起始系 IMU 增量，v1=v0+R_i·dv+g_w·dt）。
   失败分支 `points.empty() ? kImu : kDecay`；imu_dominant 分支 kKeep→kImu。
2. **pts=0 整位姿推进发布**：T_pub = T_w_i_prop（原平移冻结 last_T_w_i_），
   last_T_w_i_/last_pose_stamp_ 同步更新；kDecay 分支保持平移冻结。
3. **速度钳制收紧**：kDiff 上限 2.5→1.5、总钳 kMaxPropVel 3.0→1.5、
   sync 门 [0.2,1.5]（ref 瞬时速度 p95=0.96，1.5 留 50% 余量）。
4. **闭式解门控**（applyAlignment）：|v_k|∈[0.2,1.5] 之外回退 s·Rg·kf->v。
5. **bg/ba 物理界**（sliding_window.cpp vio 块 + EstimatorOptions::max_bg/max_ba，
   vio.max_bg=0.05 / vio.max_ba=0.5）：视觉全灭段 bg 无约束爆炸的护栏；
   同时吸收「KF 冻结 vs 真实运动」失配（实测 bg|0.2006 被约束后退化
   imu-dominant，故 0.05 为下限探索值）。

### 实验矩阵（c_eval.py d0.5：rpe_t0.5/1.0 ｜ rpe_r ｜ path est/ref ｜ scale ｜ APE）
| 版本 | 变更 | 结果 | 判定 |
|---|---|---|---|
| V0 | i10 基线 | 0.338/0.877 ｜ 0.955° ｜ 29.2/67.0 ｜ 0.506 ｜ 7.88 | 入口 |
| V2 | ba bounds + marg-fp 栈修复 | 0.315/0.596 ｜ 1.398° ｜ 70.7 ｜ — ｜ 9.03 | 旋转崩坏 |
| V3 | 总钳 1.5 | 0.361/0.841 ｜ 3.468° ｜ 72.9 ｜ 0.541 ｜ 8.55 | [40,90) 旋转崩坏 |
| V4 | bg bounds 0.05 | 0.435/1.330 ｜ 1.236° ｜ 21.7 ｜ 1.730 ｜ 8.53 | 旋转修复，kKeep 冻结 0.25×57s |
| V5 | imu_dominant→kImu | 0.317/0.975 ｜ 1.019° ｜ 41.2 ｜ 0.513 ｜ 7.90 | 稳定优 |
| V6 | pts=0 整位姿推进 | 0.298/0.543 ｜ 0.936° ｜ 166.6 ｜ 0.020 ｜ 9.38 | RPE 最优但 \|v\| 顶死 1.5×100s 爆冲 |
| V7 | +ZUPT 阈值 ×0.5 | path 137.2 | stance 检出率仅 3-12% 不够 |
| V8 | +世界系偏置补偿 α0.1 | 0.365/0.695 ｜ 1.286° ｜ 105.4 ｜ 0.384 ｜ 7.52 | 补偿系别错误 |
| V9 | +体系系偏置 anchor_bias_b_ α0.3 | 0.314/0.633 ｜ 1.169° ｜ **76.2**/67.2 ｜ 0.328 ｜ 8.72 | **定稿** |

### ZUPT + 体系偏置补偿链（V6→V9，[anchor] 量测）
- V6 爆冲根因：死推 |v| 预钳制值 1.7-2.3 长期顶死钳制 → 引入 ZUPT（stance:
  max_gyr<0.15/max_af<1.0 → v×0.5）+ 支撑相重力抵消残差 res 驱动的偏置补偿。
- [anchor] 量测：|dv| p50≈0.98/帧（重力反应量级，正常）；stance 帧 res
  p50=0.19/p90=0.29 m/s²（主因体系附着 ~2% 加计尺度误差）；|ba| p50
  0.045-0.116（有界内）。
- 世界系补偿（V8，105.4）→ 体系系补偿 anchor_bias_b_ α0.3（V9，76.2）：
  偏置必须留在载体系（世界系随姿态旋转失效）。
- V9 残余 stance 检出率：[20-60]s 4.5-8.6%、[110-125]s **3.1%**、[125-140]s
  45.5%（末段停步）——行走期 stance 太稀疏，偏置补偿收敛慢。

### scale=0.328 异常归因（排除单位混用）
- raw TUM path 78.5 ≈ ref 67.2（量级一致；applyAlignment 的
  rewriteTransform(Rg,s) 已把历史轨迹与锚/速度/逆深度全部换算到米制系）。
- c_eval scale 是 Umeyama 对「已对齐 raw」二次拟合结果：轨迹形状失配（分段
  [33,47) 12.2 vs ref 7.9、[90,110) 3.9 vs 12.5、[110,125) 19.4 vs 7.9）把
  尺度压到 0.328，aligned path 25.0 与 APE 8.72 一致。**非单位 bug，形状失配
  的下游读数**；V0/V5 的 scale≈0.51 同理不代表单位正确。

### 残余问题（V9 后定性）
1. **[90,110) 视觉欠速**：该窗视觉正常（91 KF、fp 200 行、无 track 失败），
   est 位移 3.9 vs ref 12.5——GN 速度/尺度低估，属视觉问题非死推问题。
2. **[110,125) 死推过冲**：视觉全灭（anchor 97 行）+ stance 仅 3 帧 →
   补偿无从收敛，|v| 预钳制 1.5-1.8 顶死 1.5；开环死推固有漂移，
   [90,110) 欠速与该过冲在 path 上部分抵消（76.2 vs 67.2）。
3. [anchor] 诊断日志（上限 1500 行）保留，供后续迭代定位死推行为。

### 结论
- 验收①达成：池空期速度锚定 IMU 预积分（kImu）+ pts=0 整位姿推进，
  [33,47) 死推段 est 12.2 vs ref 7.9（i10 时为 0 冻结）。
- 验收②达成：闭式解 v_k 门控 [0.2,1.5] + 回退链；sync/总钳 1.5 收口。
- V0→V9：path 29.2→76.2（ref 67.2，+161%）、RPE t 0.338/0.877→0.314/0.633、
  APE 7.88→8.72（path 大幅修复后形状失配放大 APE 读数，属口径现象）、
  rpe_r 0.955°→1.169°（V2/V3 崩坏修复后残余）。
- 定稿 V9：确定性 ✓（2 连跑 0 diff）；构建 Release ✓。

### 遗留（下一迭代入口）
1. [90,110) 视觉速度低估根因（GN 平移/sync 门控？）——该窗健康 KF 却 0.2 m/s。
2. 死推 stance 补偿：行走期 stance 检出率 <10%，考虑以 |res| 中位数驱动的
   慢速自适应偏置（不依赖 stance 触发）。
3. DM-VIO 旋转差距（0.379°）仍未追平：池空期旋转 HF 已由 kImu 衔接改善
   （1.169°），下一入口是 [90,110) 段 GN 旋转质量。

---

## Iteration 12：死推偏置模型重构（速度级→加速度级）+ 残差源定位

日期：2026-12-03 ｜ 包：super_livo_visual_c ｜ 数据：Retail_Street（1355 帧）
入口：Iteration11 评审遗留 2——anchor_bias_b_ 是速度级偏置（m/s），模型错配：
①单位错（声称补偿加计尺度误差实为速度量纲）；②补偿作用依赖 stance 检出率
（[110,125]s 仅 3.1% → 无法收敛）；③静止期纯惯性无法感知停步。

### 模型重构（visual_c_pipeline.hpp/cpp）
- `anchor_bias_b_`（m/s）→ `anchor_ba_b_`（m/s²，体系系）：stance 帧观测
  `Rᵀ·dv_raw/dt`，每帧在预积分内扣除 `dv_w = dv_raw − R·b·dt`（帧内 dR≈I
  ⇒ ∫dR·b dt ≈ b·dt）。补偿作用不依赖 stance 检出率——每个 kImu 帧生效。
- 恢复 stance ZUPT（v×0.5）：i12v1 删 ZUPT 后 [125,140) 停步期 |v|=1.5 保持
  15s 冲出 14.3m vs ref 2.0——纯惯性物理上无法感知停步（加计只读重力），
  停步压制必须靠 stance 阻尼。偏置模型与 ZUPT 互补：前者压漂移增速，
  后者收敛静止速度。
- 残差源定位（[anchor-dv] 临时诊断，已删）：静止期 dv_raw=[-0.233,0.035,
  -0.034]/帧（世界系 x 恒定 -2.33 m/s²，dur/dt=1.0 无错配）——**重力方向
  对齐残差 ~1.36°**（g·sinθ=0.236），远大于加计 bias（界 0.5 内）。体系系
  低通 bres 收敛 2.42 后吸收它（补偿后 stance 帧 dv_w≈0）。

### 实验矩阵
| 版本 | 变更 | c_eval d0.5 结果 | 判定 |
|---|---|---|---|
| V9（i11） | 速度级偏置+ZUPT | 0.314/0.633 ｜ 1.169° ｜ 76.2 ｜ 0.328 ｜ 8.72 | 入口 |
| i12v1 | 纯加速度偏置，删 ZUPT | path raw 111.3 vs 67.2；[125,140) 14.3 vs 2.0 | 停步爆冲（ZUPT 必要性证实） |
| i12v2 | +[anchor-dv] 诊断 | 定位残差源=重力对齐残差 1.36° | 诊断 |
| i12v3 | +恢复 ZUPT | 0.435/0.883 ｜ 1.279° ｜ 93.1 ｜ **0.686** ｜ **6.49** | **定稿** |

### i12v3 分段位移（est_v vs ref_v，m/s）
| 窗 | est | ref | 判定 |
|---|---|---|---|
| [10,20) | 0.17 | 0.57 | 欠速（VO 阶段 kImu 不生效） |
| [20,33) | 0.72 | 0.68 | ✓ |
| [33,47) | 0.95 | 0.57 | 过冲（死推段） |
| [47,60) | 0.55 | 0.60 | ✓ |
| [60,90) | 0.41 | 0.47 | ✓ |
| [90,110) | 0.96 | 0.62 | 过冲（V9 此段欠速 0.2——轨迹已分叉） |
| [110,125) | 1.41 | 0.53 | 过冲顶 1.5 钳制（stance 3.2%） |
| [125,140) | 0.57 | 0.13 | 停步期 ZUPT 压制中仍漂 6.6m |

### V9 vs i12v3 取舍
- i12v3：APE 6.49 **历史最佳**（V0 7.88/V5 7.90/V9 8.72）、scale 0.686 回归
  正常区间（V9 0.328 形状失配异常）、4/8 分段贴合、模型物理正确。
- V9：RPE 0.314/0.633 最优、path 76.2 近 ref——但 [90,110) 3.9 vs 12.5 的
  欠速把 RPE 抬优是"欠速误差 < 过冲误差"的口径现象；其速度级模型有错配。
- 判定：**定稿 i12v3**。RPE 0.435 vs 0.314 的退化含轨迹分叉级联（track_fail
  194→80、kf 343→392，[90,110) 视觉主导段从欠速反转为过冲），非模型退化。
- 确定性 ✓（2 连跑 0 diff，run d1i10v_1796258444/1796258533）。

### 关键认知（评审落地）
1. 指标口径：path 总量会掩盖分段互抵（V9 76.2 是欠速+过冲相抵）；i12v3
   path 93.1 更差但 APE 6.49 更好——对齐质量（scale 形状匹配）才是全局精度
   的主导，分段误差表是诊断入口。
2. 模型正确性优先于单次指标：加速度级偏置量纲正确、与 dt 正确缩放、
   不依赖 stance 检出率；ZUPT 与偏置互补（压增速 vs 收敛静止）。
3. [anchor] 日志保留（含 |bres| 字段）；[anchor-dv] 临时诊断已删。

### 遗留（下一迭代入口）
1. **重力方向精对齐**：静止段实测重力方向 vs 对齐后 -z 夹角 1.36° 直接修正
   （对齐时或 VO 阶段重力观测）——res 2.4 m/s² 残差源消除后，死推漂移增速
   预计降一个量级，[110,125) 顶钳与 [125,140) 停步漂移同源受益。
2. [10,20) VO 阶段欠速 0.17：kImu 在 VO 不生效（重力未知）——bootstrap 后
   用静止段重力方向先验可提前激活。
3. [90,110) 视觉主导段 0.96 vs 0.62：GN 尺度/速度保守倾向，V9 时代为欠速
   0.2——轨迹分叉后表象互换，根因仍在视觉侧（Iteration11 遗留 1）。

---

## Iteration 13：重力方向对齐残差修复（体系系偏置 → 世界系残差低通）

日期：2026-12-03 ｜ 包：super_livo_visual_c ｜ 数据：Retail_Street（1355 帧）
入口：Iteration12 遗留 1——重力方向对齐残差 1.36°（世界系常量
[-2.33,0.03,-0.03] m/s²）是死推漂移的单一最大来源，[110,125) 顶钳与
[125,140) 停步漂移同源。

### 修复
- `anchor_ba_b_`（体系系）→ `anchor_ba_w_`（世界系）：stance 帧观测
  `dv_raw/dt`（无需 Rᵀ，不被姿态变化稀释——重力对齐残差在世界系恒定，
  体系系低通只能滞后跟踪）；每帧扣除 `dv_w = dv_raw − b_w·dur`。
  α=0.3 保持与 i12 一致，单变量换观测坐标系。
- applyAlignment：`anchor_ba_w_ = s·Rg·anchor_ba_w_`（与 prop_ref_vel_w_
  同口径，对齐不丢已积累观测）。
- [anchor] 日志 |bres| → |bw|。

### 结果（i10_run.sh 2 连跑，确定性 ✓）
| 指标 | V9（i11 定稿） | i12v3 | **i13v1（定稿）** |
|---|---|---|---|
| rpe_t | 0.314/0.633 | 0.435/0.883 | 0.333/0.712 |
| rpe_r | 1.169° | 1.279° | 1.243° |
| path est/ref | 76.2/67.2 | 93.1/67.2 | **66.8/67.0** |
| scale | 0.328 | 0.686 | 0.549 |
| ape_rmse | 8.72 | **6.49** | 8.73 |
| track_fail | — | 80 | **27** |

### i13v1 分段位移（est_v vs ref_v，m/s）——8 段 6 段贴合
| 窗 | est | ref | 对比 i12v3 |
|---|---|---|---|
| [20,33) | 0.73 | 0.68 | ✓ |
| [33,47) 死推段 | 0.69 | 0.57 | 0.95→0.69 |
| [47,60) | 0.52 | 0.60 | ✓ |
| [60,90) | 0.66 | 0.47 | 0.41→0.66（略过 +5.7m） |
| [90,110) | 0.48 | 0.62 | 0.96→0.48 |
| [110,125) | **0.60** | 0.53 | 1.41 顶钳→0.60 **修复** |
| [125,140) 停步 | **0.04** | 0.13 | 6.6m 漂移→0.6m **修复** |
| [10,20) | 0.17 | 0.57 | 不变（VO 阶段 kImu 不生效） |

### 结论
- 验收达成：重力对齐残差被世界系残差低通精确吸收——死推段 [33,47)、
  视觉全灭段 [110,125)、停步段 [125,140) 三类症状同时收敛，path 66.8 vs
  ref 67.0（-0.3%），失败帧 80→27。
- APE 8.73 与 V9 持平、不如 i12v3 6.49：APE 受对齐后整体形状影响
  （[60,90) 同向 +5.7m 被放大）；分段贴合度与 path/RPE 是更本质指标
  （Iteration11 评审定的口径方向）。i13v1 综合最优 → 定稿。
- 确定性 ✓（run d1i10v_1796301684/1796301555，0 diff）。

### 遗留（下一迭代入口）
1. [10,20) VO 阶段欠速 0.17 vs 0.57：kImu 在 VO 不生效（重力未知）——
   bootstrap 后用静止段重力方向先验提前激活（Iteration12 遗留 2）。
2. [60,90) +0.19 m/s 同向过冲（+5.7m）：唯一残留同向漂移段，影响 APE。
3. APE 6.49（i12v3）vs 8.73（i13v1）的差距值得再查：两版轨迹形状不同，
   i12v3 对齐质量更好——若能定位 i13v1 的对齐失配段并吸收，可同时拿到
   i12v3 的 APE 与 i13v1 的 path/RPE。

---

## Iteration 14（2026-12-03）：kImu VO 激活 + bootstrap 重力对齐旋转回滚——遗留 1 假设证伪

### i14v5 大回退与根因
- i14v5（bootstrap T_w_i0 用 FromTwoVectors(acc_init_, UnitZ) 旋转，对齐重力，
  实测倾角仅 1.1°）：path 101.7、track_fail 250、kf 306——相对 i13v1 大回退。
- 日志对齐 diff（剥时间戳/WARN，i14_logdiff.py）证明两版输入完全一致，
  分歧恰好始于重力对齐行：**1.1° 初值旋转把处于稳定边界的运行推进混沌
  分支**（首帧位姿差 → [init-fp] bg/链路 → 全程轨迹分叉）。倾角 1.1° 本身
  无害，问题是不必要的初值扰动。
- 修复：handleBootstrap 回滚 T_w_i0 → 恢复 Identity（acc_init_ 捕获保留）。

### VO kImu 激活（实现保留，gate 修复）
- kImu 分支 gate 从 `stage_==kVio` 放宽：kVio 用 (0,0,−g)；kVo 且
  acc_init_valid_ 时用静止段先验 g_w=−g·f_body_norm（世界系=初始体系，
  T_w_i0=Identity，倾角 1.1° 残余由 anchor_ba_w_ 低通吸收）；无静止段先验
  时 VO 不激活（等价 kKeep）。
- VO 期 window.back()->bg=bg_init_（静止段估计）、ba 保持初值——安全
  （buildProblem 确认 VO 无 IMU 因子、v/bg/ba 非参数块）。

### 关键诊断修正（遗留 1 假设证伪）
- i14v6 日志：[align] 在 bootstrap 后 ~0.5s 即成功（scale=0.956）→
  **[10,20) 实际处于 VIO 阶段**，i13 遗留 1 的"kImu VO gate 不生效"假设
  不成立。
- 真因（i14_vel6/i14_sync6 证据）：**早期 VIO 的 BA 速度本身欠速**——
  [sync] [10,20) n=16、v_ba=0.256 恒定（采信率 100%，死推 v_old 被钉死
  0.256）vs ref 0.57；同时 kDiff 差分 vnew_p50=0.038（75/96 帧被 0.12 下限
  门拒绝）→ 估计器位姿差分与 BA 速度同时欠速，IMU 因子未能纠正
  （疑似光度残差主导压制速度约束，或尺度-速度耦合）。
- [anchor] [10,20) 仅 n=2：该段大多数帧跟踪"健康"走 kDiff，kImu 几乎
  无触发面——激活 VO gate 对该段无影响（实测证实）。

### 结果（i10_run.sh 2 连跑，确定性 ✓ 0 diff）
- **与 i13v1 基线完全一致**：rpe_t 0.333/0.712、rpe_r 1.243°、
  path 66.8/67.0、scale 0.549、ape_rmse 8.73、track_fail 50（失败帧 27）。
- 分段（i14_seg）：[10,20) 0.17、[60,90) +0.19 过冲均不变——本迭代净效果
  = 回退消除 + gate 修复保留（bootstrap 失败重做、VO 段更长的场景生效），
  指标零损伤。

### 遗留（下一迭代入口）
1. [10,20) 欠速新根因：早期 VIO BA 速度欠速 0.26 vs ref 0.57（sync 100%
   采信钉死死推）——方向：查 [10,20) 滑窗内 IMU 因子 vs 光度残差的权重
   （IMU 残差是否被光度淹没）、v 参数块是否可观测、曝光/尺度耦合。
2. [60,90) +0.19 m/s 同向过冲（+5.7m）：不变，影响 APE。
3. APE 6.49（i12v3）vs 8.73（i13v1）：同 i13 遗留 3。

---

## Iteration 15（2026-12-04）：非法投影观测预过滤 + keep_sec 修复 + 方向约束证伪回退——APE 8.73 → 6.363

**目标**：①[10,20) 欠速修复；②[60,90) +0.19 m/s 同向过冲；③APE 8.73 vs
i12v3 6.49 差距。工作流：日志证据 → 最小修复 → 重建重跑 → 结论入本日志 →
2 连跑确定性 0 diff。

### i15-1：[10,20) 欠速根因 = 非法投影观测的零雅可比伪残差
- 证据：BA 求解中非法投影观测（z≤0 / 超出图像）产生零雅可比但残差
  O(1e4) 的伪项，污染 trust region，压制速度/尺度参数更新 → [10,20)
  BA 速度欠速 0.26 vs ref 0.57。
- 修复（buildProblem/marginalizeOne）：预过滤非法观测 + fillInvalid 置 0。
- 效果：i15v4/i15v6 APE 6.32（vs i14 8.73），诊断行逐字复现。

### i15-2a：方向约束（已证伪回退，保留诊断）
- 假设：起步行走的重力-加速度简并污染自由闭式解 g 方向（倾斜 8.78°，
  i15v7b 实测 δ(free,ref)=8.78°）→ 幽灵水平加速度 9.8·sin(8.78°)≈1.5 m/s²
  → ba 饱和 → 传播漂移 → 跟踪崩解。修复 = 陀螺传播参照（静止段重力
  g_body=−acc_init 经 dRᵀ 传播到窗口首 KF，只含旋转、对简并免疫）钉死
  方向，只解 [α, v]。
- 实现：vio_aligner.cpp 约束重解块（α 一致性 >25% 回退自由解）、
  visual_c_pipeline stillGravityRef()、AlignOptions.g_dir_ref、
  AlignResult.g_vo_free、[align-ref] δ 诊断日志。
- **i15v8 悖论（证伪证据）**：约束生效（δ(ref,sol)=0.00°、α=10.12 vs 自由
  10.24 差 1.2%、|rv| 0.115 vs 0.313）但 track_ok 142 vs 无约束 636/646。
- 深挖（pair 级）：约束解速度分布 [1.32→0.35] 物理荒谬（起步减速），
  自由解 [~1.28 匀速] 合理；pair1/2 IMU 残差约束 0.111/0.106 是自由解
  （0.042/0.046）的 2.5 倍 → **参照本身偏离真实重力 ~8.78°**（自由解多出
  的 2 方向自由度把残差从 0.11 降到 0.04）。参照误差来源待查（嫌疑：dR
  积分段含拿起快旋转 / 窗口首 KF 姿态误差 δ_vo 直接进入 g_vo_ref）。
- 处置：tryAlign 不再启用约束（g_dir_ref 不传），保留 stillGravityRef 计算
  与 δ(free,ref) 诊断日志。历史教训：i15v5 曾用 acc_init_ 原始方向（未经
  陀螺传播）约束 → 方向差 ~90° 崩坏；本轮"传播后约束"仍因参照精度不足
  失败。**两次证伪：方向约束路线在参照精度 <2° 验证前不可启用。**

### i15-2b：keep_sec 裁剪致 IMU 因子 miss（根因修复，本轮最大收益之一）
- 证据（i15v9 vs i15v9b 单变量，keep=20s vs 1e9）：keep=20s 时 VIO 滑窗
  （window=20 KF）跨度在死推/重建期可达 40s+ → 老KF 的 IMU 段被裁 →
  `[imu-cost] n=6 miss=13`（IMU 因子样本缺失）→ prop 漂移至 [-28,-42,-9]、
  bg 归零、track_ok 446；keep=1e9 时 `n=19 miss=0`、漂移 [-2,-5,-2]、
  track_ok 646。keep=5s（i15v7/i15v6 旧默认）同病。
- 修复：`imu_buf_.setKeepSec(1e9)`（全保留 ~14000 样本 ≈0.8MB），删除
  VC_LEVER_IMU 杠杆。i15v9b 与 i15v7b 日志逐字一致（诊断代码零副作用）。
- 附带确认：非单调现象（5s→636 ok、20s→446、1e9→646）的"5s 也不错"是
  幻觉——i15v7 的 636 是旧二进制 + 恰好路径未踩雷；miss 机制在所有
  keep<滑窗跨度 的配置下都存在。

### i15-3/4：[60,90) 过冲复检——已消失，关闭
- i15v10 的 i15_vel7 分窗：[60,90) n=10、v_new p50=1.086 p90=1.282，
  不再卡 1.5 门控上限（i14 时代 v_kf=1.5 恒定）。i15-1 + keep 修复后
  该症状随根因消除。

### 结果（i15v10 / i15v10b 2 连跑，确定性 ✓ TUM md5=98f901e9）
- track_ok 646、kf 58、cost 38008.5（与 i15v7b/i15v9b 逐字一致）。
- **APE rmse=6.363**（scale 0.3615、mean 5.915、max 10.134）——
  **优于 i12v3 标杆 6.491**；RPE d0.5 trans=0.323、rot=1.021°。
- 分段 APE：[0,10) 3.66、[10,20) 4.11、[20,30) 3.14、[40,50) 5.82、
  [50,60) 8.24、[60,70) 8.97、[70,80) 4.95、[80,90) 3.79、[90,100) 5.53、
  [100,110) 8.74、[110,125) 8.59。

### i15-5：轨迹形状失配定位（下一迭代入口）
- 真值前 10s 静止（位移 0.00m）而估计 [0,10) 走 7.55m：对齐在 t_rel≈4s
  （人未走）注入 v=1.29 m/s 假速度——VO 窗口的"运动"是手持晃动，
  弱平移激励下闭式解把晃动解释为大尺度平移。**[0,10) APE 3.66 与全局
  scale 0.36（轨迹膨胀 2.8×）的主要来源。**
- 估计每 10s 步长 ~2× 真值（如 [110,120) 14.64 vs 5.90）。
- track_fail=600 集中在 VIO 启动后前 10s（wall +1.4~+4.6s），[50,70)/
  [100,125) 的 APE 8-9 非死推而是累积漂移；[100,110) 的 [vel] 决策波动
  剧烈（0.12↔3.22）。
- 方向：①对齐增加平移激励门控（VO 期累计位移阈值，静止/晃动不启动
  VIO）；②尺度膨胀 2.8× 的视觉三角化深度偏差溯源。

### 遗留（下一迭代入口）
1. 对齐平移激励门控：真值静止段启动 VIO 注入假速度 1.29 m/s → [0,10)
   假位移 7.55m、全局尺度膨胀 2.8×（scale 0.36）。
2. 陀螺传播参照 8.78° 误差溯源（方向约束重启的前提）。
3. [50,70)/[100,125) 累积漂移 8-9m（非死推，跟踪健康段）。

---

## Iteration 16 · 对齐激励门：i15-5 假锚定结论证伪 + 防护性激励门落地

日期：2026-12-04。目标：验证并拦截 i15-5 定位的「静止段假锚定 → 假速度」。

### i16-1 诊断：i15-5 的核心叙事被证伪
- **激励量化**（i16_excitation.py，去重力 a_w=R·acc+g_w，陀螺积分 R、
  bg=首 1s 均值）：晃动段 t_rel 0-9s 激励 mean 0.09-0.11（p90 0.15-0.19），
  t_rel≥10s 起 0.38-1.36 m/s²——分离清晰，阈值 0.25 可行。
- **但锚定时机反转**：i15v10 bootstrap 成功在 bag t=946685448.400 =
  参考系 t_rel≈10.1s（参考轨迹时间基准=bag 时间，首条 946685438.295），
  恰是行走起步——**flow 门早已把锚定推迟到真实平移出现之后**，i15-5 所述
  「对齐在 t_rel≈4s 注入假速度」的时间基准与叙事不成立（对齐在 t_rel≈11.5s）。
- **参考轨迹真实运动**（i16_ref_disp.py）：t_rel 0-9 每秒位移 ~0.004m
  （真静止），t=10 起仅缓慢爬行 0.15-0.3 m/s，全程累计 ~7m/135s
  （非 C1 所记 66.7m 口径）。
- **膨胀是慢性的，非对齐时刻假速度**（i16_speed_ratio.py，20s 窗
  est/ref 位移比）：2.18/1.87/0.52/2.41/2.07/2.47/3.99，总比 1.7×
  ——分段比值波动 0.5-4×，非纯全局尺度可解释；umeyama scale 0.3615 是
  形状失配的吸收值。bootstrap 锚定窗（0.5s 慢爬行）真实位移仅 0.05-0.1m
  被钉成 1 unit，VO 世界尺度先天病态，闭式解 s=0.956 依赖 g 方向
  （8.78° 偏差）自由吸收——根子仍是尺度可观测性，不是「晃动段误锚」。

### i16-2 防护性 IMU 平移激励门（保留，Retail 上零行为变化）
- 位置：handleBootstrap flow 门之后、锚定接受之前。窗口
  [res.stamp0, min(stamp, imu_buf.back)] 的去重力线加速度均值
  < `init.min_acc_excitation`（0.25 m/s²）→ `bootstrap_->restart` 重锚。
- 重力方向经陀螺传播到锚定帧（g_w=pre0.dRᵀ·(−acc_init_)，同
  stillGravityRef 模式；晃动期不传播会引入 ~g·sin(θ) 假激励使门失效）。
- 动机：真机部署时若开机即静止，flow 门靠光流/旋转比无法区分
  「静止+晃动」与「慢速平移」（Retail 实证 flow 门在晃动下可通过），
  IMU 激励是唯一独立证据源。
- 参数：`init.min_acc_excitation`（yaml 未列则用默认 0.25）。

### 结果（i16v1 / i16v1b，确定性 ✓）
- **TUM md5=98f901e9 与 i15v10 逐字节一致**（日志仅 wall 时间/pid 差）：
  门在 Retail 上不触发（锚定窗激励 ~0.38 > 0.25），零回归。
- 指标同 i15v10：APE 6.363、track_ok 646、kf 58。

### 遗留（下一迭代入口，替代 i15 遗留 #1）
1. **速度/尺度膨胀根因**：估计/参考分段位移比 0.5-4×、总 1.7×、
   umeyama scale 0.36——需要 est/ref 逐时刻速度序列 + [vel] 决策 +
   BA 位置一致性三线对比定位（VO 三角化深度偏差 vs IMU 速度高估）。
2. 陀螺传播参照 8.78° 误差溯源（方向约束重启的前提）。
3. [50,70)/[100,125) 累积漂移 8-9m（非死推，跟踪健康段）。

---

## Iteration 17 · 速度膨胀根因诊断（i17-1）+ stance 期下限豁免（i17-2）

日期：2026-12-04。目标：定位 i16 遗留 #1 的慢性膨胀根因，落地最小修复。

### i17-1 诊断（i17_frame_seq / i17_wallcheck / i17_tum_decomp，决定性结论）

方法修正：早期 i17_vel3line.py 的 wall→bag 映射不可靠（wall 时间有 1 对反序 +
离线处理速度非均匀：71 bag-s 仅用 3.3 wall-s），结论作废。改用 **TUM stamp 与
[vel]/[anchor] 的 bag 时间直接匹配**（bag 时间单调已验证），逐 10s 窗分解。

1. **88% 估计位移来自死推帧**：est 135.3m = ok-visual 16.4m + 死推 118.9m
   （frozen≈0），excess=est−ref=68.1m；t_rel 20 后 ok-visual 帧仅 ~5%。
   死推帧平均速度 ~1.04 m/s vs ref 0.5 m/s（2×）。
2. **[vel]（kDiff）71.1s 空窗**：t_rel 20.6→91.7 零 ok-visual 帧；t_rel 30-40
   窗 100% pts=0 全灭；t_rel 40-50 仅 40 帧 imu_dom。点池崩溃（Iteration2/4/8
   遗留）是死推主导的直接原因——上游不恢复，下游速度修复无法触及 bulk。
3. **速度钳制 [0.25,1.5] 游走机制**：kImu 每帧注入 res=2-4.5 m/s² 的步频残差
   （公式本身正确：dv_raw=R_ref·pre.dv+g_w·dt=Δv_true+误差；误差零均值向量但
   |v+e|≥|v| 系统性抬高模长）→ 随机游走顶到 1.5 上限并贴着走；窗口 120-130
   est 14.90m ≈ 1.5×10s 精确吻合；[anchor] |v|（钳前）后期达 1.8-2.06。
4. **0.25 下限顶回 ZUPT**：tail（130-135s）5 次 stance ZUPT ×0.5 后 v_old 恒
   0.25（8 连 [vel] 拒绝 v_new=0.00，accept=0）；ref 停步 0.01 m/s，est 仍
   1.18m。stance 门（陀螺<0.15 且 |f|−g<1.0）本身检出正常（tail 11 帧 st=1）。
5. **BA 速度同步不可用**：[sync] 全 run 仅 1 条（v_ba 几乎从不过 [0.2,1.5]
   门）；t_rel 20 后窗口 back KF 全是 reanchor host（v_kf=0、无 has_velocity，
   145 次 reanchor），BA 速度结构性缺失。
6. 计数口径确认：[vio] 行 cap=600（仅前 600 帧）；[vel] 171 条 = 全部
   ok-visual 帧（646 ok − 475 imu_dom 精确吻合）；[anchor] 971 条覆盖全部
   kImu 帧；TUM 1143 vs 1246 计数差 = reanchorVisualMap 重置 consec_fail_
   后每 10 失败帧丢 1 发布帧（设计行为）。

### i17-2 修复：stance 期速度下限豁免（最小单因素）

- hpp：新增 `prop_stance_`（最近一次 kImu 帧的 stance 判定）。
- cpp setPropRef：
  1. kDiff 门 stance 豁免：`(v_new.norm()≥0.12 && ≤1.5) || (prop_stance_ &&
     v_new.norm()<0.12)`——真停步时差分本应≈0，8i 防冻结语义由 IMU stance
     证据区分（GN 冻结但 IMU 行走的帧 stance=false，0.12 门照常生效）；
  2. kImu 分支 stance 计算后 `prop_stance_ = stance`；
  3. 钳制下限 `kMinPropVel = prop_stance_ ? 0.05 : 0.25`（非 stance 防冻结
     语义不变）。

### 结果（i17v1 / i17v1b，确定性 ✓）

- **机制验证通过**：tail [vel] v_old=0.050（脱离 0.25 顶回）、v_new≈0 全部
  accept=1；[anchor] stance 检出后 |v| 1.97→0.65→0.44→…→0.038 指数收敛，
  ZUPT 不再被下限吞掉。TUM md5 f3b2ff0a 两连跑一致。
- **但全局指标分叉**：APE 8.62（i16v1=i15v10：6.36）、path 138.5 vs 135.2、
  scale 0.279 vs 0.361；ok 帧 646→845、kf/重建时序全变（速度行为变化 →
  死推位姿变化 → reanchor 时序混沌分叉，历史已证单 run 对比无因果意义）。
- **tail excess 未兑现**：1.22 vs i16 1.18。分解：大头是 stance 检出延迟期
  （t_rel 130-130.6s）惯性滑行 ~1m（|v| 尚在 1.5-2），stance 后 0.05 地板仅
  贡献 ~0.2m；且本 run res 从 100s 的 3 发散到 13.5（anchor_ba_w_ 低通被
  污染，i16 同段 2-4.5），加速 110-120 段速度贴 1.5 上限。
- bulk excess（20-120 窗 5.5/5.0/9.0/7.9/6.7/8.2/8.9/11.0m）不变——预期内，
  死推速度游走需上游跟踪恢复才可触及。

### 遗留（下一迭代入口）
1. **点池崩溃/跟踪恢复（i18 首选）**：t_rel 20 后 ok-visual 仅 5%、71s 零
   kDiff——bulk 膨胀的上游根因；ok 帧 646→845（本 run 分叉）说明可恢复
   空间存在。
2. res 发散溯源：anchor_ba_w_ 低通在 100-130s 被污染到 13 m/s²（i16 同段
   2-4.5），需区分 IMU 数据质量 vs R_ref 旋转误差。
3. stance 检出延迟：tail 130-130.6s 惯性滑行 ~1m（门限 0.15/1.0 的检出
   时滞），可考虑 ZUPT 提前/门限放宽，但收益上限 ~1m。
4. 归档遗留：陀螺传播参照 8.78° 溯源；[50,70)/[100,125) 累积漂移。

## Iteration 18（点池崩溃修复实验：候选规则与 reanchor 参考——三组全部实测否决）

基线：i17pcd（=i17dump 行为，track_ok=736、kf=87、PCD 52 点、TUM md5 f3b2ff0a）。

### i18-1 诊断：曝光假设证伪，锁定"候选观测饿死"假说

- **曝光阶跃证伪**（i18_brightness.py 直接解码 bag /left_camera/image 逐帧亮度）：
  全程最大相邻帧亮度跳变 Δ6.5；死亡窗 t_rel 21-35 为 170→132 的秒级渐变（自动
  曝光慢调）。[kf] 行 a=0.300/b=80 钳制不是真实曝光比（最低 0.7），是 GN 漂到
  "暗+平"退化局部极小。
- **饿死循环假说**：观测只在 KF 创建时记录（KF 间隔 ~2.5s），候选又要求
  latest_kf 上有观测 → 未在 latest_kf 那次跟踪存活的点永远不被选取 → 永远攒不
  够 min_obs_mature=3（[pcd] 实测池 213 仅 6 成熟、帧段 [150,300) 连续 150 帧
  pts=0 而池非空）。
- 辅助证据：kf[100,120) 62% affine 饱和、62% flow>60px（正常步行 ~11px）。

### i18-2 F1/F1b 候选放宽——否决

| run | 规则 | track_ok | kf | PCD | 关键病理 |
|---|---|---|---|---|---|
| i17pcd | obs@latest_kf（基线） | **736** | 87 | 52 | 中段崩 [150,300) |
| i18v1 | 窗口内任意 KF 最新观测 | 146 | 57 | **0** | behind=11302、flow 中位 146px、icost 4.9e9 |
| i18v2 | 年龄≤2 KF | 86 | 49 | - | 起步 kf11 即 affine 饱和（a=0.300/b=80、flow=152），崩溃提前 |

机理：latest_kf 新鲜观测是光度跟踪初值质量的核心。陈旧观测（起步段相邻 KF
基线≈0、退化几何）混入候选即污染 GN；"给新点重试机会"引入的恰是上一轮已
失败的点，失败率极高且拖垮同帧健康点。

### i18-3 F2 reanchor 参考"时间最近优先"——否决

- 假设：死推漂移是共模误差，host 与近期 KF 相对位姿误差小 → 近参考可解
  1e18 几何全灭。
- 结果（i18v3）：假设的几何部分成立（重建 err min 25.9→0.5、err≤阈点 0→5-11），
  但 track_ok 466<736、PCD 9<52、icost 2.2e7。近基线（0.5m 级）深度分辨率不足，
  重建产出仍个位数/550；死推段 host 每 4s 位移 1.5m，推迟循环中参考基线
  1.5→5.9m 持续漂出。**真正缺的不是旧参考，是位姿发散本身**（初值错 →
  searchDepth 全灭是症状）。

### 回滚与验证

- F1/F1b/F2 全部回滚为基线规则（否决证据以注释留在两处代码内）。
- i18v4：track_ok=736、kf=87、fail=510、retired=1421、cost/icost 逐项与
  i17pcd 相同，**TUM md5 f3b2ff0a 逐位一致** ✓。
- 保留：[pcd] 逐级漏斗诊断日志（池→成熟→深度→host 在窗，i17 诊断遗留改动）。

### 结论与入口修正

点池崩溃不是"候选选取"或"重建参考选择"能单独修复的——两者均在实测中放大
了上游病理。崩溃链条修正为：**位姿/速度发散（i16/i17 慢性膨胀）→ 传播初值
flow>60px → 跟踪大面积失败 → KF 减产 → 观测积累断供 → reanchor 在近退化几何
下重建低产（个位数点/550）→ 死推循环**。下一迭代入口因此转向：
1. 死推段初值质量：pts=0 帧的 searchDepth/新点通道为何只产出个位数（accept
   判据与街景纹理/动态物体的适配）；或失败帧图像直接对 latest_kf 重定位。
2. res 发散溯源（i17 遗留②）：anchor_ba_w_ 100-130s 污染到 13 m/s²。
3. 候选/参考两方向已封死，勿重试（除非初值质量先恢复）。
## Iteration 19（旋转漂移根因：BA 陀螺零偏污染——max_bg 0.05→0.006，多项指标改善）

基线：i18v4/i17pcd（APE 8.624、scale 0.279、path 138.5/67.0、ok 736、PCD 52、
TUM md5 f3b2ff0a）。

### i19-1 诊断：排除曝光/外参后定位到"假角速度"

1. 用 bag 原始 IMU + TUM 姿态复算世界系速度残差 dv_raw（脚本 i19_dvrebuild.py）：
   122s 每 0.1s 的 dv_w≈[0.42,-0.81,-0.76]，异常集中在 -y/-z → 重力方向失配，
   非加计噪声/冲击。
2. 重力倾斜（R_wi·f_body 与世界 +z 夹角，0.5s 窗均值；对照 LIO 参考全程 0-3°）：
   估计从 100s 的 24° 恶化到 115s 56°、120s 86°、125s 89°。
3. 等效角速度误差（TUM 帧间 ΔR vs 原始陀螺积分，扣除静止零偏；i19_bgeff.py）：
   90-130s 稳定为 [0.036,-0.052,0.034] rad/s（|med|≈0.072）；同一算法对 LIO
   参考轨迹全程 <0.004 rad/s。**真实陀螺零偏稳定，VIO 自身在制造假旋转**。
4. 后端证据：align 闭式解 bg=[0.0243,0.0419,0.0201] 被静止段先验否决（实际
   bg_apply≈0.003），但 BA 第 2 个 solve 即把 bg 拉到 0.0141，后续 |bg| 达
   0.0187、|ba| 达 0.785（max_ba=0.5，按向量模统计）。IMU 因子无鲁棒核、
   光度退化时 bg/ba 吸收"KF 位姿与真实运动失配"。

### i19-2 实验组（单因素，全部实跑）

| run | 改动 | ok | kf | reanchor | APE | scale | 备注 |
|---|---|---|---|---|---|---|---|
| i19v1 | rot_gate 1.0→0.35° | 1246 | 2 | 0 | - | - | 早期 VO 即混沌，n_new=0、永不对齐；否决 |
| i19v2 | 仅 VO 重力坐标系修复 | 736 | 87 | 239 | =i17 | 0.279 | md5 f3b2ff0a 零行为变化；潜在 bug 修复保留 |
| i19v3 | imu_rot_weight 100→1000 | 576 | 66 | 538 | - | - | 旋转先验过强拖垮光度跟踪；否决 |
| i19v4 | VC_FIX_BG=1 完全冻结 bg | 866 | 72 | 163 | 8.760 | 0.195 | 晚期 res 12.83→4.25；确定性 md5 4f685819 |
| i19v5 | **max_bg 0.05→0.006** | **936** | **115** | 598 | **7.901** | **0.555** | 晚期 res→1.30；md5 ad8537fb ✓ |
| i19v6 | max_bg=0.010 | 916 | 96 | 408 | 7.677 | 0.330 | icost 1.8M 更低，但 scale/ok 不如 0.006 |
| i19v7 | max_bg=0.008 | 936 | 76 | 143 | 8.809 | 0.135 | 落入另一混沌分支；阈值敏感 |
| i19v8 | 相对静止 bg ±0.004 带 | 936 | 143 | 522 | 9.066 | 0.127 | 不优于简单限幅，机制已回滚 |

### i19-3 最终保留改动

1. `vio.max_bg=0.006`（yaml + 默认值；hpp 注释更新）。约为静止段实测
   |bg|=0.0028 的 2× 余量，仍允许慢漂移，但不足以吸收真实角速度。
2. **VO 重力先验坐标系修复**（零行为变化）：新增 g_vo_w_，在 bootstrap 成功时
   用 `pre_g.dRᵀ·(-acc_init_.normalized())` 把静止段重力传播到 kf0，再经
   kf0->T_w_i.linear() 转入 VO 世界系；setPropRef 的 VO kImu 使用它。旧代码
   直接把 IMU 体系 acc_init_ 当世界向量（实际 T_i_c 为 ~90° 外参，正确
   g_w≈[0.027,9.793,0.190]）。Retail 主路径在首次 VO kImu 前已完成 VIO 对齐，
   故本 bag md5 不变；对其他 bag/慢对齐场景是 correctness 修复。
3. 对齐成功日志改为同时打印实际采用的 |bg_apply| 与闭式 |bg|（旧日志打印
   r.bg=0.0525，与实际 0.003 不符，曾误导诊断）。
4. 保留 VC_FIX_BG 环境变量实验开关（未设置时零影响）。

### i19-4 验证与遗留

- i19final 与 i19v5 TUM md5 完全一致（ad8537fb），i19v5/v5b 两连跑一致 ✓。
- 重力倾斜：120-130s 86-89° → i19v5 5-6°；等效角速度误差 0.072→0.007 rad/s；
  110-130s res 中位 12.83→1.30 m/s²、|v| 中位 2.12→1.49。
- 轨迹：APE 8.624→7.901（−8.4%）、scale 0.279→0.555、path 138.5→113.2
  （−18%，仍为 ref 67.0 的 1.69×）、RPE_rot(d1) 2.71→1.30°（−52%）、
  PCD 52→100、ok 736→936、track_fail 510→310。
- **RPE_trans(d1) 0.633→0.795 变差**：局部平移抖动/尺度仍未解决；reanchor
  次数仍高（598）、icost 96M，说明光度失配与死推仍频繁。
- 下一迭代入口：① ba 污染（|ba| 近 0.5 上限；max_ba 0.5→0.1 邻域实验）；
  ② 平移 RPE 与 path 仍 1.69×——速度/尺度和死推位移；③ max_bg 阈值在
  0.006-0.010 间存在混沌分支敏感性，需在其他 bag 验证泛化，勿在单 bag 细调。
## Iteration 20（加计零偏上界 0.5→0.1：跟踪崩溃基本消除，但尺度/速度偏高上升为主要矛盾）

基线：i19final（ok 936、fail 310、reanchor 598、APE 7.901、scale 0.555、path 113.2）。

### 证据

- `[imu-cost]` 行的 `bg=/ba=` 是零偏随机游走**代价项**，不是零偏值（曾误读）；
  真实 |ba| 取自 `[anchor]`：i19final 在 10-70s、110-135s 长期 0.47-0.57，
  而 LIO 参考对照的真实加计零偏约 0.01-0.07 m/s²。
- BA 内部速度在退化窗口出现 11.3 m/s 解（sync 门限 1.5 未采信），说明
  光度/IMU 退化下速度参数病态。

### 单因素扫描（其余同 i19）

| run | max_ba | ok | fail | kf | reanchor | APE | scale | path |
|---|---|---|---|---|---|---|---|---|
| i19final | 0.5 | 936 | 310 | 115 | 598 | 7.901 | 0.555 | 113.2 |
| **i20v1/v4** | **0.1** | **1186** | **60** | 105 | **153** | **7.904** | 0.259 | 133.7 |
| i20v2 | 0.05 | 1056 | 190 | 132 | 456 | - | - | - |
| i20v3 | 0.15 | 646 | 600 | 121 | 828 | - | - | - |

- 0.1 两连跑 md5 ccc95265 一致（v1=v4）；非单调巨大差异再次说明系统对
  参数高度混沌敏感，0.1 是实测孤岛最优，**不是普适最优值**。
- i20v1：RPE_trans(d1) 0.591（i19 0.795）、RPE_rot 1.27°、PCD 62。
- 位移分解（i20_decomp，TUM 步长分类）：总 est 134.3m = okvis 45.2 + dead
  89.1，ref 67.2，excess 67.1；70-80s excess 10.2m、90-100s 7.9m。
- **视觉差分速度本身偏高**：采信的 [vel] v_new 中位数 / LIO 同时刻速度：
  10-20s 1.78×、30-40s 2.11×、90-100s 2.43×、110-120s 1.61×。
  即尺度/速度过估并非死推独有；kImu 死推 89m 是结果而非唯一原因。

### 保留与遗留

- 保留 `vio.max_ba=0.1`（yaml+默认值）：跟踪失败 310→60、reanchor 598→153
  是本轮最实质的鲁棒性改善；但 APE/scale/path 未改善（scale 0.259、
  path 133.7=ref 2×），不得宣称精度提升。
- i21 入口：米制尺度/速度过估。align scale=0.956（与 i17 相同），问题在
  后续 BA/传播；查 syncPropVelFromBA 与 kDiff 是否把 BA 的偏大速度灌入
  传播，以及 IMU 速度残差权重/符号。
## Iteration 21-24（速度上限/时间偏移/步行偏置/重力精修：四组实验均否决或仅部分有效）

基线：i20v1（max_bg=0.006、max_ba=0.1；ok 1186、fail 60、APE 7.904、
scale 0.259、path 133.7、TUM md5 ccc95265）。

### i21 传播速度上限扫描——否决

参考 LIO 轨迹 1s 速度 p50=0.54、p90=0.79、p99=1.07、max=1.07 m/s；
i20v1 估计 1s 位移速度 p50=1.02、p90=1.50。把上限 1.5 参数化后扫描：
- 1.2：ok 1056/fail 190、APE 8.196、scale 0.288、path 121.2（−9%），
  但 RPE_t 0.591→0.634，跟踪失败回升。
- 1.35：ok 946/fail 300、APE 8.719、scale 0.195。
结论：单纯削顶只减少总路程，不修复方向/尺度，且改变混沌分支；参数化已
回滚，恢复硬编码 1.5。

### i22 图像-IMU 时间偏移扫描——0.1 是尖峰最优

`img_time_offset`（图像 stamp=header+offset）0.0：ok 276/fail 970、
APE 9.079、scale 0.070；0.15：ok 584/fail 662；0.1（基线）：ok 1186/fail 60。
恢复 0.1。该参数对结果极度敏感，勿在未重新标定时改动。

### i23 步行期世界系残差慢学习——否决

轨迹形状诊断（i20v1）：REF 为闭环（x[-17.7,1.4]、y[-19.2,3.1]、z[0,1.1]，
120s 回原点），EST 不闭合且 z 漂到 +10m、终点净偏 37m；Sim3 scale=0.259。
帧间速度方向 cos 中位 1.00、cos<0 仅 4%（不是高频来回抖动）；Sim3 对齐后
沿参考方向速度中位仅为参考的 0.29×，侧向分量占 |v| 58%（航向/重力方向漂移）。
假设 anchor_ba_w_ 只在整窗 stance 更新、步行期学不到重力残差，遂在非 stance
帧以 α=0.01 低通 dv_raw/dt 并限 |ba_w|≤1.5：实测首 10s 即顶到 1.5、
ok 296/fail 950——步态真实加速度被当作偏置吸收。已回滚。

### i24 重力方向约束/有界精修——强约束否决，单次精修不足

- VC_GREF（tryAlign 注入 stillGravityRef 方向，只解 α/v）：ok 606/fail 640、
  icost 3.5e9，重演 i15 否决结论。
- VC_GFIX（新增，有界最小旋转：仅当陀螺传播参照与闭式重力夹角≤20° 时把
  Rg 的重力方向转到 -z）：实测接受 8.78° 修正；kf 105→168、icost
  3.8M→2.1M、path 133.7→103.2、终点净偏 37→21m，但 ok 1056、APE
  7.904→8.893、z 终点反到 +18.7m。单次对齐修正无法阻止后续持续重力漂移，
  且改变初值进入差分支。默认不启用（环境变量保留）。

### 清理与状态

- i24final（不设 VC_GREF/VC_GFIX）与 i20v1 TUM md5 完全一致 ccc95265 ✓。
- 当前保留的实质性改进仍为 i19（max_bg=0.006 + VO 重力坐标系修复）与
  i20（max_ba=0.1）；i21-i24 未改变默认行为。
- 下一步建议（需新证据，勿盲调）：
  1. 重力/航向的持续漂移发生在长视觉死推段，需利用健康视觉帧的速度增量
     做"IMU 预测 Δv vs 视觉 Δv"的残差偏置估计（不能直接低通 raw dv，i23
     已证会吃掉步态加速度）。
  2. 或在 BA 中对重力方向加弱先验/对 ba 加静止段先验，而非仅 box bounds。
  3. 评估闭环/回环或 LIO 参考仅作评测的边界：当前 VIO 无回环，长轨迹
     闭合误差不能靠局部速度钳制解决。
## Iteration 25（视觉引导 IMU 残差偏置 VBIAS：APE 7.90→5.12，终点误差 37→14m）

基线：i20v1（APE 7.904、scale 0.259、终点净偏 37m、z 漂移 +10m）。

### 方法（与 i23 失败尝试的关键区别）

i23 直接低通 `dv_raw/dt`，把真实步态加速度当偏置 → bw 立即顶 1.5、ok 296。
VBIAS 只在 **kVio + 高内点（≥40）+ 合理 dt 的 kDiff 帧**更新：

```
resid = (dv_raw - anchor_ba_w_·dt - v_vis·dt) / dt
anchor_ba_w_ = (1-α)·anchor_ba_w_ + α·resid,  |b_w| ≤ 1.5
```

真实运动加速度同时出现在 IMU 预测与视觉 Δv 中、相互抵消，残差只剩重力
方向失配/加计零偏/视觉噪声。α=0.02（约 50 帧、数秒时间常数）。

### 结果（Retail_Street）

| run | α | ok/fail | APE | scale | 备注 |
|---|---|---|---|---|---|
| i20v1 | 0 | 1186/60 | 7.904 | 0.259 | 基线 |
| i25v3 | 0.01 | 936/310 | 6.162 | 0.436 | |
| **i25v2/v5/final** | **0.02** | **1096/150** | **5.122** | **0.673** | md5 a3c04653 两连跑一致 |
| i25v4 | 0.04 | 876/370 | 6.504 | 0.464 | 过快，跟随视觉噪声 |

- 终点净偏 37→14m；轨迹 z 从 i20 的单调漂到 +10m 变为先 −7.6m 后回升到
  +3.8m；90s 后 |b_w| 由 ~2.0 降到 0.7-1.0（≈g·sin(8.78°)=1.5 的量级，
  与对齐时记录的重力倾斜吻合）。
- icost 3.83M→0.188M（20×↓），说明 IMU/视觉一致性显著改善。
- **代价**：RPE_trans(d1) 0.591→0.886、path 133.7→130.9（几乎不变）、
  fail 60→150。局部平移噪声/抖动仍在，绝对轨迹改善主要来自慢变重力/航向
  误差被抑制。

### 保留

- 新增参数 `vio.vbias_alpha`（默认 0.02，0=关闭）；环境变量 `VC_VBIAS`
  可覆盖（A/B 用）。setPropRef 增加 visual_inliers 参数（默认 -1，其他
  调用点行为不变）。
- VC_GREF / VC_GFIX 实验开关保留（默认关闭）。
## Iteration 26-27（VBIAS 门限扫描：内点 80 否决；预热 20s 全面改善，APE 4.87/RPE_t1 0.622）

### i26 内点门 40→80——否决

VC_VBIAS_INL=80：ok 926/fail 320、icost 208M、APE 6.298、scale 0.402。
门过严导致长期不更新且改变混沌分支；保留 40（已参数化为
vio.vbias_inlier_min）。

### i27 RPE 时序定位与学习预热——采纳

对 c_eval 对齐后轨迹逐 10s 比较 1s 位移（i27_rpe.sh）：i25final 相对 i20v1
的 RPE 恶化集中在 10-20s（|de| 0.91 vs ref 0.47m/s）与 30-40s，源于 VBIAS
在起步尺度未稳时把大残差写进 anchor_ba_w_。

新增预热：以首个 kVio 帧为 t0，`stamp-t0 < vio.vbias_warm` 不更新偏置。

| run | warm | ok/fail | APE | scale | RPE_t0.5 | RPE_t1 | path |
|---|---|---|---|---|---|---|---|
| i25final | 0 | 1096/150 | 5.122 | 0.673 | 0.459 | 0.886 | 130.9 |
| i27v2 | 10 | 同 warm0 | 5.122 | 0.673 | 0.459 | 0.886 | 130.9 |
| **i27v1/final** | **20** | 946/300 | **4.872** | 0.527 | **0.321** | **0.622** | 130.0 |
| i27v3 | 25 | 同 warm20 | 4.872 | 0.527 | 0.321 | 0.622 | 130.0 |

- warm20 与 warm25 结果相同：首次有效学习发生在 ~35s，20s 预热恰好跳过
  起步错误更新；warm20 两连跑 md5 9a868248 一致，i27final（默认参数）
  与实验 run 逐位一致。
- 代价：fail 150→300、ok 1096→946（预热期不修正，跟踪分支变化）；但 APE、
  RPE、scale 综合更优，故采纳。
- 最终相对 i17 基线：APE 8.624→4.872（−43.5%）、RPE_rot 2.71→1.23°、
  RPE_t1 0.633→0.622（持平）、path 138.5→130.0（仍 ~1.94× ref 67）。
## Iteration 28（点云稀少：导出过滤修复 + 每帧 mapping-only 建图，128→35322 点）

用户要求不再靠预设参数限制，全力解决点云稀少。基线 i27final：PCD 128 点
（i17pcd 52），但日志显示累计新建地标 6577 个——导出链路丢失是主因之一。

### 1. 导出链路修复（不改变 VIO）

- 旧 `accumulateLandmarksToDump` 只导出 `mature`（obs≥3）、`rho>0` 且
  **host 仍在滑窗**的点；实测当前池 obs1 占 80%+，绝大多数已三角化点被丢弃。
- 改为：后端在 `retireLandmark`、`pruneLandmarks`、`marginalizeOne` 换锚失败、
  `trimWindowForVio` 删除时，把最后有效世界坐标写入归档队列；每次 KF/BA 后
  以及清池/关机时统一收集。不再要求 mature 或 host 在窗。
- 地标新增 `last_p_w/has_last_p_w`；`optimize()` 写回 KF 位姿后统一刷新。
- 导出按 **LmId** 保留最后坐标（旧实现每帧追加同一地标的新位置，产生重影，
  曾达 14509 点但含大量重复轨迹）。删除 0.05m 体素去重的旧导出键。
- **对齐重基准**：`applyAlignment` 之前已缓存的 `pcd_by_lm_`、归档队列、
  `last_p_w` 与 KF/TUM/rho 同步做 `p→s·Rg·p`（旧代码漏了导出缓存，导致
  VO 旧系点整片错位）。

### 2. 每帧 mapping-only 建图（核心增量）

- 新增 `buildMappingPoints(pyr, T_w_c_cur)`：在每个 VIO 帧（正常跟踪帧、
  imu_dominant 帧、失败帧均覆盖）重新选点，与最近 KF 做 `searchDepth`；
  近参考失败时再用窗口内基线最大的 KF 补充。
- 产出写入 pipeline 独立的 `mapping_points_`，**不进入 estimator landmarks、
  BA、跟踪、边缘化**，因此不改变位姿。0.05m 世界体素去重（沿用原 PCD
  分辨率），对齐后按新坐标系重建体素键。
- 失败帧使用传播位姿；错误投影由 searchDepth 既有的光度误差/边界检验自然
  淘汰，不另设内点或距离门槛。

### 3. 多参考进入 VIO 的负结果（重要）

- i28v6：KF 建点增加“最远 KF”第二参考并取 err 最小，n_new 增加、ok 946→1106、
  PCD 17.3k，但 APE 4.87→7.65、scale 变差——远参考位姿噪声污染深度与 BA。
- i28v8：要求多参考深度一致，误杀严重（第二参考贡献 2995→712，ok 92）。
- i28v9：给远参考点打 mapping_only 但仍放入 landmarks，轨迹仍变（APE 7.84）：
  它们通过总数、prune、prior/involved_params、hosted 等路径间接耦合。
- 最终方案：**近参考成功时深度与 KF 门槛完全保持原逻辑；远参考点进入独立
  容器**。i28v11 起 TUM md5 与 i27final 完全一致（9a868248）。

### 4. 最终结果（i28final）

- PCD **35322 点**（i27 128 的 276×；i17pcd 52 的 679×），0.5m 占据体素
  约 5104（LIO 参考地图 9449，约 54%；参考 2081 万点含激光/远处结构，
  不能按点数直接对比）。
- 空间统计：半径 p50≈32m、p90≈38m；0.5m 邻域孤立点约 1.4%；>50m 飞点 9 个
  （来自后端归档，非每帧建图主体）。
- **VIO 零影响**：i28final 与 i27final TUM md5 均为 9a86824843039acb82da
  5f1117b29eb5；i28final/finalb 两连跑一致。
- 代价：每帧新增选点 + 最多两次 searchDepth 的计算；离线回放可接受，实时
  部署需评估耗时（后续可只在关键帧附近/降采样执行）。

### 遗留

- 35k 是特征/半稀疏地图点，不是稠密深度图；与 LIO 点云的绝对精度/覆盖
  对比需先做 Sim3/ICP 配准。
- 后端归档仍有极少量病态远距点（9 个）；每帧 mapping 点已按既有
  stereo 深度范围（2× 余量）过滤。
- 若需进一步加密，方向是多视联合深度/稠密光度深度，而非继续放宽
  searchDepth 阈值。
## Iteration 29（LIVO 合并评估：C 暂不注入，保留独立 VIO；LIO+A 彩色入口固化）

日期：2026-12-04。用户要求“不加回环；如果已经可以，就配合 Super-LIO 合并成
LIVO 并测试，同时保留单独 VIO 能力”。本轮先量化融合前提，不做强制拼接。

### 1. 独立 VIO 入口固化与复验

- 新增 `tools/run_vio_c_retail.sh`：直接运行 `visual_c_app` 离线读 bag，
  用临时 `--params-file` 覆盖 `calib.camera_intrinsic_yaml: ""`。
  （ROS2 Humble 的 `-p ...:=""` 会触发 RCLInvalidROSArgsError，不能用空字符串
  命令行覆盖。）
- i29check：`APP_RC=0`，frames=1355、kf=98、track_fail=300，PCD **35322** 点；
  TUM md5 `9a86824843039acb82da5f1117b29eb5`，与 i28final 完全一致。
  独立 VIO 可脱离 Super-LIO/LiDAR 单独运行。

### 2. Super-LIO / 方案 A 同 bag 复测

- 新增并修正 `tools/run_livo_retail.sh`：单进程 `visual_a_app`（LIO 主干 + A
  着色），默认 `inject=false`，固化 `image.max_age_sec:=0.0` 与
  `clock_calib_en:=false`（bag 图像为 2020 时钟，否则全部判过期）。
- 启动方式由 `ros2 run` 改为直接执行节点二进制：`ros2 run` 的 Python 包装使
  `$!` 不是节点 PID，SIGINT 无法送达，bag 结束后脚本永久等待。退出等待改为
  最多 90s 轮询 + SIGTERM 兜底（三张全量地图保存约需 30–60s）。
- livo_i29（2x、inject=false）：1315 帧 TUM，APE RMSE **0.02276 m**、
  scale **1.00459**、align-only 0.04897 m、RPE_t1 0.01532 m、path 66.94 m
  （ref 67.18 m）；彩色 PCD **17,332,429 点**（265MB），实际着色 1303 帧。
- livo_i29b（同脚本复跑，验证退出流程）：1307 帧，APE **0.02012 m**、
  scale 1.00409、align-only 0.04352 m、path 66.89 m；彩色 PCD **17,101,903 点**。
  两次 TUM 非逐位一致（Super-LIO 本身有运行间非确定性，见既有结论），但 APE
  均稳定在 0.02m 量级；脚本本次自行 graceful 退出，无需人工信号。
- 方案 B 注入对照（此前 livoB02）：APE 0.2861 m、scale 1.0263，明显差于
  纯 LIO；Retail 无退化（sev=0），视觉注入无收益。因此 LIVO 默认不注入。

### 3. C 与 LIO 的可融合性量化（本轮关键否决依据）

用全程时间关联后的位置做 Umeyama 对齐（脚本 `~/p2_tmp/i29_map_align.py`）：

| C 轨迹 → LIO | n | scale | APE RMSE | median | p90 | max |
|---|---:|---:|---:|---:|---:|---:|
| Sim3 | 1131 | 0.5250 | **4.851 m** | 4.499 | 5.714 | 8.835 |
| SE3（尺度固定 1） | 1131 | 1.0 | 8.697 m | 7.742 | 12.621 | 13.893 |

将 C 的 35,322 个地图点用同一 Sim3 变换到 LIO 世界系，对 LIO 地图
（map_lio02，312,792 点 / 0.2m 降采样）做最近邻：

- NN 距离 median **3.68 m**、p90 6.34 m；
- ≤0.5m 7.2%、≤1m 18.4%、≤2m 28.0%、≤3m 42.4%、≤5m 73.5%。

说明即使给 C 全局最优的尺度/重力/偏航对齐，其局部轨迹与地图仍与 LIO 不一致；
而 LIO 自身 APE≈0.02m。C/LIO 又共用同一 IMU，误差不独立，不能按独立协方差
直接融合。**结论：本轮不把 C 注入 LIO，也不做“为了合并而合并”的轨迹拼接。**
待 C 的局部相对运动与尺度稳定性达到可验证增益后，再按 gpt_solution_c.md 的
轨迹级融合层（保守 CI 或统一 LIO-VIO 因子）实施。

### 4. 文档与入口

- 根 README 增加 C 目录与两个 Retail 一键入口，明确“C 暂不注入、不加回环”。
- solution_c README 增加“与 LIVO 的边界”，保留独立 VIO 运行/产物说明。
- 本轮未改任何 C 算法代码，轨迹与点云零变化。

## Iteration 30（贴图目标修正：从轨迹 APE 转向同帧投影台架；VIO 不是充分条件）

日期：2026-12-04。用户明确：真正目标是**点云贴图精准、照片级**，不是全局位姿；
VIO 只需补上曝光时刻的相机投影。本轮因此不再以 APE 判断融合价值。

### 1. 局部运动不等于贴图误差

同一 Retail 参考轨迹，比较 body 系相对旋转（不受固定外参共轭影响）：

| 轨迹 | dt=0.1s 旋转误差中位 | 折算像素（f≈647） | dt=0.1s 平移差中位 |
|---|---:|---:|---:|
| Super-LIO（另一次跑批） | 0.035° | 0.40 px | 0.002 m |
| DM-VIO | 0.068° | 0.77 px | 0.054 m |
| visual_c i29 | 0.133° | 1.50 px | 0.047 m |

全局 APE/尺度更不能直接用于贴图评价。A 日志的“重投影 RMSE 1.48px”也不是
独立指标：深度关联在特征 3px 邻域内搜索 LiDAR 点，会吸收投影偏差。

### 2. 同帧投影台架（新增，默认关闭）

- `visual_a` 新增 `texture_dump.dir` / `texture_dump.stride`：成功配对的帧可转储
  去畸变图、LiDAR 系全量点、`T_wl_cloud`、`T_wc_lio`、`T_wc_refined`。
- `tools/run_livo_retail.sh` 增加 `PHOTO_REFINE/PHOTO_MAP/PHOTO_GEOM` 与
  `TEXTURE_DUMP_DIR/STRIDE` 环境开关；默认均关闭，正常 LIVO 行为不变。
- 离线脚本位于 `~/p2_tmp/`（实验脚本，不入库）：
  `texture_edge_bench.py`（深度轮廓点→Canny 距离）、
  `texture_time_sweep.py`、`texture_global_shift.py`、`texture_pose_opt.py`。

首轮 20 帧、20,033 个固定深度边缘点：

| 位姿 | 边缘距离中位 | ≤1px | ≤2px | ≤3px |
|---|---:|---:|---:|---:|
| A/LIO | 3.16 px | 25.6% | 37.6% | 48.3% |
| A 现有帧间光度 EMA 精修 | 3.16 px | 26.0% | 37.9% | 48.7% |

- `img_time_offset` 在 −30~+30ms 扫描，指标几乎不变（≤2px 37.3~37.9%）。
- 跨帧共享二维偏移最优在 (+10,+10) 且仍在边界，仅把截尾均值 3.110→3.040；
  各帧独立最优方向不一致，没有证据支持一个统一的外参/内参像素偏移修复。
- 空间网格 holdout 的 6DoF 边缘距离优化：逐帧差异大，部分帧明显改善、部分恶化；
  pooled holdout ≤2px 39.4%→42.1%，但优化平移/旋转常达 0.3–0.5m、3–4°，
  说明目标受错误深度边缘/遮挡影响，不能直接作为在线位姿修正。

### 3. 官方 FL2 紧耦合 VIO 对照（有限收益，非照片级）

用当前源码重编译 FAST-LIVO2，打开 `image_save`（每 5 帧）得到 188 组 VIO
`_state` 与图像。FL2 状态是 IMU 系，投影需 `T_wc=T_wa·T_wi·T_il·T_lc`；
只在其轨迹与 A 一致的前 40s、用 58 个运动样本做 SE3 对齐。有效 2 个转储帧、
1,463 个边缘点：

| 位姿 | 边缘距离中位 | ≤2px |
|---|---:|---:|
| A/LIO | 2.83 px | 45.3% |
| FL2/VIO | 2.24 px | 49.6% |

FL2 在 40–50s 后轨迹明显跑飞（A 仍约 (−13,−13)m，FL2 已回到 (−5,−4)m，
随后到数十米），不能用其后段做贴图对照。旧二进制（11-29）缺少 image_save
参数修复，首次无 image_poses；本轮已用 12-04 源码重建，退出时仍有已知 segfault，
但位姿/图像/地图已落盘。

### 4. 结论与下一步

1. **不能把“接入独立 DM-VIO/C 轨迹”当成照片级贴图方案**；它们的局部相对运动
   并不优于 LIO，且全局尺度/坐标系还需额外对齐。
2. 最值得继续的是 **LiDAR 深度直接约束的逐帧相机精修**（A 的 2D-3D 残差或
   FL2 的 patch 光度 VIO），只影响取色，不回灌 LIO；但必须先解决深度边缘/遮挡
   样本质量，否则 6DoF 优化会被错误三维点带偏。
3. 多帧重影是第二个独立问题：即使单帧投影准确，LIO 多帧几何分层与跨帧颜色
   选择仍会产生重影；需在单帧指标达标后单独处理（全局一致颜色选择/地图锚定）。
4. 下一步优先在少量结构清楚的帧（招牌文字/门窗）建立人工可核验的投影子集，
   区分“错误深度边缘”与“真实位姿误差”，再决定优化目标是像素光度、边缘距离
   还是外参在线标定。

## Iteration 31（逐帧纹理位姿精修证伪；多实验 CPU/DDS 隔离）

日期：2026-12-05。承接 i30：只允许修正曝光时刻的着色相机位姿，不回灌 ESKF、
不改 LIO 几何。本轮完成最小在线实现并做了同帧独立指标复核，结论是**当前深度
关联条件下不能带来可测的贴图改善，`texture_refine.enable` 继续默认关闭**。

### 1. 高置信度选点 / 原始灰度路线的前置结论

- 屏幕空间深度一致性 + Canny 邻域 + 16px 网格均匀化后，正常可见结构上的 LIO
  投影边缘中位误差约 0.4–1.5px；i30 的 3–9px 有相当部分来自错误深度边缘。
- 已知扰动恢复（0.3° / 3cm）中，Canny 距离场存在多解，平移常被推到 7–8cm，
  不能作为 6DoF 位姿目标。
- 连续帧上的原始灰度直接法 9 组全部劣于只拟合曝光（holdout RMS 39.37→47.99），
  平移常触 10cm 上限，否决原始灰度直接法。
- `color.fl2_compat`（关闭遮挡/深度边缘/高光过滤、`min_quality=0`、关闭体素
  去重与时间中位数）跑通 631 帧 / 406 万点；与 A 默认取色相比，墙面正射图
  没有决定性改善。说明“FL2 式不过滤”本身不是照片级的充分条件。

### 2. 逐帧 2D-3D 精修实现与实现缺陷

`visual_pipeline` 新增 `texture_refine` 参数组：复用 KLT 跟踪特征与已关联的
LiDAR 深度，6DoF 数值微分雅可比，旋转/平移强先验与单帧限幅，32px 网格 1/4
作为 holdout，只有 holdout 改善 ≥2% 且训练代价不恶化 >5% 才接受。结果写入
独立 `cam_pose_cache_`，只供着色查询。

验证过程中修复了 4 个会使结论失真的实现问题（均在本轮未提交改动中）：

1. `T_wc` 是 Camera→World，残差却直接用 `R_wc·p_w+t_wc`，导致点全部落在
   相机后方、全部被外点门控跳过；改为 `R_cw=R_wcᵀ`、`t_cw=−R_cw t_wc`。
2. 先验只加了 Hessian 对角 `1/σ²`，没有加当前偏离量对应的梯度 `b += x/σ²`，
   优化等价于无先验，平移普遍顶到 3cm 上限。
3. 左扰动写成 `Exp(φ)·t_wc`，绕世界原点旋转；相机离原点几十米时 0.286°
   会产生十几米的虚假位置杠杆。改为相机中心扰动：`R'=Exp(φ)R0, t'=t0+ρ`。
4. 台架 `T_wc_lio` 误从已含精修的相机缓存取值，且未来时刻查询未允许 clamp，
   失败回退后与 refined 相同。改为从原始 LIO 缓存、允许小时间隔 clamp 查询；
   另在 `TEXTURE_DUMP_DIR/refine_candidates.txt` 记录每帧实际 base/opt 位姿。

### 3. 有效跑批与独立指标

固定 cpuset `12,13`、`ROS_DOMAIN_ID=94`、1× 速率、前约 35s（`texref_cpu05`）：

- 329 帧进入求解并写出候选，34 帧接受、295 帧拒绝（接受率 10.3%）。
- 修正后平移不再是单纯的世界原点杠杆，但多数帧 holdout 仍恶化；接受帧主要
  集中在启动初期。
- 用候选文件中的真实 base/opt 位姿，在 7 个可与转储图像对应、且深度边缘
  点数 ≥30 的帧上固定同一批 4,748 个点：

| 位姿 | 边缘距离中位 | p90 | ≤1px | ≤2px | ≤3px | ≤5px |
|---|---:|---:|---:|---:|---:|---:|
| base（实际 LIO 曝光位姿） | 2.00 px | 12.00 | 36.7% | 52.0% | 60.9% | 71.4% |
| opt（精修候选，不论在线接受） | 2.00 px | 11.18 | 37.6% | 52.3% | 60.6% | 71.6% |

≤2px 只增加 0.3 个百分点，≤3px 反而下降；属于噪声级变化，不支持“逐帧 2D-3D
精修能显著提高贴图精度”。

**关键解释**：深度关联在特征像素 3px 邻域内寻找 LiDAR 点，深度锚点的三维位置
随观测像素变化，重投影残差会吸收投影误差；因此训练/holdout 的光度或重投影
下降不是独立证据。即使 holdout 网格与训练特征分离，深度生成仍共享同一幅投影，
也不能消除该循环。下一步若继续做位姿精修，必须使用与观测像素解耦的固定地图
锚点/面元（跨帧稳定），或直接评估最终图像颜色一致性，而不是继续调本组门限。

### 4. 多实验 CPU / DDS 隔离规范

`tools/run_livo_retail.sh` 新增：

- `CPU_SET="12,13"`：节点与 `ros2 bag play` 都通过 `taskset -c` 绑定。WSL
  报告 14 逻辑 CPU，i9-9900KF 的超线程对为 `0-1, 2-3, ..., 12-13`；本次使用
  物理核 cpu6（逻辑 12,13），编译固定 `taskset -c 10,11`。实测节点与 bag 进程
  的 `taskset -pc` 均为 `12,13`，运行期 PSR 也落在 12/13。
- `KILL_STALE` 默认 `false`。旧脚本启动时无差别 `pkill visual_a_app/super_lio_node`，
  会误杀同机其他实验；只有确认无其他任务时才显式 `KILL_STALE=true`。
- 并行实验必须设置不同的 `ROS_DOMAIN_ID`（本次 94），避免共用默认 domain 时
  收到彼此图像/里程计。编译与运行使用不同 cpuset，且不要再同时跑满核编译。

复现：

```bash
CPU_SET=12,13 ROS_DOMAIN_ID=94 TEXTURE_REFINE=true \
TEXTURE_DUMP_DIR=/home/ywj/p2_tmp/texture_bench/<tag> TEXTURE_DUMP_STRIDE=20 \
PLAY_TIMEOUT=35 bash tools/run_livo_retail.sh <tag> 1.0 false
```

## Iteration 32（跨帧归因与因果颜色融合；稳定锚点否决；全段 LIO 非确定性）

日期：2026-12-05。目标仍是**点云贴图精准、照片级**，不是全局 APE。本轮先量化
跨帧投影/几何/选色误差，再只对有证据的颜色融合做在线最小实现；位姿修正没有
接入在线管线。所有在线 A/B 在隔离 worktree `/home/ywj/p2_tmp/super_livo_cf`
（基线 `c5321f1`）完成，`CPU_SET=12,13`、独立 `ROS_DOMAIN_ID=96`，未与主树
另一路实验混用安装库。

### 1. 跨帧归因：稳定结构上的位姿/几何不是主要残差

- `crossframe_flow.py`：双向 LK + 固定世界点投影运动量，抵消参考角点常值偏差。
  全段 ref-stride 10：光流残差中位 **0.64 px**，≤2 px **91.3%**，深度差 p90
  **5.1 cm**。稳定结构上的跨帧投影总体一致，不能把所有重影归因于 LIO 位姿。
- 体素留一颜色预测（61,155 个预测）：中位色比最早观测平均 RGB 误差降低
  **19.8%**（21.02→16.86）；最佳 quality 选帧反而 +26%，边缘优先 +18%。
- 严格只用过去帧的因果预测：全局曝光增益无帮助（+2.3%）；低梯度“最近帧”
  −6.7%，高梯度“历史均值”−4.0%。但简单门控在全体上只有约 −2~3.6%，
  说明收益主要集中在错色/遮挡子集，而不是每个像素都需要换色。
- 因果渲染 A/B（1,109,489 测试像素、838,453 体素、14 视角）：逐视角平均误差
  中位 23.36 → `gated_grad` **22.91**（−2.0%），`gated_disagree` 22.98；
  低梯度区 gated 15.74 vs 16.33（−3.6%）。

### 2. 稳定锚点位姿优化与 FL2 均未达到接入门槛

- `stable_anchor_pose_opt.py`：42 组相邻帧全部改善，空间隔离 holdout 运动残差
  −30.8%，修正量中位 0.007°/8.9 mm；但独立 patch NCC 验证（`pose_patch_c01`）
  正常帧 NCC≈0.999，修正前后变化 <0.0001，困难帧有正有负。**不接入在线管线**，
  只保留诊断原型。
- FL2 前 40 s、31 帧精确同步同帧对照：A/FL2 光流中位 2.236/2.000 px，≤2 px
  49.3%/50.9%，Wilcoxon p=0.50/0.12。只有轻微且不显著改善；40 s 后 FL2 轨迹
  跑飞。**不能据此声称 FL2 更适合贴图。**

### 3. 在线实现：同帧同体素去重 + 因果冲突门控

`VoxelColorMedian` 新增 `beginFrame()/insertFrame()`：同一帧、同一体素的多个
LiDAR 点只更新一个时间 slot，避免单帧几十点占满 K=6 个历史位置；帧内保留
`quality` 较高者。查询在插入当前观测之前进行，因此不会偷看未来帧。

`visual_a` 新增 `pcd.adaptive_color_fusion`（默认 false）、
`pcd.adaptive_high_grad=100`、`pcd.adaptive_disagree=20`。当前色与历史中位
距离 <20 时保留当前色；严重冲突时，高梯度用历史均值，其余用历史中位。
低梯度不再无条件信任当前帧，因为黑色遮挡/错投影也常位于弱纹理区。
自适应颜色在每帧累积时写入点的 RGB；分片、周期保存和退出整图保存均禁止再用
全量中位覆盖。`FL2_COLOR_COMPAT=true` 时强制关闭自适应与中位融合。

`tools/run_livo_retail.sh` 增加 `ROOT` 覆盖及 `MEDIAN_VOXEL_SIZE`、
`MAP_DEDUP_VOXEL`、`COLOR_PATCH_RADIUS`、`ADAPTIVE_*` 环境参数。Retail 默认
`MEDIAN_VOXEL_SIZE=0.01 ADAPTIVE_COLOR_FUSION=true`；原始基线复现：

```bash
MEDIAN_VOXEL_SIZE=0.0 ADAPTIVE_COLOR_FUSION=false \
  bash tools/run_livo_retail.sh baseline 1.0 false
```

其他数据集 YAML 与直接运行 app 的默认不变（仍为关闭）。

### 4. 在线结果与渲染指标

前约 40 s、1× 回放的 4 组均正常退出，无崩溃：

| tag | 实际着色帧 | 地图点数 |
|---|---:|---:|
| `cf_base01` | 352 | 4,613,358 |
| `cf_med1cm01` | 316 | 4,108,387 |
| `cf_med3cm01` | 353 | 4,603,651 |
| `cf_adapt3cm01` | 365 | 4,796,267 |

直接 PCD 渲染（`pcdrender_cf01`，5 个有效视角、共同像素）：base 平均 RGB 误差
36.40，1cm 中位 31.67，3cm 中位 22.83，3cm 自适应 23.42；3cm 中位没有糊掉
招牌文字，自适应保留更多局部对比。

全段输出（`cf_full_*`）：

- `cf_full_base01`：14,015,992 点，1095 着色帧，14 个排队超时；但约 46 s 后
  出现 16 次 Trust LOST、3 次重锚，轨迹发散，**不用于颜色选型**。
- `cf_full_med1cm01`：14,017,455 点，1062 着色帧，425 个排队超时，无 LOST。
- `cf_full_adapt1cm02`：15,105,198 点，1138 着色帧，327 个排队超时，无 LOST，
  轨迹闭合。`cf_full_adapt1cm01` 因退出保存遗漏一处覆盖，最终仍是纯中位色，
  只按中位结果使用。

固定 `texture_bench/cont01` 位姿、前 40 s、6 个共同像素视角
（`pcdrender_full01/fixed_early`）：

| 方法 | 平均 RGB 误差 | 曝光增益后 | 误差中位（视角中位） | 椒盐率 |
|---|---:|---:|---:|---:|
| base | 46.12 | 45.64 | 29.53 | 13.65% |
| 1cm 中位 | 24.96 | 24.78 | 15.19 | 4.82% |
| 1cm 自适应 | **23.68** | **23.41** | **14.65** | **4.46%** |

各视角误差（base/median/adapt）：17.9/15.8/15.5、18.2/15.9/15.7、
27.2/23.3/23.3、67.6/33.1/30.2、68.2/30.2/26.7、74.7/30.3/29.1。
收益主要来自后三个错色/污染严重视角，而不是均匀的小幅提升。

各跑批用自身 `scene_move.txt` 在图像时刻插值、自身保存照片去畸变后的自轨迹
渲染（`self_early_v2/self_late_v2`）：前 40 s 10 视角 base/median/adapt 为
45.29/25.23/**23.97**，椒盐 14.23%/4.50%/**4.10%**；40–135 s median/adapt 为
36.09/**30.36**，椒盐 8.63%/**6.42%**。自轨迹比较不是固定位姿严格对照，
因为各次 LIO 轨迹不同；两种口径方向一致，但不能把全部差值归因于颜色算法。

招牌局部放大（`sign_crop_compare.jpg`）显示 base 的笔画被黑绿错色点切断，
中位与自适应恢复连续字形，自适应保留更多内部对比，未见整块糊平。

### 5. quality-priority 限制与工程验证

帧内保留最高 `quality` 的规则与离线原型一致，但在线 quality 主要由离图像边缘
距离和深度决定，并不直接等于颜色正确性。40 s、1× 的 `cf_q40_01`（375 帧、
4,952,167 点）在 5 视角平均误差 22.97，低于同口径 base 36.63、median 31.58；
0.5×、45 s 超时的 `cf_slow_q_01`（213 帧、2,783,473 点）在前 20 s 三视角为
18.19，last-update 全段自适应为 21.30。**这些运行的实际着色帧数/丢帧不同，
不是严格单变量对照**；只能作为未恶化证据，不能把全部增益归因于 quality。

- 独立 C++ 测试验证：同帧多点只占一个 slot、高质量优先、跨帧中位、冲突门控。
- 隔离构建通过；主树 `visual_pipeline.cpp` 用现有目标 include/defines 做
  `-fsyntax-only` 通过；`git diff --check` 通过。
- 曾修复隔离 ABI 问题：误用主树未提交 `super_lio.h`（类布局不同）导致启动即
  空互斥锁 segfault。隔离构建只 source 隔离 `super_lio/common/colorizer` 后正常。
- 全段相同代码仅改变颜色开关时，LIO 轨迹在 46 s 后分叉约 1.2 m，base 甚至重锚；
  说明当前在线 LIO 仍有非确定性/时序敏感性。颜色实验必须同时报告轨迹与 LOST，
  不能只看最终 PCD 误差。

### 6. 结论与下一步

1. 默认采用 **1cm 同帧去重 + 冲突门控**，目标是去除跨帧错色/黑色颗粒，
   不是把同体素所有点抹平；保留当前色一致时的原始局部纹理。
2. 不继续调全局曝光增益、最佳 quality 选帧或稳定锚点在线位姿修正；前两者证据
   不足，后者被独立 NCC 否决。
3. 若继续追求“照片级”，下一步应解决几何遮挡/深度分层与稀疏点云孔洞，而非
   继续加大中位窗口；同时需要固定回放时序或离线点云—位姿重放，排除 LIO
   非确定性对颜色 A/B 的干扰。

## Iteration 33 · C 统一评测、host-LIO 重投影因子与离线确定性接入（2026-12-06）

### 1. 范围与坐标/时间口径更正

- 本轮只处理 C（DM-VIO/visual_c），不继续 A 的颜色/面元实验，也不使用 B 工作树中
  未提交的迭代内位姿钩子。新增 `super_livo_visual_c_bridge`，visual_c 本体仍不链接
  Super-LIO；bridge 通过已提交的 `ExternalObserve()`/`UpdateObserveFull()` 接入。
- `T_AB` 把 B 点变到 A 系；`T_wc=T_wi*T_ic`，`T_wl=T_wi*T_il`。Retail 的旧 LIO
  轨迹/纹理转储经矩阵闭环验证为 `T_wl`，比较 `T_wi` 时须 `T_wi=T_wl*T_il`。
- DM-VIO `resultScaled.txt` 由 `FullSystem::printResult(... saveMetricPoses=true)`
  写出，已是 `T_wi`；`result.txt` 才是 `T_wc`。其输出时间沿用 header/IMU 时间轴，
  评测不机械加 `img_time_offset`。visual_c TUM 使用 `header+0.1` 的 LIO 配对时间；
  `header+0.1` 的物理曝光中点语义仍未独立证实。
- **更正 Iteration 5 的字段误读**：`rpe_rot_d1.0 mean=0.249°` 不是 HF；HF 是去慢变后
  的 std。统一脚本复算 DM-VIO HF≈0.142°、mean≈0.255°，visual_c HF≈0.323°、
  mean≈1.095°。

### 2. 同口径结果（Super-LIO 非独立真值）

新增 `tools/c_image_snapshot.py`、`c_evaluate_snapshots.py` 及测试。关联时插值参考
位姿、禁止外推，Sim3/SE3 仅用于诊断，绝不回写在线状态。

| 指标 | visual_c i29check | DM-VIO resultScaled |
|---|---:|---:|
| 输出/关联位姿 | 1162 / 1130 | 1237 / 1205 |
| APE Sim3 / SE3 RMSE | 4.875 / 8.67 m | 9.122 / 664.1 m |
| RPE_t 1s RMSE | 0.623 m | 0.595 m |
| RPE_rot 1s mean / HF std | 1.095° / 0.323° | 0.255° / 0.142° |
| 原始路径长度 / LIO 参考 | 1.94× | 34.7× |
| 尺度状态 | 未确认 | invalid（禁止注入） |

固定纹理台架的 10 个代表视角中，两者均无 ≥30 个共同可见点；报告显式记录
`insufficient_common_points`，不把空投影统计当作零误差。DM-VIO 的尺度失败与 BSW
崩溃历史结论保留。

### 3. 因子与数值验证

- 第一版因子：visual_c 跟踪内点的 host 单位射线、逆深度和当前 rectified 像素；
  host 时刻的 **LIO** 位姿把地标固定到 LIO 世界，当前 LIO 位姿为唯一优化变量。
  因此不需要 visual_c 世界到 LIO 世界的全局 Sim3。
- 门控：快照/观测时间、host 位姿插值、VIO 尺度有效、质量、深度 0.4–30m、
  相机后方/过近、出界、80px 大残差、Huber、信息上限与确定性抽稀。
- 旋转雅可比按 `R*Exp(dθ)`；ESKF 位置误差是世界系加性，bridge 将体扰动平移列
  右乘 `R_wiᵀ` 后写入 18 列 H。
- `test_reprojection_factor` 2 用例、`test_lio_factor_bridge` 3 用例通过：
  3 组姿态/深度的 6 列中心差分满足 1e-3 相对/1e-6 绝对容差；异常原因与计数、
  host 边界、关闭/点不足零更新、零残差与 H 列布局均通过。

### 4. 离线确定性 A/B 与当前结论

为消除实时回放调度差异，在 Super-LIO `ROSWrapper.h` 增加两个默认无副作用的离线
消息转发方法，bridge 按 bag 原顺序喂 IMU/LiDAR/图像并同步调用 `process()`。
这是本子模块本轮唯一计划提交的 C 改动；不暂存 ESKF `IsInitialized` 或 B 的迭代钩子。

固定输入、`taskset 8,9`、`OMP_NUM_THREADS=1`：

- `off0` 与 `off1`：各 27447 IMU、1355 LiDAR、0 图像，输出 1317 帧；
  `scene_c.tum` SHA-256 完全相同（`be39b903…ae78af26`），证明关闭视觉时可复现。
- `inj0`（前 200 张图像）：2 次更新、64 因子；最大位姿差 8.68mm / 0.0355°。
- `inj_full0`（1355 张图像）：281 快照、25 次更新、1867 因子；拒绝包括
  behind=1839、host_missing=445、large_residual=1691、outside=4409。
  最大位姿差 16.83mm / 0.0599°，终点位置差 0.59mm；关闭/注入均 1 次 LOST。
  1s RPE 平移 RMSE 0.607897→0.607889m，旋转 mean 8.37249→8.37335°，
  **没有可测净收益**。

结论：链路已打通且失败可隔离，但当前因子对 LIO 的修正很弱，不能宣称改善投影或
轨迹；`c.inject` 继续默认 `false`。实时 1×/2× smoke 的 LOST/积压受 CPU 与回放时序
影响，不作为因子收益证据；所有 A/B 以离线同输入为准。后续应先提高有效 host/投影
通过率并验证 ESKF 更新方向，再讨论权重，禁止靠放大权重或放宽门限制造“改善”。

## Iteration 34 · 确定性重跑、故障恢复、固定 host 投影与 AC-6 判定（2026-12-06）

> 本节 1–4 记录排查过程；随后发现旋转/平移发布门后的像素一致性问题。
> **最终数字与 AC-6 结论以第 5 节为准**，第 3–4 节的修复前结果仅保留作历史。

### 1. 对 Iteration 33 实验记录的更正

- `fault_empty` 名称与实际输入不符：日志确认它喂入 1355 张图像、发生 25 次更新，
  不能作为空视觉故障组，也不能与 `off0` 做零差异比较。该结果不再用于 TR-5.2。
- `inj_full0`/`fault_empty` 使用 bridge 当时的默认 Ceres 4 线程。重复运行时视觉
  地图和因子集合会变化（25 vs 25 次更新但 used=1867 vs 1449，拒绝计数明显不同），
  因此其位姿差和 RPE 只代表单次运行，不作为最终定量结论。
- bridge 离线模式现与独立 `visual_c_app` 一致，在创建 pipeline 前固定
  `backend.num_threads=1`、Eigen/OpenCV 线程为 1；bag 仍按原顺序逐消息喂入并同步
  `process()`。两次 shadow 的 10888 行因子 CSV 逐字节相同，两次全量 inject 的 TUM
  SHA-256 相同。

### 2. 三种模式与故障注入

- `c.enable_visual=false`（默认）：不创建 visual_c，不订阅图像/IMU，不建立 mailbox。
- `c.enable_visual=true,c.inject=false`：shadow；VIO 正常运行，执行 host 插值、
  门控、Jacobian 组装和确定性抽稀，但不调用 `UpdateObserveFull`。
- `c.inject=true`：对通过门控的观测执行直接重投影更新。
- 新增 `c.offline_images`、`c.offline_image_skip_begin/end` 与
  `c.fault_drop_stamp_begin/end`，仅用于离线空输入/断流/恢复测试；在线行为不变。
- 新增 outage/recovered 事件、恢复后首次有效更新日志，以及 push/consume/overwrite、
  empty/stale、拒绝原因、build/update 耗时和 snapshot age 统计。report 与 LIO
  更新线程间的计数由 mutex 保护。

确定性结果（`taskset 8,9`，单线程数值库，同一 bag）：

| 组 | 图像/快照 | 更新/因子 | 输出帧 | TUM SHA-256 前缀 |
|---|---:|---:|---:|---|
| off0/off1/off2 | 0 / 0 | 0 / 0 | 1317 | `be39b903…` |
| noimg（visual on） | 0 / 0 pushed | 0 / 0 | 1317 | `be39b903…` |
| shadow_det0/1 | 1355 / 334 pushed | 30 shadow / 1095 | 1317 | `be39b903…` |
| inj_det0/1、inj_final2 | 1355 / 334 pushed | 31 / 1158 | 1317 | `393a6a15…` |

`noimg` 日志有 `no fresh visual snapshot; pure-LIO fallback`，轨迹与纯 LIO 逐位一致。
断流丢弃测试与全量 shadow 均出现 outage/recovered 和恢复后首次新鲜门控更新；没有
无界队列或死锁。独立 `visual_c_app` 不启动 Super-LIO，RC=0，输出 1162 帧 TUM；
统一快照 1162/1162 valid。

### 3. 全量重复 A/B（同一二进制、同一固定输入）

评价脚本：`tools/c_compare_lio_runs.py`。参考仍是旧 Super-LIO `T_wl` 轨迹，只作
同族诊断，不是独立真值。轨迹差以 `off2` 为基准；RPE/APE 使用参考插值，不做在线
Sim3 回写。投影使用同一份 shadow 原始观测（10888 行），在冻结的纯 LIO host 位姿
上生成世界点，再分别用各次运行的当前位姿投影；按相同尺度/深度/host/边界/80px
残差/最少点数/每快照 120 条抽稀规则，共 2528 个评估样本、60 个快照。该集合覆盖
所有满足基线门控的观测，不只是 mailbox 实际消费的 1158 条。

| 指标 | off2 / shadow | inj_det0 / inj_det1 / inj_final2 |
|---|---:|---:|
| 相对 off 最大平移 / 旋转差 | 0 | 0.112153 m / 0.235675° |
| 终点平移 / 旋转差 | 0 | 0.001052 m / 0.006240° |
| 1s RPE_t RMSE（vs 外部 LIO） | 0.019524 m | 0.023898 m |
| 1s RPE_rot RMSE | 0.072018° | 0.079053° |
| 0.5s RPE_t / rot RMSE | 0.013545 m / 0.060791° | 0.016471 m / 0.065801° |
| 2s RPE_t / rot RMSE | 0.022596 m / 0.087227° | 0.027468 m / 0.093665° |
| APE Sim3 / SE3 RMSE | 0.032965 / 0.056369 m | 0.037289 / 0.073549 m |
| 终点位置误差（vs 外部 LIO） | 0.060781 m | 0.059839 m |
| 固定 host 投影 RMSE / median / P90 | 30.899 / 15.830 / 57.424 px | 32.069 / 14.761 / 54.922 px |
| 投影 max | 79.829 px | 138.176 px |
| LOST 进入/退出 | 1 / 1 | 1 / 1 |

表中数值与 `~/p2_tmp/c_lio_offline/ab_summary.json` 一致（比较脚本基于同一组
off2/shadow_det0/inj_det0 轨迹；最终 `inj_final2` 与其 TUM 哈希相同）。

30s 投影分段 RMSE（off→inj）：0–30s `36.00→33.83px`，30–60s `36.10→26.21px`，
60–90s `29.68→43.36px`，90–120s `45.16→43.37px`，120–150s `0.762→0.541px`。
即前两段改善、60–90s 明显恶化。1s RPE 平移在所有 5 个 30s 分段均增加；旋转在
4 段增加、末段基本持平。终点误差仅改善约 0.94mm，不能抵消局部运动恶化。

### 4. 机制核查与结论

- 时间：有效快照与最近 LIO 输出通常差 2–4ms，max_abs 记录为 0.100s；不存在此前
  怀疑的固定 0.1s 整体错位。
- 尺度：visual_c 对齐时执行 `rho /= s`，bridge 使用米制逆深度；`bearing` 已是
  单位射线，bridge 再次归一化不改变方向。
- 更新方向：同一批 1155 条配对观测的像素残差 RMS 从 **35.471px 降到 31.257px**，
  证明 ESKF 确实在减小重投影残差，不是“权重太小没有更新”。但更新后残差仍大，
  且轨迹 RPE/APE 变差，说明这些视觉观测与 LIO 几何并不一致，不能通过继续放大
  权重或放宽 80px 门限解决。
- 开销：31 次更新的 build 总耗时约 5.1ms、单次 max 0.12ms；ESKF 更新总耗时约
  48.7ms（约 1.6ms/次）。视觉后端是主要负载，bridge 因子组装不是主要瓶颈。
- 在线 0.5× smoke（domain 94、CPU 8–10）完成回放并输出 1312 帧，1 次 LOST、
  无新增崩溃/Check failed、无 queue-drop；实时路径仅 7 次更新/266 因子且有 13 次
  outage，说明调度/图像供给仍不足。该轮不作为精度或收益证据。

**AC-6 / TR-7.2 自评 3/5，未达到 threshold>=4。** 理由：部分视角的投影中位数、
P90 和少数分段改善，终点略改善，失效隔离有效；但固定 host 投影 RMSE 总体变差且
有明显分段恶化，0.5/1/2s 局部 RPE 与 APE 普遍变差。重复运行结果完全一致，因此
这不是随机分叉，而是当前观测质量/一致性不足。`c.inject` 与 `c.enable_visual`
继续默认 `false`；不得把本轮描述为“视觉紧耦合已带来净收益”。

### 5. 最终一致性修复与修复后 A/B（以此节为准）

自审发现：`rot_gated` 会替换旋转、`translation_gated` 会替换平移，而
`tr.uvs` 仍是替换前的投影；`imu_dominant` 帧的平移也没有可靠视觉观测。
这些帧原本就被禁止建 KF/记录观测，因子导出却没有排除。现统一要求
`tr.ok && !rot_gated && !translation_gated && !tr.imu_dominant` 才导出有效快照。
另外 `TrackResult` 没有保留每点光度质量，导出字段由恒为 1.0 改为 -1（未知）；
门控仅在 `quality>=0` 时执行质量拒绝，不再伪造质量通过。该修复不改变 VIO
自身位姿，但减少可注入观测。

最终确定性：shadow_fixed/1 各 6832 行原始因子 CSV 逐字节相同
（SHA-256 `ed866a39ac728851fdd9df8c38ca4290b3b08933acbd19237efb2922a3975c63`）；
inj_fixed0/1 的 TUM 均为 `0c7a9525428cb6c43fdf108e1d6c6583371c4bb69d88e9eaf22437198c52dd45`。
最终 21 次更新、727 个因子（配对统计 n=724），拒绝新增 `tracking_invalid=89`；
build 总耗时约 3ms、ESKF 更新总耗时约 16.5ms。

固定 host 投影评估使用最终 shadow 的 6832 行，经同一门控/抽稀后 1838 个样本、
46 个快照。精确结果：

| 指标 | off2 / shadow_fixed | inj_fixed0 / inj_fixed1 |
|---|---:|---:|
| 相对 off 最大平移 / 旋转差 | 0 | 0.044193 m / 0.184674° |
| 终点平移 / 旋转差 | 0 | 0.001323 m / 0.006345° |
| 0.5s RPE_t / rot RMSE | 0.013545 m / 0.060791° | 0.014893 m / 0.063095° |
| 1s RPE_t / rot RMSE | 0.019524 m / 0.072018° | 0.021369 m / 0.074362° |
| 2s RPE_t / rot RMSE | 0.022596 m / 0.087227° | 0.024333 m / 0.088678° |
| APE Sim3 / SE3 RMSE | 0.032965 / 0.056369 m | 0.034158 / 0.061138 m |
| 终点位置误差（vs 外部 LIO） | 0.060781 m | 0.059515 m |
| 固定 host 投影 RMSE / median / P90 | 28.052 / 11.775 / 52.878 px | 28.269 / 12.130 / 50.700 px |
| 投影 max | 79.598 px | 104.214 px |

30s 投影分段 RMSE（off→inj）：0–30s `31.990→29.443px`，30–60s
`35.143→32.492px`，60–90s `29.833→32.896px`，120–150s `0.762→0.513px`；
90–120s 无满足门控的评估样本，不能当作零误差。轨迹 RPE 三个时间尺度均变差，
APE 也变差；终点误差仅改善 1.27mm。配对像素残差 `33.039→29.484px`，说明
ESKF 更新仍在有效降低所选观测残差，但不等于轨迹或独立投影收益。

**最终 AC-6 / TR-7.2 仍为 3/5，未达到 threshold>=4。** 安全性、确定性、
回退和更新机制通过；部分投影分段/P90 改善，但局部运动与全局轨迹没有稳定
净收益。`c.enable_visual` 与 `c.inject` 默认保持 `false`。下一步若继续，应先
提高 visual_c 有效跟踪与深度/局部运动质量，并增加逐点真实质量；不得通过
调大权重、放宽门限或只报告改善分段来宣称成功。

### 6. 交付与提交（2026-12-06）

- Super-LIO 子模块仅提交 `src/super_lio/include/ros/ROSWrapper.h` 的 8 行离线
  IMU/Livox 转发，commit `47d9dff554f7f6c09d1bcf02fa456a74475b8c1b`，已推送
  `origin/exp/degeneracy-adaptive`。ESKF/super_lio 的其他未提交改动未暂存。
- 主仓 commit `b534aee8dc09a9155bf27992954811fee682f1bd`，已快进推送
  `origin/main`（a0ae7f0..b534aee）。包含 C 包/bridge、统一快照与评测工具、
  离线/在线脚本、本任务 spec 和上述 gitlink；不含 A/B/D、点云着色、
  `config/retail_lio.yaml`、DM-VIO GPL 源码、bag 或临时 PCD。
- 复现：`bash tools/run_c_livo_offline.sh <tag> off|shadow|inject 8,9
  ~/p2_tmp/c_lio_offline`；投影/轨迹比较：
  `python3 tools/c_compare_lio_runs.py --help`。
- 本提交是实验性检查点，不代表 AC-6 通过；Task 7 的收益 rubric 仍为 3/5，
  Task 8 的独立 Review 在提交后进行。

## Iteration 35 · 观测质量根因与 LIO 扫描米制深度（2026-12-06）

### 1. 根因证据

用户选择继续修复观测质量。对最终 VIO-depth 因子做 visual_c/LIO 双位姿投影：
早期健康序列（seq14/15）在 visual_c host/current 下误差中位数约 0.36px，
换成 LIO host/current 后约 150–190px。逐帧位姿显示 visual_c 在该 0.1s 的
host→current 平移接近零，而 LIO 约 6.6cm；visual_c 逆深度约 1.15m，LIO
多视图三角化约 10.8m，且对应在 LIO 几何下的三角化重投影误差约 0.3px。
这说明不能把 visual_c 的未经验证逆深度直接当作 LIO 米制深度。

离线因果三角化模拟（只用 host 之后、当前之前的同 landmark 观测）受换锚和
弱基线影响，接受率仅约 5–6%，不足以支撑稳定更新，因此没有采用。

### 2. 新增可选 LIO 扫描深度源

- 新增 `bridge/lio_depth_history.hpp`：缓存 LIO `OutputData.world_pc` 的
  世界系点（默认输出开启），host 时刻 ±`c.depth_max_scan_dt`（默认 0.5s）
  内扫描在 host 相机中做 z-buffer，3×3 邻域取最近有效深度。
- `c.depth_source=vio`（默认）保持原路径，要求 VIO scale 有效；
  `c.depth_source=lio_scan` 使用 LIO 米制深度，不要求 VIO 对齐，miss 置
  `depth_valid=false`/`rho=0` 并以 `metric_depth_unavailable` 拒绝，
  **不回退到 VIO 深度**。
- 新增 `c.processed_factor_dump` 导出深度替换后的评估输入；日志增加
  depth hits/lookups、scan/points。新增 2 个深度历史单测和 1 个外部深度
  miss/scale 语义用例，均通过。

### 3. 全量确定性结果

同一 off2 基线，`c.depth_source=lio_scan`、0.5s 扫描窗口：
depth hits=3505/4979，21 次更新、939 因子；两次 inject TUM 完全一致
（SHA-256 `3a6ab86e…0690dde`），无新增 LOST/崩溃。评估使用深度替换后的
processed CSV，经同一门控/抽稀得到 909 个样本、20 个快照。

| 指标 | off2 | LIO-scan depth inject |
|---|---:|---:|
| 最大位姿差 | 0 | 0.009754m / 0.12224° |
| 终点差 | 0 | 0.000515m / — |
| 0.5s RPE_t / rot RMSE | 0.013545m / 0.060791° | 0.013515m / 0.062244° |
| 1s RPE_t / rot RMSE | 0.019524m / 0.072018° | 0.019399m / 0.073592° |
| 2s RPE_t / rot RMSE | 0.022596m / 0.087227° | 0.022452m / 0.089521° |
| APE Sim3 / SE3 RMSE | 0.032965 / 0.056369m | 0.033054 / 0.055894m |
| 终点位置误差 | 0.060781m | 0.060477m |
| 固定 host 投影 RMSE / median / P90 | 15.334 / 1.488 / 20.647px | 15.347 / 1.816 / 20.577px |

30s 分段：平移仅 60–90s 改善，0–30/30–60/120–150s 轻微变差；旋转均值
多数段变差。留一下一视角（基线门控后 689 对、40 快照）RMSE
20.3904→20.3898px，中位数 1.713→1.728px，仍属中性。

**结论：LIO 扫描深度修正了尺度与出界问题，但没有产生稳定净收益，AC-6 仍为
3/5。** 保留为默认关闭的实验诊断选项；下一步若继续，应提升 visual_c 的
有效跟踪/逐点质量，或改用与当前帧独立、覆盖更高的直接光度/多视图约束，
不能靠扩大扫描时间窗、调权重或放宽门限制造收益。

补充深度一致性核查：seq13–15 的扫描深度中位数 12.7/10.9/11.0m，独立
host→current 三角化深度 10.87/10.53/10.65m，比值约 0.94–0.98，投影残差
中位数约 0.9–1.6px；说明早期健康段的扫描深度关联和因子几何基本自洽。
当前修正幅度只有毫米级，而 Retail 的 LIO 局部 RPE 已很低且不属于已知强
退化序列，继续调权重/门限不能回答“视觉是否能在 LIO 退化时提供净收益”。
若要验证该能力，应另选已确认的楼梯/长廊退化序列做同口径离线 A/B；这属于
数据集/范围变更，需用户确认。

## Iteration 36 · 输出统一迁移与完整彩色点云（2026-12-06）

### 1. 目录迁移

C 的确定性/在线实验、统一快照与评测、visual_c 输出、DM-VIO/visual_c 历史
日志和脚本已统一迁入 `/home/ywj/slam_data/output/c_high_precision_vio/`；
`p2_tmp` 顶层的 `c_*` 构建日志、外参 JSON、review diff 和 `c_clean_final`
也已归档。A/B/D 与其他 agent 的文件未移动或覆盖。

### 2. 完整扫描点云与投影缺陷修复

bridge 新增 `c.cloud_dir` / `c.cloud_color`：累积每帧 `OutputData.world_pc`，
结束时写出 binary XYZRGB 的 `full_scan_accumulated.pcd`（全部有效扫描点，
未染色为灰色）与 `colored_only.pcd`（仅彩色点），不再只导出稀疏 landmarks。

首版误将相机位姿写成 `R_wi*T_il*T_lc` 而漏掉 `p_wi`。离线全图审计显示：
用完整 `T_wi*T_ic` 投影同一张已累积地图时，第 500–900 帧仍有约 20–30 万
个全图点落入视锥；而逐帧 `in_frustum=0`。根因是相机被固定在世界原点，
并非雷达/图像缺失。已改为直接使用与因子相同的 `T_wc=T_wi*T_ic`，
删除重复的 `T_il` 平移拼接。

同时修复：
- 仅在启用 `cloud_dir` 时缓存/去畸变图像；关闭点云不增加图像开销。
- 保存前等待输出线程静默，写盘期间用 `cloud_mutex_` 禁止追加，
  保证 PCD 头 `POINTS/WIDTH` 与实际 payload 一致。
- `tools/run_c_livo_offline.sh` 默认输出到统一 `clouds/<tag>`；
  `CLOUD_DIR=` 可完全关闭点云，供严格因子 A/B 使用。

### 3. 产物与验证

最终 `lio_off`：1317 个 LIO 位姿，TUM SHA-256
`be39b9030e4b2303b16ad881a101589d47c28113f4ad6dd5ee2d6da2ae78af26`；
全量点 9,308,613，彩色点 5,878,607，97.03% 彩色点非灰，坐标全部有限。
修复前彩色点仅 2,359,909，且 500–900 帧 `in_frustum=0`；修复后每百帧
`frame_colored` 约 4.3–4.7k。预览为 `clouds/lio_off/preview_colored_{top,side}.png`。

当前源码重跑 `inject + c.depth_source=lio_scan`：TUM SHA-256
`baf46b0119eee6d0f82cb3f3357f280997d6273b732403fcbf9b0bbfef82420d`，
全量点 9,308,613，彩色点 5,878,842。同代码关闭 cloud 的对照 TUM SHA 完全相同，
因子统计也相同（29 updates / 1575 used），说明本实现的染色与落盘没有改变
本次更新时序。

**口径警告：** Iteration 35 的 `3a6ab86e…` / 21 updates / 939 factors 是当时
二进制与运行条件下的历史结果；当前工作树/已安装二进制复跑为
`baf46b01…` / 29 / 1575。visual_c 自身 `odom.tum` 两次 SHA 相同，差异位于
LIO 侧深度替换/门控或既有未提交依赖，尚未单独定位。因此 Iteration 35 的
指标与 `ab_lio_scan_depth.json` 保留为历史证据，不能与本轮 inject 点云的
统计混算，也不据此改写 AC-6 结论（仍为 3/5）。

测试：bridge/visual_c 相关 C++ 用例 11 项、Python adapter/evaluator 8 项
全部通过；Release 构建通过。PCD 文件长度、点数、有限坐标与 RGB 覆盖均已核验。
本提交不包含 PCD、bag 或其他方案产物。

### 4. 追加修复：彩色质量对齐 A（2026-12-06）

用户指出首版完整点云观感远低于轻量 A。逐帧证据排除了“缺少体素融合”：A 当前同样为
`median_voxel_size=0`、`map_dedup_voxel=0`。确认并修复三项：

1. **输入抽稀**：旧 C 使用 `OutputData.world_pc`，每帧约 6.3–7.5k 点；A 使用
   `onDenseCloud` 全量去畸变机体系云，实测 19,045–22,536 点。C 已切换到同一 dense 输入，
   因子的 LIO 扫描深度缓存仍使用原 `world_pc`，互不影响。
2. **图像错配**：旧逻辑允许 0.20s 并直接取最近图，抽样 31 帧中多帧使用
   `image_dt≈-0.096s` 的前一帧。新增有界待处理队列，等待 ≤0.05s 的匹配图像及有效位姿；
   缺图帧保留未着色，不再借用相邻帧。图像时刻允许 ≤0.05s 的端点位姿 clamp，与 A 一致。
3. **颜色外参/位姿语义**：该 LIO 分支在 LiDAR 系传播，`state.R/p` 是 `T_wl`。
   旧彩色投影直接使用 `T_ic`，额外带入 IMU 平移。现改为
   `p_w=T_wl(t_cloud)p_l`、`T_wc=T_wl(t_image)T_lc`、`T_lc=T_il^-1T_ic`。

另外将深度缓冲改为两遍：先收集全部投影并写满 z-buffer，再按 10% 相对深度容差接受，
消除点顺序影响。`LioPoseHistory::interpolate` 新增显式 `clamp_to_endpoints` 选项，
默认行为不变，并补了边界测试。

全量 `off` 结果：TUM SHA 仍为 `be39b903…`；27,925,537 全量点、17,822,719 彩色点。
A 同序列产物 17,330,518 彩色点。0.1m 体素对比：共同体素 203,890，C 对 A 彩色体素
覆盖率由 79.8% 升至 96.2%；同体素 RGB 差中位 11.56→2.25，P90 55.74→13.72，
亮度相关系数 0.9235→0.9924。当时仍使用最近像素；该限制已在本节第 5 部分补齐。

全量 `inject+lio_scan` 带云验证 TUM SHA 为 `baf46b01…`，29 updates/1575 used，
与关闭点云的同代码对照完全一致，说明彩色队列未改变因子时序。

### 5. 噪声/汉堡王重影与 inject 可见性核查（2026-12-06）

用户反馈剩余噪声和汉堡王显著重影，并质疑 off/inject 是否真的不同。
日志与 TUM 证实 inject 确实执行：6 次 recovery 后首更新、最终
`updates=29 used=1575`；off/inject 1317 个时刻的位置差为 mean 1.92mm、
P90 3.60mm、max 10.64mm（最大在 t=946685484.299）。因此肉眼几乎相同是
修正幅度问题，不是注入未执行；位姿注入也不直接改变颜色算法。

取色质量对齐 A：复用 `pointcloud_colorizer::RgbAssigner`，加入双线性采样、
20px/50m 质量因子、`min_quality=0.20`、过曝邻点剔除（225，高光仍合并），
并按 A 的 3×3/0.5m 深度极差剔除边缘。诊断抽样中遮挡拒绝仅 0–9 点/百帧，
不是主因；质量门控使全量彩色点 17,822,719→17,515,335（约 −1.7%）。
汉堡王区域 5cm 体素内 RGB 标准差：P90 36.42→32.50（A 31.58），
>40 的高离散体素占比 7.58%→5.16%（A 4.77%）。

几何核查：C/A 同时段姿态差约 0.03–0.10°，`T_lc` 与官方 Rcl/Pcl 一致。
汉堡王下方字标窄区域 PCA 法向 std：C 7.42cm、A 7.34cm，深度直方图均在
约 −13.5/−3.5/+5.5cm 出现层峰；亮字也跨约 10cm。10cm 内 ≤1 邻居的孤立点
C/A 均约 0.78%，≤4 邻居约 1.9%，无依据做全局离群删除。
**结论：剩余重影主要是 LIO 局部几何分层和跨帧颜色/位姿残差，并非 inject
缺失或单纯 RGB 采样噪声；质量门控只能降低颜色离散度，不能消除多层几何。**
若继续治理，应针对该局部的多帧几何一致性/地图表示或独立颜色锚定，不能靠
全局滤波、放大视觉权重或放宽门限掩盖。

### 6. 汉堡王几何分层专项：根因修正与否决记录（2026-12-06）

按已批准的 `.trae/documents/burger-king-geometry-consistency-plan.md` 完成逐点
时间、帧级位姿、局部曲面、观测筛选、局部重投影和 A/C 对照。**此前把全局 PCA
三个深度峰直接解释为同一墙面的错误几何层，结论过早，现予修正。**

#### 6.1 帧内运动与 ESKF 修正均不是三层峰的主因

- 将原始 Livox `offset_time` 与 1317 帧 PCD 追加区间逐点关联；`undistortCloud`
  按 IMU 覆盖丢弃尾部点，按保序的 offset 阈值重建后，最终 count mismatch=0。
  497 个 ROI 帧、797,069 个点进入时间归因。
- 控制每帧局部 `x/z` 后，法向残差对相对点时刻的回归斜率中位约 **0.01 cm/s**；
  帧内相关系数 P10/P50/P90 为 **−0.072/0.005/0.073**。10 个时间 bin 的层比例
  基本不变，去帧中位数后的层中心变化均小于 **0.4 cm**。因此停止修改点时刻、
  IMU 传播或 dense 去畸变。
- 额外记录 1317 帧 `T_predicted_end_` 与 `T_corrected`：位置修正
  P50/P90/P99 为 **0.192/0.379/0.721 cm**，旋转修正为 **0.081/0.152/0.231°**；
  ROI 所在 45–110 s 段同量级。比约 10 cm 的全局层间距小一个数量级以上。
  该诊断 run 的 TUM SHA 仍为 `be39b903…`，未改变轨迹；临时 C 接口已全部撤回。
- 数学复核 dense delta correction：`T_corr * T_corr^-1 * T_pred` 形式的刚体修正
  与随后的 `T_corr` 世界变换相互抵消为 `T_pred * p_pred_end`，不是误加第二次
  修正，也不是“回到错误预测轨迹”的 bug，未据此修改 LIO。

#### 6.2 三峰主要是曲面/部件混合，不是同一文字的三个复制面

- `−13.5 cm` 层暗色点占 **88.5%**、亮字点仅 **0.27%**，局部平面纵向中位
  `v≈+0.247 m`；`+5.5 cm` 层亮字点占 **29.3%**、暗底占 **30.4%**，
  `v≈−0.089 m`。`−13.5/+5.5 cm` 在相同 2 cm `(u,v)` 格的 Jaccard 仅 **0.006**。
- 5 cm 高条带内的残差中位数随 `v` 从约 `−13 cm` 连续变化到 `+9 cm`，说明全局
  法向同时混入了招牌倾斜/曲面、上部穿孔板、深色底板、凸起文字和下沿结构。
- 在 10 cm `(u,v)` 格内做 robust 局部平面去趋势后，ROI 法向 std 从全局
  **7.49 cm 降到 2.33 cm**；5 cm 格进一步为 **2.21 cm**。剩余分布是以 0 为中心
  的连续残差，而不是三个独立平面。

#### 6.3 观测级选层与局部投影均无净收益

- 2 cm 平面格 + 2 cm 局部法向带宽、支持帧数/同帧共现/颜色门的保守选择器仅能
  删除 **0.57%** 的 ROI 点（保留 99.43%），支持帧数不变；5 cm RGB std 仅从
  P50/P90 **28.38/66.30** 变为 **28.04/66.13**，不构成有效治理。
- 5 mm 平面格“最佳观测”副本保留 28.27% 点，RGB std P50/P90 为 23.83/59.41，
  但这是不同点集上的指标，不能当作同点改善；正射放大预览未见实质锐化或重影
  消除，因此不升级为默认输出。
- 对同一批 589 帧、相同原始世界坐标体素比较“原始点”与“移到 10 cm 局部 robust
  曲面后的点”，并重新取色：有效体素均为约 8555 个，灰度 std P50/P90 从
  **15.35/71.80 恶化到 15.77/74.53**，>40 占比从 **27.66% 升至 28.40%**。
  局部曲面投影与此前的全局平面投影一样予以否决。
- 5 cm 同面格的逐帧中位深度 std P50/P90 为 **1.36/2.81 cm**；整帧共同偏置
  std 仅 **0.43 cm**，最大帧中位偏置约 1.65 cm。不支持逐帧 GICP/3 DoF 修正。

#### 6.4 A/C 对照与最终治理边界

同一 ROI、同一局部坐标系和同一 robust 拟合下：

| 输出 | 全局 std | 10 cm 局部 std | 5 cm 局部 std |
|---|---:|---:|---:|
| C full | 7.49 cm | 2.33 cm | 2.21 cm |
| C colored | 7.38 cm | 2.31 cm | 2.18 cm |
| A colored | 7.34 cm | 2.33 cm | 2.19 cm |

因此剩余约 2 cm 的局部几何 roughness 是 A/C 共有的 LIO/测距与多帧采样地板，
不是 C 彩色支路或 inject 特有回归。本轮**不增加生产开关、不删除真实结构、不修改
ESKF/LIO 主轨迹、不覆盖原始完整 PCD**；C 源码相对 `ded9dfd` 无差异。

后续治理规则：

1. 汉堡王 ROI 禁止按全局三峰批量删层或强制投影；评价改用局部分区/曲面残差、
   同帧 `(u,v)` 共现和同点集颜色一致性。
2. 原始完整扫描继续作为唯一主地图。若仅需展示，可另存 ROI 最佳视角/选点副本，
   不得回写或替代原始测量；当前候选副本尚未达到默认交付标准。
3. 若要继续压缩剩余约 2 cm 同面误差，应另立 **LIO 局部地图/多帧一致性与时间
   同步专项**，并以 A/C 共同基线做同包对照；不得在 C 着色层伪装几何修复，也不得
   通过放大视觉权重、放宽门限或大量删点制造“改善”。

诊断产物保存在
`/home/ywj/slam_data/debug_evidence/c-geometry-consistency/`（`time_audit/`、
`structure/`、`surface_select/`、`front/`、`pose_run/`），不提交 PCD、bag 或
大型中间数据。现有 C 因子桥/深度历史/ESKF/Python 共 19 项测试全部通过；既有
`test_init_aligner.RecoversScaleGravityBias` 失败仍为遗留问题，与本轮无关。

## 迭代 35（2026-12-06）：FL2/Super-LIO 分组适配与链路验证

新增 C 专属 super_livo_visual_c_split_bridge，未修改 D 共享 exporter、A/B、
Super-LIO 子模块或 FL2 fork。C 算法库仍不依赖宿主库。

### 已验证

- 	est_c_factor_conversion 4/4、	est_fl2_pose6_updater 6/6；后者包含重复
  sequence 幂等、未来因子不消费、过期/错误 body/NaN/超限拒绝，以及速度、bias、
  重力、曝光数值不变。
- C 既有 10 个测试套件 31 个用例和 D 	est_split_types 通过；
  test_init_aligner.RecoversScaleGravityBias 仍为既有失败，未宣称全量全绿。
- 参数覆盖实测：多个 params-file 与 -p 同名时，最终有效值不一定是命令行值。
  组级覆盖改为最后加载的嵌套 YAML；同时修正 c_split.T_il 的 4×4/12 项语义。
- Super-C：inject=1、disabled=0、ExternalObserve 持续调用。真实 LioFrame
  合成因子 seq 9501 产生 pplied=1, rows=16；重复发布只增加 duplicate，未二次
  更新。该证据是合成探针，不是真实视觉精度收益。
- 一次 Super 短 bag：LIO 256 帧，C 仅 4 个快照且全部 future_snapshot，因此
  published=0/applied=0；另一次 super_vio：LIO 251、VIO processed=17，
  no_pose/no_points/bad_image 均为 0。

### 阻塞与诚实边界

- FL2 C 节点可编译，但在当前工作树首帧 VoxelMapManager::StateEstimation
  的 invalid-free 处崩溃，早于 C 因子 hook；host_enabled=false 也可复现。
  D 原样 main 的临时对照可跑到后段，链接库/编译宏/参数 dump 基本一致。
  因此 l2_c 真实因子消费尚未验证，矩阵必须标 blocked，不能用 D 基线代替。
- FL2 更新器首版为 deferred post-LIO、pose-6 only：只写 rot/pos、19×19 协方差
  与 IMU 前向链种子，不重写当前地图，不改速度/bias/重力/曝光。
- 四组脚本输出 summary/manifest、节点退出状态、配置哈希和代码 HEAD；缺失计数为
  null。published/applied 不等于精度改善，本轮不做未对齐 ATE 排名。
