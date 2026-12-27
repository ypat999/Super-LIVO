# Solution C 实现计划:独立高精度单目直接法 VIO(DSO/DM-VIO 风格,Ceres 后端)

## Context

Super-LIVO 仓库现有 A 方案(FAST/LK + LiDAR 深度重投影 + ESIKF)与 B 方案(Patch 前端 + MSCKF + 统一 ESIKF),两者都依赖 Super-LIO 的地图深度与位姿。`solution_c_high_precision_vio/gpt_solution_c.md` 提出的 C 方案目标是:**构建一套只消费相机+IMU、自身具有较强 VO 能力的独立 VIO(DSO/DM-VIO 风格直接法),用高精度视觉惯性轨迹替代对 LIO 地图深度的依赖**;与 Super-LIO 的融合层明确留到 v2。

用户已确认:v1 范围 = 仅独立 VIO;后端优化器 = Ceres Solver。

## 已验证环境事实

- ROS2 Humble / Ubuntu 22.04 / C++17 / ament_cmake;开发机 14 核 x86,部署目标 RK3588S(4×A55)。
- **Ceres 已装 2.0.0**(jammy libceres-dev):只有 `LocalParameterization`,无 `Manifold`(2.1+)→ 需 `ceres_compat.hpp` 双 API 适配。
- 数据链路:`/left_camera/image`(10Hz,1280×1024,scale 0.5 → 640×512)、`/livox/imu`(200Hz)、`img_time_offset: 0.1`。
- 可复用:`common/super_livo_common`(calibration_source.hpp 标定加载、latency_timer、latest_sample_buffer);B 的 app/pipeline 分层模式(`visual_b_app.cpp`、`visual_pipeline.hpp`)作为架构模板。
- 评测:仓库有 `tools/traj_compare.py`(TUM 格式);evo 需临时安装。
- 许可:不复制 basalt(BSD-3)/SVO(研究许可)/DM-VIO(GPL-3) 代码,原创实现;C 不链 super_lio → package.xml 可标 MIT。

## 新包结构

`solution_c_high_precision_vio/super_livo_visual_c/`(与 B 同构:ROS 无关核心库 + 薄 app 入口)

```
PKG/
├── CMakeLists.txt / package.xml(license: MIT)
├── config/visual_c_params.yaml / launch/run_c.launch.py
├── include/super_livo_visual_c/ + src/  (一一对应)
└── tests/  (ament_add_gtest)
```

### 模块与文件清单

**基础层**
- `types.hpp` — Frame(stamp=真实时刻=header+offset、金字塔、梯度、仿射 a/b)、ImuSample、KeyframeId/LandmarkId
- `camera/pinhole` — 0.5 尺度上一次建 rectify map;unproject/project;先去畸变再直接法(与 B 同口径)
- `trajectory/tum_writer` — TUM 落盘(t x y z qx qy qz qw)

**前端(DSO 风格直接法)**
- `frontend/pyramid` — 4 层灰度金字塔 + Scharr 梯度 + 双线性采样器(每滑窗 KF 常驻一份,~1.7MB/KF)
- `frontend/point_selector` — 32×32 栅格取最大梯度点,稀疏化;每点存 8+1 采样图案(半径 3)host 灰度/梯度
- `frontend/direct_tracker` — 粗到细光度对齐(自写 GN,不进 Ceres):每 host 点逆深度投影→8 点 SSD,联合估计 SE3 增量+当前帧 affine(a,b);输出内点数/光度误差/光流供 KF 判据
- `frontend/klt_assist` — 可选 KLT(默认关),仅用于跟踪健康度门控与初始化 essential 匹配,不产生 BA 残差

**关键帧与地图**
- `keyframe/keyframe_selector` — DSO 判据:光流>25px 或 旋转>6°;可见比例<0.6 强制;|a-1|>0.35 持续 3 帧强制
- `map/landmark` + `map/landmark_manager` — 逆深度地标(host 系 bearing + ρ),状态机 candidate→active→mature→outlier;KF 立体初始化逆深度;host 被边缘化时换锚(重投影到窗口次新观测帧重算 ρ)

**IMU**
- `imu/imu_buffer` — 真实时间域环形缓冲、截取、线性插值
- `imu/preintegration` — 自实现 Forster/DSO 口径 D-l 预积分:ΔR/Δv/Δp + 5 个 bias 一阶雅可比 + 9×9 噪声协方差

**后端(Ceres 固定滑窗,默认 8 KF)**
- `backend/ceres_compat` — 2.0/2.1+ API shim
- `backend/se3_parameterization` — SE3 7 维块 [q,t] 体扰动 6 维切空间 + 重力 2 自由度方向参数化(模长固定)
- `backend/photometric_factor` — 解析雅可比(SizedCostFunction):8 行残差 `r_k = I_t(u_t+Δ_k) − (a_t·I_h(u_h+Δ_k) + b_t)`;雅可比链 ∂r/∂u_t→∂u/∂p_t→∂p_t/∂δξ(t,h)→∂ρ/∂(a,b) 全手写,与前端 GN 共享;HuberLoss(10)
- `backend/imu_factor` — 解析 15 行残差(旋转/速度/平移/零偏游走),Σ 白化 LLT;|Δb| 超阈值重线性化
- `backend/affine_prior` — (a,b) 弱先验;首帧 affine 固定 (1,0)
- `backend/marginalization` — Schur 边缘化→先验因子 `r = L·(x⊖x0)`,H_mm 阻尼+特征值截断;简化版 delayed marginalization(前 8 KF 不边缘化,保尺度收敛)
- `backend/sliding_window` — 组装 Problem(增量 Add/出窗 Remove):DENSE_SCHUR、8 迭代、num_threads 可配置;首 KF pose 固定(gauge);重力对齐成功后规范固定

**初始化**
- `init/visual_bootstrap` — 静止检测(陀螺门控)→ KLT+findEssentialMat(RANSAC)→ recoverPose → 单位尺度三角化首批地标
- `init/vio_aligner` — ①陀螺零偏:3 维 GN 最小化预积分旋转 vs 视觉旋转差;②尺度/重力/速度:Forster 闭式线性对齐 [s,g,v₀..v_m],≥3 对 KF 满秩 SVD;重力模长校验 9.7946±5%,失败则延后

**流水线与 App**
- `pipeline/visual_c_pipeline` — 镜像 B 的 VisualPipeline:submitImage/submitImu 入队→单工作线程串行→回调输出;ParamSource 抽象
- `src/app/visual_c_app.cpp` — 订阅 image(+offset)/imu;复用 calibration_source.hpp 的 CalibrationOverlayParamSource;发布 `super_livo_visual_c/odom`(nav_msgs/Odometry)、`path`、TF world→imu;退出同步落 TUM(照抄 B 的 shutdown 钩子+main 兜底模式)

## 参数文件 `visual_c_params.yaml`(仓库 `/**: ros__parameters:` + `super_livo_visual:` 约定)

话题/时间(image_topic、imu_topic、img_time_offset: 0.1)、相机(scale 0.5 后内参+畸变,同 B 值)、`calib.T_imu_cam` 外参、IMU 噪声(gyro 0.001/acc 0.01/bias 1e-5/1e-4,gravity_norm 9.7946)、前端(pyramid_levels 4、max_active_points 1200、pattern_radius 3、outlier_photo_thresh 12)、KF 判据、后端(window_size 8、huber 10、max_iterations 8、num_threads 4、relin_bias_threshold 0.002)、初始化(still_gyro_thresh 0.05、delay_marg_kfs 8)、输出(tum_save_dir)、`eva.timer`。

## 关键实现细节

- **SE3 Plus(体扰动)**:`R'=R·Exp(δθ)`,`p'=p+R·δp`;残差雅可比在因子内按此定义推导,数值校验兜底。
- **光度雅可比链**:`∂r/∂u_t = ∇I_t`;`∂u/∂p_t` 针孔标准式;`∂p_t/∂δθ = R_th·[p_h]_×`、`∂p_t/∂δp = −R_th`(target),host 侧经 `T_th=T_w_t⁻¹·T_w_h` 反号链;`∂p_t/∂ρ = −R_th·e/ρ²`。
- **Ceres 全解析雅可比**(光度/IMU/先验均为 SizedCostFunction):与前端 GN 共享代码、避免 autodiff 展开、RK3588S 算力紧。开发期每因子配 autodiff 对照版仅用于 gtest 数值校验。
- **线性求解器**:DENSE_SCHUR(Schur 后稠密块 ~150 维);Ceres 2.0 API。
- **边缘化**:出窗时对所有触及待删变量的因子 linearize→Schur→存 (x0_keep, H', b')→先验因子;候选点随 Schur 折入先验。

## CMake/package.xml

镜像 B 的 CMakeLists(ament 安装/导出约定、RUNTIME DESTINATION lib/${PROJECT_NAME}),新增 `find_package(Ceres REQUIRED)` + `Ceres::ceres`;package.xml deps: rclcpp/sensor_msgs/nav_msgs/geometry_msgs/tf2_ros/cv_bridge/eigen/libopencv-dev/libceres-dev/super_livo_common + test_depend ament_cmake_gtest;`<license>MIT</license>`。

## 实现顺序(里程碑,各自可独立验证)

构建命令(WSL 内):`wsl -d Ubuntu-22.04 -- bash -c "cd /home/ywj/git/Super-LIVO && source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select super_livo_visual_c --cmake-args -DCMAKE_BUILD_TYPE=Release"`

1. **M1 标定与数据管线** — 包骨架、pinhole、pyramid、imu_buffer、pipeline 骨架、app 订阅/发布/TUM。验证:gtest test_camera(project/unproject 往返<1e-6px)、test_pyramid;bag 回放日志验证 img_time_offset 后 IMU 覆盖图像时刻;恒等轨迹 TUM 落盘。
2. **M2 纯视觉 VO + 滑窗光度 BA(无 IMU/边缘化)** — point_selector、direct_tracker、landmark、keyframe_selector、sliding_window(仅光度)、visual_bootstrap。验证:test_direct_tracker(合成 SE3 摄动)、雅可比数值差分;bag→TUM,与 lio/odom 做 Umeyama 尺度对齐 APE + RPE 旋转分量。
3. **M3 IMU 预积分(独立)** — gtest:vs 1kHz 暴力积分(<1e-4)、bias 雅可比数值校验、Σ Monte-Carlo(<20%)、SE3 Exp/Log 往返。
4. **M4 初始化 + 完整 VIO(边缘化暂缓)** — vio_aligner、imu_factor、全状态 BA。验证:test_init_aligner(合成 s/g/v/bg 恢复:s<2%、重力<1°);bag 回放米制尺度(VIO/LIO 位移比 1±5%)、APE vs 官方轨迹。
5. **M5 边缘化** — marginalization、换锚、简化 delayed marginalization。验证:test_marginalization(全批 vs 边缘化后 keep 解一致<1e-8);bag 回放边缘化事件无跳变。
6. **M6 鲁棒性调优 + RK3588S 预算** — 外点/曝光鲁棒化、线程/点预算参数化。验证:全量 bag 三遍统计,evo APE/RPE 两口径;RK3588S 画像目标:跟踪≤20ms、KF BA≤200ms、边缘化≤30ms。

## 主要风险与对策

1. 10Hz 图像率:粗到细+IMU 旋转外推初值(初始化前纯陀螺兜底);KF 间隔保守;文档已建议升级 20-30Hz。
2. 尺度可观测性:对齐前激励检测+重力模长校验失败延后;评测按 RPE 局部口径。
3. 自动曝光无光度标定:仅 affine 模型;鲁棒 a,b 初值+曝光强制落锚;留 photometric_calibration 接口。
4. Ceres 2.0:ceres_compat 双 API,禁用 2.1+ 特性。
5. Gauge 自由度:首帧 pose + 首帧 affine + 对齐后重力固定,三者齐备防病态。
6. 先验不一致:v1 简化策略 + delayed marginalization(前 8 KF),完整版留 v2。
7. 许可:仅算法概念级参考 third_party,不复制代码。

## 验证总纲

- **构建+链接检查**:colcon build Release + `ldd ... | grep 'not found'`。
- **单元测试**:`colcon test --packages-select super_livo_visual_c && colcon test-result --verbose`,覆盖 test_se3/test_camera/test_preintegration/test_inverse_depth/test_photometric_factor/test_imu_factor/test_marginalization/test_init_aligner。
- **bag 回放**:`ros2 launch super_livo_visual_c run_c.launch.py` + `ros2 bag play <Retail_Street bag>`;产物 `/home/ywj/slam_data/output/visual_c/odom.tum`。
- **评测**:evo 需先安装(`pip install evo`);`evo_ape tum <ref>.tum odom.tum -va --align --t_max_diff 0.05` + `evo_rpe`;轻量对照 `python3 tools/traj_compare.py`;判收:米制尺度偏差 <5%,RPE 旋转中位 < LIO 的 2 倍,多遍重跑方差可接受。

## 关键参考文件(实现时对照)

- `solution_b_tight_coupled/super_livo_visual_b/src/app/visual_b_app.cpp` — app/参数/订阅/标定 overlay/退出落盘模板
- `solution_b_tight_coupled/super_livo_visual_b/include/super_livo_visual_b/pipeline/visual_pipeline.hpp` — pipeline 架构模板
- `common/super_livo_common/include/super_livo_common/calibration_source.hpp` — 标定加载复用
- `solution_b_tight_coupled/super_livo_visual_b/config/visual_b_params.yaml` — 参数命名约定
- `solution_b_tight_coupled/super_livo_visual_b/CMakeLists.txt` — ament 约定模板
- `solution_c_high_precision_vio/gpt_solution_c.md` — 方案设计文档
