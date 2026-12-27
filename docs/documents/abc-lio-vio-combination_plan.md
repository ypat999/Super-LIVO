# Super-LIO × A/B/C 图像管线分组组合实施计划

## 1. 调研结论与本轮边界

用户已确认：

- 图像范围：**A/B/C 三套图像管线都接入**，不是只接 FL2 自己的 VIO。
- 验收深度：**编译/单测 + 同一短 bag 的分组冒烟**，不做长序列精度排名。
- 视觉回注：本轮分组运行**开启真实因子回注 Super-LIO**，但仍逐项记录 published/applied/rejected/stale；不把“注入成功”解释为精度收益。
- 代码隔离：适配代码只写在 `solution_d_fastlivo2`，不修改 A/B/C、Super-LIO 主程序或其配置。

现有 D 目录已经具备：

- `fast_livo_split_msgs/LioFrame`、`VisualFactor`，以及 T_wi/T_wl、外参、时间和质量字段。
- `super_livo_split_bridge`：通过 `onLioOutput` 输出 Super-LIO 位姿/世界云/退化信息，并通过 `ExternalObserve` 消费 6D 位姿和 m 维重投影因子；默认 `split.inject=false`。
- `visual_factor_adapters`：已有 A 的“两路 odom 配对”导出器、B/C 独立 pipeline 宿主及转换代码。
- `compose.launch.py`、`run_split_bag.sh`、`summarize_run.py` 和既有测试。

现存缺口：

1. A 的 D 侧导出器依赖另一个 A 主 app 发布 corrected odom，尚未直接复用 A pipeline 的 `takeCorrection()`；启动 A 主 app 又会与 D 的 Super-LIO 桥重复运行 LIO。
2. B 宿主没有消费 `body_cloud`，而 B 的深度关联/视觉约束需要逐帧 body/world 点云；其 `/lio/degeneracy` 订阅 QoS 也与 Super-LIO 的 best-effort 发布端不一致。
3. C 当前固定发布 `body_frame=imu`、`T_bc=T_ic`，而 Super-LIO 桥默认且本轮使用 `state_pose_is=lidar`。直接注入会把 `T_wl` 当 `T_wi`，存在杆臂错误。
4. 现有 compose 将 FL2 的跨时钟域大偏移统一写给 A/B/C；Super-LIO 同时钟域场景不能沿用该值。
5. 缺少一键分组矩阵、每组独立 manifest/统计汇总，以及“只跑图像组合时关闭 FL2 VIO”的开关。

本轮主测试矩阵：

| 组别 | LIO 宿主 | 图像前端 | 因子路径 | Super-LIO 回注 |
| --- | --- | --- | --- | --- |
| S0 | Super-LIO | 无 | 无 | 关闭，作为同包基线 |
| SA | Super-LIO | A pipeline | `takeCorrection` → 6D delta | 开启 |
| SB | Super-LIO | B pipeline | 固定世界点 + 像素 → m 维重投影 | 开启 |
| SC | Super-LIO | C pipeline | host rays → 世界点，并显式转成 LiDAR 口径 | 开启 |

保留 FL2 LIO + A/B/C 的 factor-only 对照能力；FL2 宿主暂不支持通用因子 ESKF 回注。`lio_source=fl2/ros` 且 `inject=true` 时启动前明确报错，避免产生“已注入 FL2”的误解。

## 2. 修改文件与模块

均在 `solution_d_fastlivo2` 内：

- `ws_src/visual_factor_adapters/CMakeLists.txt`
  - 增加 A 源码直接编译和 `a_pipeline_factor_exporter` 目标；继续复用未修改的 A 源文件，不链接/启动第二个 Super-LIO。
  - 增加必要的 PCL/OpenCV/cv_bridge 依赖与 `VFA_HAS_A` 编译宏。
- `ws_src/visual_factor_adapters/include/visual_factor_adapters/adapters.hpp`
  - 增加 C 的 IMU→LiDAR 外参等价转换声明；保留现有 `fromHostRays` 的 IMU 行为，避免破坏既有调用和测试。
  - 如有必要，增加 A correction 的 source/sequence 明确标记。
- `ws_src/visual_factor_adapters/src/adapters.cpp`
  - 实现 C 的 LiDAR 口径转换：`T_wl=T_wi*T_il`、`T_lc=T_il^-1*T_ic`，并保证同一射线的世界点不变。
- 新增 `ws_src/visual_factor_adapters/src/lio_frame_input.hpp`（或同名公共辅助头）
  - 统一处理 LioFrame 的 T_wl/T_wi、图像、IMU、frame 内 body/world cloud、Super-LIO dense body topic、退化信息和计数。
  - 仅抽取 B/C 真正共用的部分，不做大规模重构。
- 新增 `ws_src/visual_factor_adapters/src/a_pipeline_factor_exporter.cpp`
  - D 侧独立 A pipeline 宿主；映射 A YAML 中视觉定位、KLT、深度关联、重投影、门控和更新参数。
  - 强制 `runtime_mode=visual-debug`、`visual_localization_enabled=true`、`eskf_inject_enabled=true`、`color_output_enabled=false`，关闭 PCD/分片/图像保存等着色附属工作。
  - 定时调用 `takeCorrection()`，转换并发布 6D 因子，统计 no_correction/published/invalid。
- `ws_src/visual_factor_adapters/src/b_factor_exporter.cpp`
  - 接入统一 body/world 输入；修复退化话题 QoS；图像仍提交原始 header，由 B pipeline 内部只加一次偏移。
  - 回放时显式关闭 B 的自动时钟对齐，防止覆盖实测偏移。
- `ws_src/visual_factor_adapters/src/c_factor_exporter.cpp`
  - 使用同一套 fast calib + `T_il` 得到并校验 `T_ic`；提交图像偏移的路径保持只加一次。
  - 因子统一转换为 `body_frame=lidar`、`T_bc=T_lc` 后发布；保留 C 独立 VIO 的尺度/深度有效性检查。
- `ws_src/visual_factor_adapters/tests/test_adapters.cpp`
  - 增加 A correction 字段/信息矩阵测试。
  - 增加 C 的非单位 `T_il/T_ic` 杆臂等价测试：IMU 与 LiDAR 两种表达生成的世界点、像素观测一致。
  - 增加 body cloud/时间戳选择和非法外参拒绝测试（放在现有测试或新增小型测试目标）。
- `config/split_example.yaml`
  - 增加 `split.visual_img_time_offset`、body cloud topic、A 导出器默认参数及显式 gate 配置；保留现有 FL2 大偏移配置。
- `launch/compose.launch.py`
  - 增加 `visual:=a_pipeline`，保留现有 `visual:=a`（odom-delta 兼容入口）以及 `b/c`。
  - 增加 `enable_fl2_vio`，Super-LIO + A/B/C 分组时可关闭不必要的 FL2 VIO，减少 CPU/内存争抢。
  - 将 `fl2_img_time_offset` 与 `visual_img_time_offset` 分离；根据 LIO 来源给出安全默认值，所有实际值写入 ROS 参数和 manifest。
  - 只有 `lio_source=superlio` 时允许 `inject=true`；`only_source` 按 A/B/C 自动设置或由脚本显式传入。
- 新增 `scripts/run_abc_groups.sh`
  - 串行运行 S0/SA/SB/SC，独立 `ROS_DOMAIN_ID`、输出目录和日志；只清理本脚本启动的 PID，不使用全局 `pkill`，不清理 `/dev/shm`。
  - 默认使用已有 `banner4_one_ros2`、QoS override、受限 CPU 和短回放窗口；支持 `BAG/OUT/PLAY_SECONDS/RATE/ROS_DOMAIN_ID/GROUPS` 覆盖。
  - 每组记录拓扑、代码版本、参数/标定哈希、偏移、外参、map/body source、inject、因子 trace 和退出码。
- `scripts/summarize_run.py`
  - 识别 `[a-pipeline]` 等新日志标记，补充 body/image/odom 接收、A correction、C no_history/conversion 和桥 filtered/duplicate 等字段。
  - 生成分组 `summary.json/md`；零产出明确区分“上游无有效视觉样本”和“适配器故障”。
- `README.md`
  - 更新组合选择、时钟约定、支持矩阵和已知限制：cloud-proxy/filtered world cloud 不等于完整地图；C 的单目尺度未通过 VIO 对齐时不能产生有效因子；真实 applied 不等于精度改善。

不修改 `third_party/FAST-LIVO2-ROS2`，除非构建验证暴露现有拆分接口的阻塞问题；若确需修改，先停止并单独说明，不把它混入本轮适配。

## 3. 实施顺序

1. **冻结现场**
   - 重新读取将要编辑的 D 文件，保留其他并行任务的最新改动。
   - 记录现有 D 四个包的构建/测试基线和当前工作区差异；不回滚任何既有未提交修改。
2. **先做坐标/时间与 A/B/C 输入适配**
   - 完成公共输入辅助、C 外参转换和单元测试。
   - 明确图像时间规则：
     - Super-LIO 与图像同钟：A/B/C 使用 `visual_img_time_offset≈+0.1 s`（以实际 bag 标定为准）。
     - FL2 LIO 跨时钟域：视觉 pipeline 使用与 FL2 相同的时钟域修正，使其查询时刻对齐 `frame.image_time`，不能机械沿用 `+0.1`。
     - A/B 提交原始图像 header，由各自 pipeline 内部加偏移；C 维持当前“提交前加一次”的实现，并在日志/manifest 记录，禁止重复相加。
3. **接入 A 直接 correction**
   - 编译 D 侧 A 宿主，先验证无图像/无 LIO 时不崩溃，再验证真实 bag 中 `takeCorrection` 的消费与发布。
4. **补齐 B/C 并逐目标构建**
   - B 验证 frame/body/world/IMU/image 计数和 snapshot→factor。
   - C 验证 T_ic/T_il 与历史位姿插值，只有 metric depth/scale 有效才发布。
5. **完善 compose 与分组脚本**
   - 用 launch 参数打印或 dry-run 检查每组实际节点、topic、offset、inject 和 `only_source`。
   - 确保 S0 不启动视觉 exporter；SA/SB/SC 不启动 FL2 VIO；同一时间只跑一个 SLAM 组。
6. **构建和回归**
   - Release 构建 `fast_livo_split_msgs/fast_livo_split/visual_factor_adapters/super_livo_split_bridge`。
   - 运行 `test_split_types`、`test_visual_adapters`、`test_esKF_pose_adapter`、`test_eskf_update_direction`。
   - 对 A/B/C 源文件不做格式化或改写；若并行接口变化导致编译失败，记录精确阻塞，不擅自修改其他方案。
7. **短 bag 分组冒烟**
   - 先跑 S0，再串行跑 SA/SB/SC；统一从 bag 起点回放，并使用 `replay_qos.yaml`。
   - 每组保存节点/播放日志、桥 `factor_trace.csv`、轨迹（若有）、manifest 和 summary。
   - 启动慢或首帧延迟时不以“短日志无输出”直接判失败；结合首条传感器、首个 frame、首个图像和 playback 日志判断。
   - 若某路真实视觉算法没有产生有效快照，记录为 `upstream_no_valid_factor`，不得用合成因子冒充真实 bag 结果；合成注入只用于单元/故障门控测试。
8. **结果审查与交付**
   - 汇总每组 `frames/body/images/published/applied/rejected/stale/duplicate` 和退出原因。
   - 检查 `git diff --name-only`，确保只有上述 D 文件和本计划；不提交、不暂存其他实验改动。
   - 明确哪些组达到“真实因子已回注”，哪些仅达到“链路启动/转换通过”，以及是否存在时钟、地图能力或跟踪失败限制。

## 4. 验证与通过判据

### 必须通过

- 四个 D 包 Release 构建成功，新增/既有相关测试全部通过。
- C 的杆臂等价数值误差低于测试容差；非法/缺失 `T_il` 不会静默默认成错误外参。
- A 发布的 delta 与 `takeCorrection` 原值一致，`body_frame=lidar`、信息矩阵来自 A 配置。
- B 的 body/world 输入和图像时间戳只消费一次，退化订阅 QoS 与发布端兼容。
- 分组脚本只清理自身 PID，重复执行不会复用旧 trace 或旧 manifest。
- 每组 manifest 能回答：LIO 来源、图像来源、是否注入、factor source、图像偏移、T_il/T_lc/T_ic 来源、配置/代码版本、map/body 输入能力。

### 真实 bag 冒烟判据

- 节点无参数/链接/外参错误；Super-LIO 有连续 LioFrame，A/B/C 有图像输入。
- 至少记录到各上游实际产生的 snapshot/correction 数量；任何零产出都有明确分类和日志证据。
- 对确实发布到桥的真实因子，桥给出 applied/rejected/stale 的明确计数；无 NaN、无轨迹中断、无崩溃。
- 若某路因 A 门控、C 未完成 VIO 尺度对齐或 B 时延过大而 applied=0，不通过调参伪造“成功”，而是标记该路为“适配链路已验证，真实有效回注未复现”。

## 5. 执行结果（2026-12-06）

**状态：实现与短包链路验证完成；真实注入的数值安全性/精度未验收。**

- 四个 D 包 Release 构建通过；`test_split_types`、`test_visual_adapters`、
  `test_esKF_pose_adapter`、`test_eskf_update_direction` 全部通过。
- 新增/修正：A 直接 correction 宿主、C 的 `T_wi/T_ic → T_wl/T_lc` 等价转换、
  Super-LIO 实际 `lio.extrinsic.lidar_imu` 读取、B 世界云/QoS/统计、
  launch 时钟与配置分离、分组脚本和 summary 字段。
- 最终 `banner4_one_ros2` 全分辨率口径短包结果：
  - SA：published=154、applied=134、rejected=0、stale=5。
  - SB：published=462、applied=184、rejected=12、stale=152。
  - SC：published=3、applied=0、rejected=1、stale=2；C 自身跟踪/尺度质量不足，
    拒绝原因为有效观测不足、大残差/后方点，而非缺少 T_il。
  - 三组均无 NaN/non-finite 日志；A/B 出现 Guard 跳变，必须用同配置注入关闭
    对照和轨迹分析进一步判断，不能把 applied 解释为安全或精度收益。
- 证据：`/home/ywj/slam_data/output/abc-combination/final_{sa,sb,sc}` 与
  `FINAL_GROUPS.md`；最终 S0 使用同一 `lio_move` 配置补跑。
- 调试期发现并纠正：frame topic 未透传、OpenCV 标定 YAML 格式、A `update.enable`
  默认关闭、banner4 大时钟偏移、full-resolution 内参被二次乘 0.5。早期
  `20261206_sa*`/`sb1`/`sc1` 仅保留为调试记录，不作为最终口径。
- 未修改 A/B/C/Super-LIO 源文件；未做长序列、完整 bag、多跑统计或精度排名。

## 6. 风险与处理

- **A 参数映射不完整**：只映射视觉定位所需参数，并启动时打印关键值；与 A app 的同名 YAML 逐项对照。彩色参数不映射、不运行，避免误以为是完整 A 彩色系统。
- **并行任务修改 A/B/C 公共接口**：D 直接编译当前未修改源文件；构建失败时保留错误与版本边界，不覆盖并行改动。
- **Super-LIO body cloud 与 frame 不同步**：body 按自身 stamp 独立提交，不做跨时刻钳制；统计最近时间差，缺失时明确降级，不用世界云冒充全量 body。
- **C 的历史位姿不足或时间戳过旧**：继续禁止边界外插值；旧射线跳过或整帧拒绝并计数，不钳制到最新位姿。
- **真实因子迟到**：沿用现有 0.2 s 新鲜度和 sequence 去重；记录 stale，不为了提高 applied 数放宽到可能导致发散的窗口。
- **CPU/内存竞争**：串行分组、关闭无关 FL2 VIO/PCD/彩色输出、限制并行编译和 CPU；若机器上已有其他重任务，先等待或记录资源限制，不终止他人进程。
- **结果被误读为精度结论**：summary 和最终回复只对链路、坐标/时间正确性和注入门控负责；轨迹长度/ATE 在无真值、未完成整包和多跑重复时不作为算法排名。
