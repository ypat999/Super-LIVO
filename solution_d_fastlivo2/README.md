# solution_d_fastlivo2 — FAST-LIVO2 对照臂与 LIO/VIO 组合层

算法源码和本机部署配置位于 `third_party/FAST-LIVO2-ROS2`；本目录保留拆分节点、
消息/适配库、Super-LIO 桥、组合 launch 和对比实验入口。旧 `config/`、`launch/`、
`scripts/` 路径以符号链接转发到 fork，原有命令仍可使用。

## 拆分版快速开始

```bash
cd /home/ywj/git/Super-LIVO
source /opt/ros/humble/setup.bash
source "$HOME/git/Super-LIVO/build/fastlivo2_ws/install/setup.bash"  # 或包含 livox/vikit 的工作区

# 先构建 fast_livo
JOBS=2 bash third_party/FAST-LIVO2-ROS2/scripts/build_d.sh
source build/solution_d_fastlivo2_ws/install/setup.bash

# ws/src 不入库；为当前 clone 建立四个拆分包链接
for p in fast_livo_split_msgs fast_livo_split visual_factor_adapters super_livo_split_bridge; do
  ln -sfn "$PWD/solution_d_fastlivo2/ws_src/$p" \
          "build/solution_d_fastlivo2_ws/src/$p"
done

# 构建 super_livo_split_bridge 前还需 source Super-LIO 及其依赖工作区；
# 只构建 FL2/通用适配器时可从 --packages-select 中删除该包。
# 例如：source third_party/Super-LIO/install/setup.bash
cd build/solution_d_fastlivo2_ws
colcon build --packages-select fast_livo_split_msgs fast_livo_split \
  visual_factor_adapters super_livo_split_bridge \
  --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
cd "$OLDPWD"

# 真实 bag：必须按实际时钟域填写雷达钟-相机钟偏移
BAG=/path/to/bag IMG_TIME_OFFSET=-205899321.184253 \
  bash solution_d_fastlivo2/scripts/run_split_bag.sh 55
```

已验证（2026-12-06，banner4_one_ros2，2× 回放）：FL2 LIO 按原 LIVO 图像时刻
切包并发布 `/lio/fl2/frame`；FL2 VIO 接收图像、LioFrame 和时间戳旁路，完成光度
更新并创建视觉地图点。最后一次 35 s 回放（QoS override，输出目录
`/tmp/fl2_split_review_final`）日志中 LIO 序列号至 350，VIO processed=92，
no_points=0、bad_image=0、out_of_range=0；提前结束回放会截断计数，不应当作完整
bag 的总帧数。这是**链路冒烟**，不是精度结论。当前代理 VIO 使用 `cloud-proxy`：
消费逐帧点的世界坐标、法向和方差；`split.enable_fl2_plane_map=true` 时可增量维护
FL2 原生体素平面表，但默认关闭，且仍不等于迁移了 Super 的全部地图、半径和平面
不确定性，因此不自动等价于原单体 VIO。`lio_source=ros` 的组合 launch 已验证
参数读取与帧话题接线。Super-LIO 桥在同一 bag、相同 QoS override 下输出 694 个
统一帧，FL2 VIO processed=565，no_pose=16、no_points=0、bad_image=0
（`/tmp/fl2_super_vio_qos_check`）；这仍不是精度或视觉因子注入闭环验证。
若手动 `ros2 bag play` 不加 `config/replay_qos.yaml`，本轮曾出现 Super-LIO 正常
出帧而 VIO 收不到图像的情况；组合回放也应显式使用该 QoS 文件。

2026-12-06 的本轮复测还观察到：同一 bag、同一 domain 下，播放器首条雷达/IMU 消息
可能延迟约 40–90 s，IMU 初始化和首帧因此明显晚于播放器启动。短时间 `timeout`
可能在首帧前终止，得到 `lio_last_frame=0`，不能据此判定节点不工作。判断时应
同时看 `IMU Initials`、首个 `[split-lio] frame=` 和播放日志，并给足启动/回放
时间。延长后的 `/tmp/fl2_split_full_after_fix16` 仍有 LIO/VIO 输出
（最后 LIO frame=18、VIO processed=6，170 s 播放窗口结束），但这不是完整 bag
统计，也不是精度结论。此延迟未归因到 QoS 深度：200000/200 的独立 Python
IMU 订阅分别收到 3232/3239 条，Livox `CustomMsg` 订阅分别收到 361/375 帧
（首包约 4.7 s），因此没有修改 fork 的订阅深度。

故障隔离复测：真实 bag、VIO 从未启动时，LIO 在 30 s 内从 273 帧增至 456 帧；
另一轮在 VIO 运行中 `SIGKILL`，随后 15 s 内 LIO 从 130 增至 208。真实 VIO
重启后曾重新处理图像（`processed=1`），但样本很少。确定性合成测试使用
`run_fault_probe.py --with-images --normal-points` 和缩小的帧历史，得到
`stale=1`、`out_of_range=21`、`fresh_frame=1`、`recovered=1`，证明旧图不被
钳制到最新位姿且新图可恢复处理；合成点/图像不用于精度结论。

## 支持矩阵（第一版）

| 组合 | 数据入口 | 因子/状态回注 | 当前状态 |
| --- | --- | --- | --- |
| 原 FL2 单体 | 原传感器同步 | 原 19 维 ESKF + 完整体素地图 | 保留为数值基线 |
| FL2 LIO → FL2 VIO | `LioFrame` + 图像 | VIO 自身光度更新；LIO 状态由插值给定 | ROS 链路已跑通；cloud-proxy 降级 |
| 外部 ROS LIO → FL2 VIO | `/lio/odom`、`/lio/cloud_world`、`/lio/degeneracy` | 无完整平面/协方差 | `ros_lio_frame_adapter`；cloud-proxy/none |
| Super-LIO → 统一 LioFrame | `onLioOutput` 等进程内钩子 | 订阅统一 `VisualFactor`，按 sequence 去重并可选写入 ESKF | 实 bag 出帧并由 FL2 VIO 消费（694/565）；零/非零 6D 合成因子已实际注入且无 NaN；B 真实重投影因子本轮 `applied=205`、`rejected=11`、`stale=333`（trace 205/11/333），但新鲜度/时延和精度闭环仍需验证；默认关 |
| A → 统一因子 | 推荐 `visual:=a_pipeline`：D 侧直接复用未修改的 A `VisualPipeline`、统一帧/图像和 `takeCorrection()`；兼容 `visual:=a` 仍配对 A app odom | 6 维位姿 delta，`body_frame=lidar` | 直接宿主不启动第二个 Super-LIO；只运行视觉定位，不运行彩色地图。真实 bag 的 published/applied 以本轮分组报告为准；不改 A 源码 |
| B → 统一因子 | D 侧独立宿主复用未修改的 B `VisualPipeline`，订阅统一帧/图像/IMU/世界云 | m 维重投影因子，`body_frame=lidar` | 实 bag 曾产出并发布 507–665 个因子，桥收到 512/635；重复图像时间偏移已修复。B 异步处理落后于宿主当前时刻时会被 `stale` 拒绝；世界云输入和退化 QoS 已统一，不改 B app |
| C → 统一因子 | D 侧独立宿主复用未修改的 C `VisualCPipeline` 与因子回调 | 默认用宿主 LIO 世界云按观测像素查询米制 camera-z 深度，再由各观测 `host_stamp` 的 `T_wi/T_ic` 生成固定世界点；`body_frame=imu`，由宿主按实际 `T_il` 转换 | 必须收到帧携带的显式 `T_il`；深度 miss/历史缺口/未来快照均计数并 fail-closed，不要求 C 自身 `scale_valid`，也不静默回退未验证 VIO rho。`c.depth_source=vio_unverified` 仅用于显式诊断；不改 C 主算法 |

`pose_is` 只用于通用 ROS odom 适配器，必须按 `/lio/odom` 实际语义设置：
`imu`=T_wi、`lidar`=T_wl、`robo`=T_wr（再由 `extrinsic.T_robo_imu` 还原 T_wi）。
Super-LIO 进程内桥另用 `split.super_state_pose_is`。当前 Super-LIO 的 LIO
残差、地图更新和 `world_cloud` 都直接执行 `T_state*p_lidar`，因此本接口默认
`lidar`（即该状态在点云契约中按 `T_wl` 使用），并由公共转换生成
`T_wi=T_wl*T_il^-1`。`/lio/odom` 额外应用 `odom_robo`，不能用来重新定义这个
状态；`imu` 仅保留给确实输出 `T_wi` 且经过验证的 fork，并打印警告。
`T_il` 定义为 LiDAR→IMU
（`p_i=R_il p_l+t_il`），与 FL2 `extrinsic_R/extrinsic_T` 一致。
Super-LIO 桥优先读取实际 `lio.extrinsic.lidar_imu=[t,R]`；`split.T_il` 仅在该
参数不可用时作为后备。当前 `config/retail_lio.yaml` 的平移为
`[0.04165,0.02326,-0.0284]`，与 Retail 官方 `avia.yaml` 一致；不要沿用其他序列
或旧实验的外参副本。
视觉因子 schema v2/v3 显式携带 `body_frame`；宿主可按实际 `T_il` 在
imu/lidar 间等价转换。无法转换或外参无效时拒绝注入，不会静默施加错误杆臂。
`split.factor_time_mode=image`（默认）在因子曝光时刻的历史位姿上线性化，并用
`imageErrorFromHostPerturbation()` 将残差/Jacobian 传输到当前扫描尾宿主状态；
`host` 仅用于旧的“直接套到当前时刻”对照。当前 Super 的 `NavState.timestamp`
已与校正后的图像/扫描时刻同域（Retail 实测 `438.794` 对 raw image `438.699`
+0.1 s），不得再次扣除 `img_time_offset`。Super 桥与 C 桥使用同一规则；
`max_pose_gap_s` 限制插值空洞，查不到位姿时 fail-closed，不夹到最新帧。
彩色累积默认优先使用宿主的 dense body 点云：`lio_source:=superlio` 时
`rgb_dense_cloud_topic=auto` 展开为 `/lio/cloud_body_dense`。Super 的
`pc_full` 不经过 `lio.sensor.filter_rate` 抽样（Retail 配置为 3），而
`LioFrame.world_cloud` 来自抽样后的 `pc`；后者还受
`lio.sensor.enable_downsample=true`、`voxel_fliter_size=0.1` 的配准体素滤波
影响。dense 云只做输入距离/强度过滤，因此后者只作为 dense 未匹配时的回退。
dense 云按 `NavState.timestamp` 在 20 ms 内匹配；独立 RGB 节点会短暂
等待晚到的 dense 云，超时后回退，VIO 节点不阻塞视觉位姿更新。
`rgb_dense_cloud_topic:=` 可关闭 dense 订阅。FL2 的全量去畸变 body 云话题为
`/cloud_registered_body`；需要未降采样的彩色输出时应显式使用它，未匹配时仍会
回退到较稀疏的 `LioFrame.points`，日志以 `dense_used/dense_fallback` 区分。
`split.rgb_voxel_size` **默认和交付配置均为 `0`**：保留每次成功投影（包括跨帧
重复观测），不做世界体素合并或去重；仅当显式设为 `>0` 时才按体素合并。
这并不关闭 LIO 定位/配准内部的 `filter_size_surf`、voxel map 或输入抽样，
那些不是彩色 PCD 保存前的输出体素化。
`split.rgb_max_depth_m<=0` 取消远距离上限，但仍要求相机坐标 `z>0` 且像素
在图像内。Super 输入的 `lio.sensor.blind/maxrange/intensity_filter_en`
决定 `pc_full` 本身，若要连近距离/超远/低反射率点也保留，必须在回放参数中
另行覆盖；它们与 RGB 深度门限不是同一层过滤。
Super/FL2 proxy VIO 的 `split.rgb_geometry_pose` 默认 `lio`：每帧彩色点的
输出世界位置使用该扫描自己的 LIO 位姿，与原版 FL2 保留 `pcl_w_wait_pub`
的 LIO 世界坐标一致。对已有 `point_b` 的 body/dense 点，像素投影只使用
`T_il/T_cl`，不依赖 VIO 世界位姿；`T_wi_vio` 只影响输出 XYZ（以及仅提供
`point_w` 时反算 body 点的回退路径）。`vio` 是实验模式，会把图像时刻的
VIO 修正刚性应用到整圈扫描的输出世界位置；修正随帧变化时可能产生双表面。
Super/C 的 `GetCov()` 返回临时 float 矩阵，必须经
`materializeCovarianceDouble()` 立即转成拥有数据的 `MatrixXd`；不要用
`auto P = GetCov().cast<double>()` 保存引用已销毁临时对象的惰性表达式。

外部 LIO 的速度/bias/重力默认不复制到 FL2，
只有 `split.allow_external_full_state=true` 且字段确实匹配时才启用。
`split.use_external_covariance=true` 时，FL2 自身 19×19 P 可直接采用；
Super 的 18×18 P 或其降级 6×6 形式只取前 6×6 位姿块，经
`T_wi=T_wl*T_il^-1` 的误差状态 Jacobian 变换后写入 FL2。位姿与其余状态的
未知互协方差置零，但 FL2 自己的速度/曝光/bias/重力子块保留。FL2→FL2 完整状态
复制时还会传递有限且为正的 `inv_expo_time`。Super 桥的 `superlio-19` 消息会按
`p_wi=p_wl-R_wl t_il`、`v_wi=v_wl-ω_w×(R_wl t_il)` 转换速度原点，并按
`R_il` 转换 `bg/ba` 轴向；重力已是共同世界系。但其 `has_full_state=false`，
且只有 6×6 位姿协方差，因此 VIO 默认仍不复制这些值，也不会用零值覆盖自身曝光、
速度或 bias。只有后续补齐/明确允许非 pose 协方差并显式开启完整状态时，才会使用
它们。逐点 `body_covariance` 是 LiDAR 系
测距/角度噪声；`plane_residual_var` 是邻域平面拟合的 `Σd²/N`（m²），不是同一
物理量，当前只传递留作平面质量实验，不叠加到测距噪声。`split.normal_source`
支持 `super`、`pca_missing`、`pca_all`；后两者只在同一批导出点上替换法向，
不改变点坐标、数量或协方差。`split.enable_fl2_plane_map=true` 时还会增量更新
FL2 原生体素平面表，但这不等于已迁移 Super 的全部地图/半径/平面不确定性。
P 缺失、非有限、
严重不对称或位姿块非正定时不采用；此时位姿 6×6 回退到 `0.01I` 先验，
有限的非位姿子块仍保留，不会把整份 19×19 P 重置成 `0.01I`。
Super/C 桥按 `NavState.timestamp` 与雷达观测结束时间共同索引同一帧 P，
允许 20 ms 内的有界最近匹配；运行日志会报告可用/缺失计数。
外部 LIO 模式每帧以插值 `T_wi` 作为视觉线性化锚点，因此不等价于 FL2 的 IMU
连续传播。诊断时可设 `split.vio_pose_update_en=false`：仍执行视觉跟踪、稀疏
地图维护和 RGB 累积，但在 `processFrame()` 前后恢复同一 LIO 锚点，并停止发布
VIO 位姿因子；该模式用于区分“几何/着色问题”和“视觉位姿更新问题”，不是新的
定位算法。

统一话题：默认 `/lio/fl2/frame`（`fast_livo_split_msgs/LioFrame`）、
`/lio/visual_factor`（`VisualFactor`）。FL2 LIO 不再订阅第二份原始图像；
独立的 `fl2_image_time_relay` 只转发图像 header + `img_time_offset`，不做解码，
因此 VIO 停止不会中断 LIO 的图像切包。`fl2_vio_node` 仅在
`split.publish_image_time:=true` 时才另行转发时间（默认 false，避免与中继重复）。
`frame_topic`/`image_time_topic` 可通过 launch 参数配置。
消息带 `schema_version`；`map_mode=none|cloud-proxy|point-vars|full-voxel`。
跨 LIO 的 18/19 维状态不能直接复制。

回放 6.4 GiB 图像 bag 时，脚本默认使用 `config/replay_qos.yaml`：
LiDAR/IMU 保持 `reliable`（FL2 订阅请求 reliable），图像设为 `best_effort`、
浅队列。可用 `QOS=/path/to/qos.yaml` 覆盖；设 `QOS=` 则不使用 override。
不要把 LiDAR/IMU 改成 best-effort，否则 reliable 订阅会出现
“incompatible QoS” 且收不到数据。

组合入口（先按上文 source ROS、fastlivo2_ws 和 D 工作区）：

```bash
# FL2 LIO + FL2 降级 VIO
ros2 launch "$PWD/solution_d_fastlivo2/launch/compose.launch.py" \
  lio_source:=fl2 img_time_offset:=-205899321.184253

# 外部已有 LIO：/lio/odom + 世界点云 -> 统一帧 -> FL2 VIO
ros2 launch "$PWD/solution_d_fastlivo2/launch/compose.launch.py" \
  lio_source:=ros frame_topic:=/lio/external/frame

# Super-LIO 进程内桥（需 source Super-LIO 及其依赖工作区）
# 注意：split_example.yaml 默认 frame_topic=/lio/fl2/frame；这里显式使用
# /lio/superlio/frame，避免与其他 FL2 LIO 生产者同名。
ros2 launch "$PWD/solution_d_fastlivo2/launch/compose.launch.py" \
  lio_source:=superlio frame_topic:=/lio/superlio/frame \
  super_lio_params_file:=/path/to/super_lio.yaml
```

`split.inject` 默认 `false`；打开前必须确认因子 `body_frame`、时间域、外参和
信息矩阵口径。Super-LIO 与 FL2 通用宿主均支持 `inject:=true`（FL2 也接受
`fl2_b_inject:=true`）；`lio_source=ros` 没有外部 ESKF 回注实现。桥按
`(source, sequence)` 对已处理因子去重；schema/坐标系错误、
过期和数值/更新拒绝只判定并记录一次，重复回调计入 `duplicate`。时间戳超前于
宿主的因子暂不消费，等待 LIO 时间追上后重试。可用
`split.only_source/min_sequence/max_sequence` 限制实验来源，并用
`split.factor_trace_csv` 记录每次 `applied/rejected/stale/frame_mismatch/bad_schema/unsupported_kind`
（`duplicate` 只进 stats，不重复写 trace）。
B 导出器提交原始图像 header，因为 B pipeline 内部会加一次
`super_livo_visual.img_time_offset`；重复相加会让位姿查询落到错误时刻。
`compose.launch.py` 的 `visual:=a_pipeline|a|b|c` 可启动对应 D 侧导出器，但不会
修改 A/B/C 主 app；`a_pipeline`/B/C 自身包含视觉 pipeline，只有兼容入口 `a`
还需单独运行 A 主 app。`superlio` 组合默认用 `super_world_cloud:=true` 打开
`lio.output.map`，否则 `onLioOutput` 没有世界云。当前不宣称跨宿主闭环精度等价
于原方案。

### Super-LIO × A/B/C 分组冒烟

```bash
BAG=/path/to/bag PLAY_SECONDS=55 RATE=2 CPUS=4-7 \
ROS_DOMAIN_ID=171 GROUP_LIST='S0 SA SB SC' \
  bash solution_d_fastlivo2/scripts/run_abc_groups.sh
```

S0 是无视觉注入基线；SA/SB/SC 分别启动 A 直接 correction、B 重投影、C host-ray
导出并默认开启真实因子回注。`SEQ=banner4`（默认）使用 `lio_move`、move 相机标定和
`-205899321.3040 s` 时钟偏移；`SEQ=retail` 使用 Retail 配置与 `+0.1 s`，并要求调用者
提供真实 bag 路径。可用 `A_CFG/B_CFG/C_CFG/SUPER_CFG` 覆盖序列配置。`GROUP_LIST`
选择要运行的组（不能用 Bash 保留变量 `GROUPS`）；各组 domain 为
`ROS_DOMAIN_ID+1...`，CycloneDDS 下须全部不超过 232，脚本会在启动前检查。
各组串行、独立 domain 和输出目录，生成 `manifest.txt`、`nodes.log`、
`factor_trace.csv`、`export_trace.csv`（C 另兼容 `c_export_trace.csv`）、
`pre_visual.tum`、`post_visual.tum`、`node_status.tsv`、`summary.json/md`。
`INJECT=false` 可只测试导出；`EXTRA_SETUP='/path/a/setup.bash /path/b/setup.bash'`
可在不修改共享 `build/solution_d_fastlivo2_ws/install` 的情况下叠加独立构建。脚本输出
目录下的 `groups_summary.md` 汇总各组最后计数。

2026-12-07 统一契约后的短窗证据（45 s 播放窗口、2×、独立 overlay）：
SB `/tmp/unified_abcd_superfinalb_004444/SB` 为 published=268/applied=31/
rejected=1/stale=165/duplicate=245；SC `/tmp/unified_abcd_superfinalc_004648/SC`
为 published=0/rejected=6/depth_hit=2/depth_miss=184/future=19，失败原因在
`export_trace.csv` 中明确为 `metric_depth_unavailable`/`future_snapshot`；
S0 `/tmp/unified_abcd_superraw_004124/S0` 保存了独立 pre/post TUM。
这些数字只证明适配、真实因子通路和可审计阻塞，**不证明注入安全、轨迹改善或
精度提升**。更早的 2026-12-06 数值见
`/home/ywj/slam_data/output/abc-combination/FINAL_GROUPS.md`，不能替代本轮验证。

#### Retail_Street 全矩阵（2026-12-07）

bag 为 `/home/ywj/slam_data/livo_bag/Retail_Street`。新增
`config/retail_camera_intrinsic.yaml`（OpenCV FileStorage，1280×1024 全分辨率）
和 `config/retail_fastcalib.txt`（官方 Rcl/Pcl）；A/B/C 的 `scale=0.5` 只应用
一次。`START_OFFSET=20`、约 50–60 s 窗口、1× 回放；SC-start 单独从 0 s 起播
100 s。计数取最后周期日志，trace 为实际落盘结果。

| 组 | 宿主/视觉 | published | received | applied | rejected | stale | duplicate | 证据目录 `/tmp/...` |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| S0 | Super / none | — | 0 | 0 | 0 | 0 | 0 | `unified_retail_super_022239/S0` |
| SA-diag | Super / A | 236 | 236 | 217 | 0 | 0 | 169 | `unified_retail_super_sa_diag_032636/SA` |
| SB | Super / B | 396 | 373 | 142 | 29 | 115 | 71 | `unified_retail_super_022239/SB` |
| SC-start | Super / C | 11 | 11 | 2 | 5 | 4 | 396 | `unified_retail_super_sc_start_023702/SC` |
| F0 | FL2 / none | — | 0 | 0 | 0 | 0 | 0 | `unified_retail_fl2_022913/F0` |
| FV | FL2 / proxy VIO | — | 248 | 0 | 0 | 0 | 0 | `unified_retail_fl2_022913/FV` |
| FA-diag | FL2 / A | 227 | 227 | 177 | 0 | 0 | 187 | `unified_retail_fl2_fa_closed2/FA` |
| FB | FL2 / B | 445 | 395 | 91 | 7 | 125 | 145 | `unified_retail_fl2_023639/FB` |
| FC | FL2 / C | 27 | 27 | 1 | 25 | 0 | 293 | `unified_retail_fl2_023639/FC` |
| SV | Super / FL2 proxy VIO | — | 532 factors；543 frames | — | — | — | — | `unified_retail_super_vio_fixed` |

`received` 是 LIO 宿主收到的视觉因子数；SV 的 frames 是 VIO 收到的 LioFrame 数，
两者不是同一指标。SA/FA 使用**明确标记的诊断配置**：`visual.use_exposure_pose=false` 与
`gate.assist_degeneracy=0.0`。前者避开当前 FL2/部分 Super 帧时间不能 bracket
图像曝光时刻的问题；后者只在没有有效退化签名时允许视觉参与。其余跟踪、深度、
重投影和更新门控未放宽，不能把这两组称为 A 默认配置结果。SC 从第 20 s 起播时
只有 2 个地标、0 因子；从 bag 起点初始化后才得到上述 11 个发布。SC-start 的
深度统计为 hit=160/miss=275、future=28；FC 为 hit=891/miss=502、future=185。
C 的深度仍是最近扫描 + 像素半径的近似查询，不是完整遮挡重建。

Super+FL2 proxy VIO 在修正话题覆盖后 received=543、processed=497、
no_points=0，并写出 533 条 `vio_post.tum` 位姿；其轨迹与 Super LIO 差异明显，
只证明独立 VIO 数据通路和基准输出存在，**不证明精度、尺度或紧耦合等价性**。
无真值时所有 summary 均为 `no_groundtruth_poses`，不做 ATE 排名。

本轮还修复了 `compose.launch.py` 的参数覆盖：未提供 `extra_params_file` 时用
`config/empty_params.yaml` 占位，不再重复加载 `split_example.yaml` 并覆盖内联
`frame_topic`；VIO 节点也加载最终额外参数。Super runner 通过最后写入的
`final_overrides.yaml` 固定同一话题。多组复用同一 ROS domain 曾导致
`Failed to find a free participant index`，后续每组使用独立 domain。

### FL2 LIO × C 与 FL2 VIO 的 Retail 参数扫描（2026-12-08）

实验产物与冻结 launch/C 参数位于
`/home/ywj/slam_data/output/fl2_c_vs_vio_20261208/`（`comparison.csv`、
`factor_funnel.json`、`report_data.json`、`version_evidence.txt`）。
本轮实际运行的是 2026-12-08 01:08 构建的独立 overlay；此后工作树中的
`fl2_lio_node.cpp` 等文件继续被其他任务修改，**当前源码 hash 不等于已运行二进制**。
旧组若没有 `imu_receive_backward.csv`，其传输有效性只能按日志判断，不能补造 0。

主要边界：

- FastDDS 高负载下多次出现独立 IMU 探针也能观察到的 header 时间回退。
  CycloneDDS + 0.5× 回放 + domain 201–207/212–214 的健康组未再出现该问题；
  Cyclone domain 219 可用，240/242 等会因端口越界启动失败。不得把这些失败组
  用于参数比较，也不得把同 domain 的其他 bag/节点当成 C 参数效应。
- 统一基线 `FC_cyc_base2`（age=0.5、depth radius=4 px、info=1、offset=0.1）
  实际 LIO 覆盖约 69.1 s。68 个 C 快照中 23 个 `future_snapshot`、21 个
  `metric_depth_unavailable`、24 个 published；`factor_trace.csv` 20 行结果为
  9 applied、10 rejected、1 stale，`factor_debug.csv` 另含 19 行
  （9 accepted、10 rejected，stale 无 debug 行）。成功因子的 dp 中位约 1.70 mm、最大 3.63 mm，dr 中位
  约 3.77e-4 rad。该组 C 自身仍有跟踪失败、地图重建和轨迹跳变，不能据此宣称
  毫米级修正提高了精度。
- 单变量结果：info=3、offset=0.05/0.15、active points=1800、KF flow=8、
  depth radius=8、pose gap=0.5 均未显示稳定的覆盖或轨迹改善。depth=8 把
  深度命中从基线约 62% 提高到约 83%，但 published 24→39、accepted 9→2，
  26 个 rejected 全是 `insufficient_valid_observations`，证明“有深度”并不等于
  重投影几何可用。offset=0.15 的 49 个 rejected 中 35 个为
  `image_pose_lookup_4`；pose gap=0.5 可消除本组 lookup 拒绝，但 published
  仅 5、accepted 仅 2，且 31 个快照缺深度。
- C 的 LIO 深度只在导出阶段作用于已有稀疏 landmark，不参与 C 前端跟踪、KF
  选点或新地标深度初始化；FL2 proxy VIO 则把 LIO 点云送入自身
  `processFrame()`。这是两者地图/深度模型的结构性差异。宿主 pose6 信息更新
  只提交 6 维位姿，不等价于完整 19D 光度 ESKF。
- 单独运行的 `FV_vio_cyc4`（Cyclone、0.5×、CPU 4–7、无并行 C）LIO 覆盖
  约 79.2 s、最大速度 1.11 m/s，VIO 轨迹 407 行/78.3 s、最大速度 1.25 m/s；
  `processed=397`、`no_points=0`、`bad_image=0`，但 `no_pose=207`、`gap=200`。
  61 次非零视觉更新的 dp 中位约 26.8 mm、p90 约 52.4 mm、最大 62.0 mm；
  全部 62 次 update 的 dr 中位约 2.92e-3 rad。这说明 proxy VIO 的光度路径能
  持续产生远大于 C 毫米级 pose6 修正的状态变化，但 gap/no_pose 仍很多，且
  没有真值，不能把较大修正解释为更准确。`FV_vio_cyc3` 与长 C 复核并行，
  仅作为资源竞争下的受限样本；`FV_vio_cyc2` 零 `processed` 是启动/资源阻塞，
  不能称为 VIO 跟踪失败。
- `FC_cyc_long` 长复核实际覆盖 LIO 118.6 s、C 轨迹 108.8 s：134 个快照中
  28 future、89 no-depth、17 published；host 仅 1 accepted、12 rejected、
  1 stale，C 轨迹最大速度约 11.9 m/s。后段没有恢复有效跟踪，故停止继续扫描。
- 旧原生 `FV_native6`（不同时间、start=20 s、50 s 播放窗口）有 362 组
  VIO/LIO 同时间戳位姿差：dp 中位约 55.7 mm、dr 中位约 0.185°。它不是本轮
  proxy VIO，也没有真值，不能解释为 VIO 的精度优势。

后续优先级：先隔离回放传输和资源竞争；再让 LIO 深度/多参考几何进入 C 的
跟踪与新地标初始化，并验证 host landmark 的跨 KF 一致性；`future_snapshot`
可做有界、可过期的重试队列，pose gap 只作为明确的插值兜底。不要继续放大
信息尺度、活跃点数或把 accepted/PCD 数量当精度收益。无真值时不做 ATE 排名。

### FL2 LIO+C 有界重试、初始化深度与 VIO 匹配（2026-12-08 第二轮）

实验根目录为 `/home/ywj/slam_data/output/fl2_c_vio_improvements_20261208/`。
代码位于共享源码树中本任务拥有的文件，build/install/run 目录独立；本任务未提交、
未暂存，也未回退其他 agent 的 A/B 改动。
逐组 `manifest.txt` 记录启动时 source/binary hash；共享 install 后来被其他构建
更新，因此**不要用当前 install hash 倒填早期 run**。`final_source_binary.sha256`
只是汇总索引，逐组 manifest 才是运行版本的权威证据。实验结束后仅修正外部深度
失败 trace 的 host_stamp 字段，并补上 init-host 精确首/末端点回归；最终编译/测试
对应的 exporter 为 `57c775c9…`、LIO 为 `7e0fbd99…`（重建时拾取了并发 LIO
源码变化），它们**未用于上述保存的回放**，最终 source/binary hash 已保存于
`logs/final_postreview_source_binary.sha256`。

#### C future_snapshot 有界重试

`split.snapshot_retry_enabled` 默认 true；实验基线显式设为 false。其余参数为
`split.snapshot_retry_capacity=8`、`max_wait_s=1.0`、`max_attempts=12`、
定时器 50 ms、每批最多领取 2 个。只有 `no_history/future_snapshot` 可重试；
深度、位姿、变换和观测转换失败立即终止。key 为 `(stamp, sequence)`，终态去重
窗口 256；reset 会推进 generation，使旧 claim 不能在清历史后发布。原始 export
trace 不删除，重试事件另写 `c_export_trace.csv.retry.csv`；重试成功记为
`retry_published`，与首次 `published` 区分。宿主最终 `max_age_` 检查不变。

`FCUR_retry90`（0.5×、180 墙钟秒、87.90 bag 秒）记录 30 scheduled、
5 retry_published、4 completed、21 expired；5 个发布 sequence 均唯一，
重复发布 sequence=0，host factor debug 重复 sequence 行=0。宿主健康，
12 accepted/23 rejected，拒绝均为 `insufficient_valid_observations`。
这证明等待历史可救回少量快照，**不证明 C 跟踪或精度整体改善**；该 run 与
基线的 C 状态路径和 KF 数本来就有差异。

#### C 新 KF 的 LIO 米制深度（默认关闭）

D 侧使用 `c.external_depth_mode=off|init_only`，默认 `off`；另需 C 自身
`depth.use_external_metric=true`，二者同时开启才会真正查询/使用。runner 在
`final_overrides.yaml` 的 `/**/ros__parameters` 下同时写：

```yaml
c.external_depth_mode: init_only
c.external_depth_max_scan_age_s: 0.20
c.external_depth_pixel_radius: 2.0
depth.use_external_metric: true
depth.diagnostic_csv: true
```

只在 `stage_ == kVio` 的普通新 KF `ref0` 初始化查询，不用于 bootstrap、VO、
远参考、mapping 或 reanchor。外部 z 必须有限且在 stereo min/max 内，随后仍走
原有投影、9 点 patch、曝光归一化和 `accept_err` 光度检查；失败调用原
`searchDepth()`。没有放宽光度、重投影、新鲜度、协方差或最少观测门限。

坐标口径是 **C 单位 bearing**：后端使用 `p_c=bearing/rho`，所以光轴深度 z 的
一般换算为 `rho=bearing.z/z`；`rho=1/z` 只在 `bearing.z=1`（主点归一化射线）
时成立。D 与 C 使用相同 scale=0.5 的去畸变像素和 K，不重复缩放；LIO 点经
`T_wc=T_wi*T_ic` 到当前 C 相机，不混用 C/LIO 世界系。

同步初始化时，C 处理当前图像，下一个 LIO 右括号通常尚未到达。
`selectInitHostPose()` 因此允许目标略新于最新已接收 host，但差值不得超过
既有 `max_age_=0.5 s`，此时使用最新位姿而非外推；早于历史、大 bracket gap、
乱序/重复/非有限历史仍拒绝。scan 优先按 `frameImageCutTime()` 选择，缺失时
才退回 scan stamp，scan 新鲜度仍为 0.20 s。

`FCUR_depth90` 的 40,281 次查询全部因 `host_pose_not_bracketed` miss，直接
促成上述修复，不能作为“外部深度无效”的证据。修复后的 `FCUR_depth90b`：

- C 共 33,306 次 external query，1,636 次 metric valid，12 次 external used，
  1,624 次被原光度检查拒绝，1 次 metric reject，31,669 次 callback miss；
  原搜索 fallback photo success=4,379，新 VIO 点=5,319。
- D 完成记录中 1,637 次返回成功，z 中位约 9.54 m；主要 miss 为
  no_fresh_lio_scan=20,222、latest_host_pose_too_old=6,096、
  no_projection_hit=5,351。
- 宿主覆盖 89.20 s、无 >1 m 跳变；10 accepted/13 rejected，重复 seq=0。

同 LIO `63391a…`、同 exporter `8fd9b085…` 的关闭组 `FCUR_base90c` 虽覆盖
88.90 s且宿主健康，但 C 600 帧全部 IMU-dominant、仅 1 KF、无导出快照；
depth90b 则有 64 KF。两者 C 状态路径不可比，**不能据此声称外部深度增加了
KF、accepted 或精度**，也没有通过重复运行挑选更有利的关闭基线。

#### VIO 图像/LIO cut 匹配

参数位于 `split:` 下：

```yaml
vio_pose_interpolation: true       # 节点默认 true
vio_scan_reuse: true               # 节点默认 true；实验 base 显式 false
vio_reuse_max_scan_age_s: 0.10
vio_reuse_max_translation_m: 0.10
vio_reuse_max_rotation_rad: 0.02
```

精确 image-cut 容差 5 ms；插值只接受完整、严格递增的 bracket 且间隙不超过
既有 `max_pose_gap_s=0.25`。旧图像、未来图像、NaN、重复和乱序历史不会被钳到
最新位姿。非 exact 图像必须同时允许 interpolation 与 scan reuse，否则拒绝；
不存在“只插值位姿却仍使用左帧点云”的隐式路径。候选 scan 仅限前一/当前 scan、
年龄 0.10 s、dp≤0.10 m、dr≤0.02 rad，每个 scan sequence 最多捐赠一次。
选中的 FrameData 在锁内复制；点不足 10 个时不会标记为已用。

旧 `FV_vio_cyc4` 的 41 个 gap 中 38 个在 5 ms 内没有对应成功 LIO cut，典型差
约 99.84 ms；没有证据支持整体修改 +0.1 s 图像偏移。新 run 写
`vio_match_trace.csv`，同一等待图像可能尝试多次，因此图像级统计必须按
`image_stamp` 去重，原始行数另存。

同 binary 的 `FVIO_matchbase90b`/`FVIO_matchcand90` 均为 0.5×、180 墙钟秒，
LIO 覆盖 88.3/89.2 s且健康。去重后：

- base：687 个图像 stamp，357 exact、318 `interpolation_disabled`、
  11 empty-history、1 waiting；
- candidate：672 个 stamp，378 exact、181 `bracket_gap_too_large`、
  101 `no_bounded_unused_scan`、2 reused_scan、9 empty-history、1 waiting。

两次复用的图像/scan 差约 99.84 ms，dp 最大 2.332 mm、dr 最大
3.339e-4 rad，scan sequence 唯一。**安全兜底确实生效，但只直接恢复 2 张；
主要瓶颈仍是上游 LIO 大间隙和合格 scan 不足**，不是靠放大 gap 或无限复用
就能宣称解决。

#### 地标一致性审计与复现

`analyze_improvements.py` 从去重 landmark 行计算 host 年龄、scale/depth 交叉
分层、obs/id、rho 相对变化、same-host rho、track fail 和 depth KF 计数；
`landmark_examples.py` 输出代表 ID 的 host/rho/光轴 z 历史。以
`FCUR_finalbase90` 为例，3,924 行、1,870 个 ID，host 年龄中位 0.200 s、
P90 1.070 s、max 4.300 s；scale 有效 2,842、无效 1,082；单例 landmark
1,001 个。投影/behind/photometric 失败分别为 22,505/22,854/7,392。

调用链核实 `factor_host_stamps_` 按 host KF ID 缓存；reanchor 更新
`lm->host/bearing/rho` 后查询新 host，`next_lm_id` 从不清零，未发现 ID 复用
或旧 host stamp 错配。同一 host 内部分 rho 有较大变化，并与高 photometric
cost、优化和边缘化时段重合；这是 BA 逆深度稳定性问题的线索，不是已证实的
缓存缺陷。没有独立 map-rebuild 事件时不虚构前后对照，也未实施无证据的
BA/边缘化重写。

复现/汇总命令（在 WSL 中执行）：

```bash
OUT=/home/ywj/slam_data/output/fl2_c_vio_improvements_20261208
python3 "$OUT/tools/analyze_improvements.py" "$OUT"/runs/FCUR_* "$OUT"/runs/FVIO_*
python3 "$OUT/tools/landmark_examples.py" "$OUT/runs/FCUR_finalbase90"

# retry-only；depth 组把最后一个参数改为 init_only：
bash "$OUT/tools/run_c_sequence.sh" FCUR retry90 true off 216

# VIO 候选（base 把两个 true 改为 false，使用新的 run tag）：
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp PLAY_SECONDS=180 START=0 RATE=0.5 \
CPUS=4,5,6,7 ENABLE_VIO=true VISUAL=none INJECT=false SAVE_RGB=false \
RETRY_ENABLED=false C_EXTERNAL_DEPTH=off \
VIO_INTERPOLATION=true VIO_SCAN_REUSE=true \
bash "$OUT/tools/run_group.sh" FVIO matchcand90 216
```

回退：`RETRY_ENABLED=false`；`C_EXTERNAL_DEPTH=off` 且将
`depth.use_external_metric` 设为 false；`VIO_INTERPOLATION=false`、
`VIO_SCAN_REUSE=false`。所有新增诊断 CSV 只写各自 run 目录。无真值，本轮没有
ATE/精度排名，也没有把 applied factor、新点或 PCD 数量当作精度收益。

### FL2 LIO + C 图像修正的彩色 PCD（2026-12-07）

`lio_source:=fl2 visual:=c inject:=true enable_fl2_vio:=false` 已打通 C
`c-host-rays` 因子到通用 FL2 pose6 宿主的通路。若还需要彩色地图，设置
`rgb_pcd_path:=/path/to/FC_post_colored.pcd` 与
`rgb_camera_intrinsic_yaml:=.../retail_camera_intrinsic.yaml`、
`rgb_camera_scale:=0.5`。这会启动独立的 `fl2_lio_rgb_node`：只订阅 LioFrame、
`/lio/fl2/post_visual_odom` 和原图，按 `image_cut_time` 匹配扫描、按
`pose_time` 匹配 C 修正后的后验位姿，再将 `point_b` 投影并做 2 cm 体素平均。
默认 `rgb_undistort:=true`，按同一份 OpenCV K/D 先去畸变再以针孔模型投影；
`rgb_undistort:=false` 可复现 FL2 `camera.undistort_en=false` 的 raw 口径。
它**不调用 VIO `processFrame()`、不发布 VIO pose factor**，因此不是
superlio+FL2 proxy VIO，也不是原生 FL2 光度更新。`rgb_pcd_path` 非空时强制
要求 `enable_fl2_vio:=false`。`lio_source:=superlio` 也可使用该入口：
`rgb_pose_source:=auto` 会选择 `frame`，直接使用同一 `LioFrame` 的后验
`T_wi`，不启动 FL2 VIO、不发布视觉因子；FL2 默认仍为 `odom`，读取
`rgb_pose_topic` 的修正后轨迹。`rgb_pose_source:=frame|odom` 可显式覆盖。
Super 图像偏移使用独立的 `visual_img_time_offset`（Retail 为 0.1 s），
不会误用 FL2 跨时钟域的 `img_time_offset`。

关键外参为 `T_ci=T_cl*T_il^-1`，其中 `T_cl` 是 fast-calib 的
`p_c=Rcl*p_l+Pcl`，`T_il` 是 IMU←LiDAR。Retail 必须同时给 C exporter 正确的
`split.T_il=[0.04165,0.02326,-0.0284]`；不能沿用 `split_example.yaml` 中
其他序列的后备值。修正该配置后，raw `FC_c2` 的 seq=20 真实 applied（74 行，
dp=0.000799 m、dr=8.88e-5 rad）；最终 undistorted `FC_c3` 有 seq=33/37 两个
applied（40/332 行），dp 分别约 0.96/4.00 mm，dr 最大 3.10e-4 rad，pre/post
TUM 同时间戳对账与之一致。其余 published 因子有 stale/观测不足。applied
样本仍少且修正量为毫米级，**不能据此宣称 C 改善了最终着色精度**。

复现脚本和逐组 PCD/trace/TUM 在
`/home/ywj/slam_data/output/fl2_lio_c_rgb_20261207/`：

```bash
START=0 SECONDS=75 RATE=1 CPUS=4,5,6,7 \
  bash /home/ywj/slam_data/output/fl2_lio_c_rgb_20261207/run_group.sh \
  FC c3 195
# 无 C 注入基线：
START=0 SECONDS=75 RATE=1 CPUS=4,5,6,7 \
  bash /home/ywj/slam_data/output/fl2_lio_c_rgb_20261207/run_group.sh \
  F0 base3 196
```

PCD 为 `x y z rgb`（3×float32 + packed uint32 BGR）binary；退出 SIGINT 后
保存。FL2 LIO 节点自身仍可能在退出段错误 `exit -11`，与 RGB 节点干净退出和
PCD 写盘分开记录。当前严格扫描切刻匹配只覆盖部分图像，PCD 点数受回放速度、
处理时延和覆盖窗口影响，不能跨运行直接作为颜色精度排名。

`visual:=b` 时，`split.enable_body_color:=true` 会把统一帧的 `body_cloud` 送入
B 的 `submitBodyCloud`；该点云是 FL2 已去畸变的 LiDAR 系扫描。默认仍为 false，
普通因子组不累积彩色地图。`pcd.save_dir` 由组合 launch 显式设为 `output_dir`，
`pcd.max_points` 必须大于 0；`pcd.save_interval_frames>0` 时每 N 个真正上色帧
写一个增量 `colored_XXXXX.pcd`，节点退出时再写整图
`super_livo_visual_b_colored.pcd`。D 导出器在 `rclcpp::spin` 返回后显式调用
`shutdownAndSave()`，并报告 `color_frames/input/valid` 与 `cam_poses`；停止实验
时应只向该次 `setsid` launch 的进程组发 SIGINT。旧日志若没有这些计数，不能用
最终 PCD 点数反推逐帧上色率。

可选 `split.cam_pose_topic`（launch 参数 `color_cam_pose_topic`）把独立 odom
送入 B 的 **取色专用** `cam_pose_cache_`，不改变因子、定位轨迹或地图几何。
`color_cam_pose_is_lidar:=false`（默认）时按最近统一帧的 `T_il` 将 T_wi 转为
T_wl；为 true 时按 T_wl 直接使用。该路径要求 `color.cam_pose_for_map=false`，
否则 B 也会把参考位姿用于世界点累积。若同时运行代理 VIO 与 B，必须显式设置
`enable_fl2_vio:=true allow_b_vio:=true`；默认仍禁止 B+VIO，避免额外负载。
这是诊断接口，不代表代理 VIO 已等价于原生 FL2 光度更新。

本轮同 bag、同标定、`img_time_offset=visual_img_time_offset=0.1`、不注入视觉
因子的端到端结果（仅最终 PCD 渲染代理，不是 GT 精度）：

- 45 s 窗（bag 20–65 s）成功写出 PCD。基线 323 个着色帧，累计输入/有效点约
  7.06M/4.35M；单帧约 1.37–1.43 万有效点，占输入约 61%。`patch_radius=1`、
  `check_depth_edges=false`、`rotation_refine_enable=false`、相对
  `depth_tolerance=0.02` 均未产生稳定的全图净收益；0.02 还降低覆盖。
  `depth_tolerance` 的实现语义是 `point_depth <= visible_depth*(1+tol)`，
  不是固定的 0.1 m。
- 全序列回放实际覆盖到约 572.9 s（起点 437.9 s），但只完成 998 个着色帧，
  少于 bag 的 1355 张图像，因此是“全时间跨度、非逐帧完整”的地图。在旧
  t558.3–568.3 五视角，完整历史使 B 覆盖率达到 FL2 的约 98–99%（全图中位数
  0.953 vs 0.966）；t558–565 的曝光匹配 MAE 与 FL2 接近，t568 是明显离群帧，
  不能用中位数掩盖。短窗地图的地面/边缘覆盖差距主要受历史长度影响，不能直接
  归因于单帧着色器。
- `calib.zero_distortion:=true` 是 D/B 专用的图像口径诊断：强制 `cam_d=0`，
  但 K 不变；默认 false。结果仅为中性或局部改善，不能据此宣称修复。
- 代理 VIO 取色组有 `gap_too_large/no_pose`，且指标未优于 LIO 取色；不能作为
  “FL2 原生 VIO 位姿已复现”的证据。相机时刻 ±40 ms 扫描没有统一最优偏移，
  不支持全局修改 0.1 s。
- 既有同扫描多视角评价中，FB pre/post 未固定图像位姿源时 RGB MAD 为
  8.25/7.80；固定同一 `post_visual` 相机位姿源后，25 个 LIO scan 的 raw/LOV
  平均差约 `+1.0e-5`（tilfix LOV mean delta=+9.57e-6），95% CI 为
  `[0,+2.87e-5]`，0/25 scan 改善。此前“改善”来自 pre 缺帧造成的图像时刻插值支持不对称，不能解释
  为视觉因子提高了着色精度。跨窗口、跨点集的 F0/FB 原始 MAD 不可直接排名。
- **Review R1 外参修复后的唯一有效结果在 `evidence/tilfix/`。** 此前 scan
  评价把已转到 IMU 的点与 `T_il=I` 的相机链组合，遗漏非零杆臂；所有 R1 前
  的 F0/FB/FV/banner4 scan 数值作废，不能继续引用。现在每帧读取
  `entry.extrinsic_il`，并用 recorded `T_wi` 与 world/body 点重建对账。
- F0 离线同点集实验支持“图像时刻使用高频 IMU 传播位姿”：Retail 真正后段
  （bag 65–98 s）42 scans、550.0 万共同观测的 LOV 为 28.239→21.651，平均
  scan 差 −6.506，iid bootstrap 95% CI [−6.671,−6.339]、5-scan 时间块 CI
  [−6.733,−6.268]，42/42 改善；后段过滤后的总观测 post/IMU 为 571.2 万/
  570.5 万（约 −0.11%），不是增加。调参窗实际只有 29 个 scans、118 个共同
  图像（早期缓存未覆盖完整 48 scans），LOV 21.167→17.241，29/29 改善。
- banner4_one 同点集 36 scans、335.0 万共同观测的 LOV 为 29.472→28.608，
  平均差 −0.740，iid CI [−0.906,−0.573]、5-scan 块 CI [−1.057,−0.419]，
  32/36 改善；高纹理前 10% 平均 LOV 仍上升 0.343，不能外推为各层/各序列
  同等收益。原生 FL2 VIO 的轨迹修正统计有效，但旧 native scan 索引缺少
  `point_frame/extrinsic_il`，其颜色重算只能作为未证实坐标假设，不作验收证据。
  全新 85 s 起播段和一次长跑后段出现轨迹发散，已作废；这些指标都是多视角
  自一致性，不是绝对精度/ATE。
- 在线 B 取色候选未通过覆盖守门：正常基线与 `imupose_090004` 的最终 PCD 为
  357936/298619 点（−16.6%），后者有多个 `0/N` 上色帧；不得默认开启。
  `cam_pose_for_map=false` 只保证地图累积走宿主 LIO，并不保证在线覆盖不变。

#### 多视角评价器口径

`scripts/color_accuracy.py` 评价世界点在原 bag 图像中的投影一致性，不读取
PCD 中存储的 RGB 作为颜色真值。`color_accuracy_scan_multiview.py` 使用同一
LioFrame 的 `(sequence, local_point_index, image_index)` 精确配对不同轨迹；
扫描点世界坐标仍由各自 scan pose 重建，图像时刻位姿只决定投影。主要指标：

- `raw_rgb_mean_abs/mad`：相对该点在所有视角中的平均 BGR 的误差，含自视角项；
- `lov_rgb_mean_abs/mad`：留一视角误差，按 `(point, image)` **整组排除**该图像
  的所有重复观测，再与其他图像的均值比较，避免自参考把投影改善写成收益；
- `observation_points/images/observations_per_point_*`：实际有效覆盖；
- `rejection_counts`：`pose_unavailable/behind_camera/outside_image/occluded`，
  独立计数且不作为零误差进入均值；
- 配对统计以 LIO scan 为重采样单位，输出方向一致率与 bootstrap 95% CI；不能把
  数百万像素观测当作独立样本。

常用参数：`--image-pose-name post_visual|imu_propagate|image_state`、
`--image-pose-mode interpolate|nearest|exact`、`--pose-time-offset`（只影响位姿
查询）、`--only-lio-cut-images`、`--max-image-dt`、`--max-pose-gap`、
`--max-points-per-scan`、`--recompute`。`--image-cache` 必须覆盖所声称的完整
时间窗；复用缓存前会按 `start/end` 过滤，但不会自动发现“缓存结束过早”，因此
必须核对输出 `inputs` 和实际 `images` 数。大间隔 TUM 需显式放宽
`--max-pose-gap 3.0`，不能把该值用于通常 10 Hz 的在线位姿安全门限。

真实 PCD sanity 示例（需 source ROS 环境）：

```bash
python3 solution_d_fastlivo2/scripts/color_accuracy.py \
  --pcd /path/to/map.pcd --tum /path/to/poses.txt \
  --calib solution_d_fastlivo2/config/retail_camera_intrinsic.yaml \
  --fast-calib solution_d_fastlivo2/config/retail_fastcalib.txt \
  --bag /home/ywj/slam_data/livo_bag/Retail_Street \
  --start-time 946685457.8 --end-time 946685465.8 \
  --image-step 10 --max-images 8 --max-points 150000 --seed 7 \
  --image-model raw --image-offset 0.1 --pose-max-gap 0.15 \
  --t-il 0.04165 0.02326 -0.0284 \
  --out /tmp/official_sanity.json
python3 solution_d_fastlivo2/scripts/test_color_accuracy.py
```

`--image-model raw` 对原图施加 OpenCV 畸变投影；`undistorted` 先按同一 K/D
去畸变再用针孔投影。`scale=0.5` 只应用一次。scan 评价从每帧
`extrinsic_il` 取 IMU←LiDAR；独立 PCD CLI 需用 `--t-il` 显式指定已包含在
世界点中的同一杆臂（Retail 为 `0.04165 0.02326 -0.0284`，banner4 为
`0.011 0.02329 -0.04412`），未知时默认零杆臂只适用于确证重合的坐标系。
按上述 Retail `T_il`，官方 PCD 在 offset 0.1 s 的 8 视角 sanity 结果为：raw
288,899 条观测、276,396 条多视角观测，RGB MAD 6.0、mean abs 10.552830；
undistorted 为 286,080/273,617，MAD 5.8333、mean abs 10.101585。offset
0.0/0.2 s 的 raw MAD 为 14.5714/14.0，因此 0.1 s 仍是该短窗最优；重复运行
JSON 的 SHA256 一致。官方地图/轨迹只作参考 sanity，不是独立真值，不做跨
世界系 ATE 或跨窗口原始 MAD 排名。

旧 native scan 索引若没有 `extrinsic_il/point_frame`，评价器默认拒绝猜测点所在
坐标系；只有另行审计确认 NPZ 确为 IMU 系点后，才能显式使用
`--legacy-body-is-imu`。旧 `FV_native6` 颜色数值未通过该审计，不能作为验收证据。

复现配置、评测脚本和汇总位于
`/home/ywj/slam_data/output/trae-debug/fl2-color-opt/repro/`；逐帧渲染和 JSON
在该目录上一级的 `base002/`、`variants_own/`、`full_base_t558/`、
`nodistort_own/`、`vio_own/`。机器可读汇总见 `summary.json`。
FL2 LIO 节点在部分 SIGINT 回收中出现 exit -11，B 已正常保存；该退出段错误与
着色指标分开记录，不能当作运行成功或数据完整的证明。

`visual_img_time_offset` 与 FL2 的 `img_time_offset` 是两个参数：Super-LIO 与
相机同钟时 A/B/C 通常用 `+0.1 s` 的采集补偿；FL2 跨时钟域回放时应使用与
`frame.image_time` 一致的大偏移。A/B 在 pipeline 内加一次偏移，C 在提交图像前
加一次，均不得重复相加。`enable_fl2_vio:=false` 可在 A/B/C 分组中关闭不必要的
FL2 VIO。

统一消息 schema v3 显式携带 `pose_time/image_cut_time`、图像原始/修正时刻、
`host_pose_time`、`lio_sequence`、`update_level` 与 `depth_source`。宿主按
`(source, sequence)` 去重，未来因子等待，stale/rejected/applied 终态只消费一次。
更新等级必须按实填写：A/B/C 的重投影为 `iterative-reproj-6`，A 6D delta 与
通用 FL2 pose6 为 `post-update-pose6`，代理 VIO 为 `proxy-photo19d`，原 FL2
同进程光度更新为 `native-photo19d`。pose6 是更新后的位姿修正，不等价于完整
19 维光度紧耦合，也不保证地图、IMU 前向链和下一帧锚点全部一致。

FL2 与 Super-LIO 分别发布独立轨迹：`/lio/fl2/pre_visual_odom`、
`/lio/fl2/post_visual_odom`（别名 `/lio/fl2/b_odom`）以及
`/lio/superlio/pre_visual_odom`、`/lio/superlio/post_visual_odom`，child 均为
`imu`。FL2 LIO 分拆节点另发 `/lio/fl2/image_state_odom`：时间戳为
`measures.back().vio_time`，即 LIVO 图像切刻；但 split 模式跳过 `handleVIO()`，
该状态只来自 `processImu()` 的 LIO 传播，**不包含原生 VIO 光度更新**。当
VIO 分支的 `MeasureGroup.imu` 为空时，也不能把它当作已经完整积分到曝光时刻的
高频位姿；未处理图像上的同名样本只是旧状态。它用于审计时间切刻，不等价于
`/vio/odom_lidar` 或 `/LIVO2/imu_propagate`。Super-LIO 的 `pre` 在首次 `ExternalObserve`（LIO Observe 之后、视觉
更新之前）发布；`post` 来自 `onLioOutput`，位于两次视觉更新、
`ApplyDeltaCorrection` 和地图更新之后。FL2 代理 VIO 改发
`/lio/fl2/visual_post_odom`，不再与 LIO 共用 `/aft_mapped_to_init`。FL2 pose6
只写旋转/平移槽 0..5；曝光槽 6、速度、bias、重力保持原值，19×19 协方差更新
保留。接受修正后会同步 `latest_ekf_state/latest_ekf_time/state_update_flg`，
避免 IMU 前向链从修正前状态重锚。录制时应显式选择上述 topic，避免混合
raw/post/VIO 轨迹。

`lio_source=fl2` 可用 `inject:=true`（或兼容参数 `fl2_b_inject:=true`）启动通用
因子宿主；它接受 A/B/C 的 pose6/m 维因子。`lio_source=ros` 仍只提供统一帧，
不宣称支持外部 ESKF 回注。FL2 手工启动时必须同时设置 `img_time_offset`
（图像时间中继与 LIO）和 `visual_img_time_offset`（A/B/C 提交图像）；只设置
后者会导致 Data Cut 丢图、迟迟不出首帧。正确设置后，本轮
`/tmp/unified_abcd_fl2_005255` 已出帧并 actual-applied B 因子 seq=1/2。
FA/FC/VIO 与退出阶段信号仍需逐项验证，不能由 FB 单点结果外推全矩阵。

## 对比统计

```bash
python3 solution_d_fastlivo2/scripts/record_trajectory.py \
  --topic /aft_mapped_to_init --output /tmp/run/trajectory.tum
python3 solution_d_fastlivo2/scripts/summarize_run.py /tmp/run \
  --trajectory /tmp/run/trajectory.tum \
  --groundtruth /path/to/groundtruth.tum   # 可选
```

汇总脚本解析 ANSI 污染日志、最后一帧序列号、VIO/桥/导出器计数与错误行。
ATE 只做最近时间戳匹配，不插值、不做 SE3/Sim3 对齐；没有真值时明确报告
`no_groundtruth_poses`，不把轨迹自一致性当作精度。

## 目录

```text
solution_d_fastlivo2/
├── config/split_example.yaml       # 外部 LIO/因子/外参/时间配置
├── launch/compose.launch.py        # fl2 | ros | superlio 组合
├── scripts/run_split_bag.sh        # 可复现 bag 冒烟 + manifest
├── scripts/run_fault_probe.py      # 合成 LioFrame/图像故障探针（非精度输入）
├── ws_src/
│   ├── fast_livo_split_msgs/       # 版本化消息
│   ├── fast_livo_split/            # 坐标/时间/因子、FL2/ROS 节点
│   ├── super_livo_split_bridge/    # C++20 Super-LIO 桥
│   └── visual_factor_adapters/     # A/B/C 快照转换
└── ws/                             # colcon 产物（不入库）
```

---

## 以下为原对照臂部署说明（路径已迁移）

## 目录

```
solution_d_fastlivo2/
├── config/
│   ├── fastlivo2_mid360_hik.yaml   # 主参数：话题、外参、雷达、VIO、落盘
│   └── camera_hik_pinhole.yaml     # vikit camera_loader 读取的相机内参
├── launch/
│   └── run_d.launch.py             # 参数服务器 + fastlivo_mapping（去掉 republish）
├── scripts/
│   ├── build_d.sh                  # Sophus + U-AMC vikit + colcon 构建（幂等）
│   ├── calib_time_offset.py        # 现场标定「雷达钟 − 相机钟」
│   └── run_d_live.sh               # 一键实时运行（仿 tools/visual_a_live.sh）
├── .deps/                          # Sophus / vikit 本地依赖（不装系统）
└── ws/                             # colcon 工作区（src 为符号链接，install 为产物）
```

## 相对上游的关键改动

1. `third_party/FAST-LIVO2-ROS2/src/main.cpp`：原文件用空 `Node::SharedPtr` 构造
   `ImageTransport`，必崩。现创建 `laserMapping_aux` 节点作为入参（`LIVMapper`
   内部自建 `laserMapping` 节点并接管全部 IO）。
2. 相机链路：本机相机发布 raw `bgr8`，启动文件不再挂 `image_transport/republish`。
3. 相机模型：`PinholeCamera` 只做针孔投影，因此按 `camera.dist_coeffs` 先
   `initUndistortRectifyMap` 去畸变，再投影，与 FAST-Calib 的 K/D 一致。
4. 时钟：相机 `header.stamp` 是宿主墙钟（≈1.7955e9），雷达 `header.stamp` 是
   Mid360 设备钟（≈1.5902e9）。`time_offset.img_time_offset` 需填约 `-2.0538e8`，
   由 `scripts/calib_time_offset.py` 每次启动现场标定（中位数，只含传感器延迟），
   并开启 `rolling_shutter.td_estimate_enable` 跟踪慢漂。
5. 外参：`Rcl/Pcl` 直接复用 A 的 FAST-Calib + 4 孔心重解结果（RMSE 3.2 mm），
   保证两条链路看到的是同一套标定。
6. `third_party/rpg_vikit_rational_polynomial/vikit_ros/include/vikit/params_helper.h`：
   `getRemoteParam` 里 `wait_for_service` 原为 100 ms，本机实测进程刚启动时
   service discovery 需约 2.5 s，抢跑会返回空字符串并抛
   `Camera model not correctly specified.`。已改为 10 s。vikit 是上游克隆
   （build_d.sh 自动 clone），该修改以 `patches/vikit-wait-for-service.patch`
   维护，`build_d.sh` 克隆后自动应用（幂等）。
7. 运行时依赖：`vikit_common` 是 plain CMake 装在 `.deps/vikit`，不在
   `ws/install` 的 setup.bash 里。`run_d.launch.py` 已通过 `additional_env`
   注入 `LD_LIBRARY_PATH`，`run_d_live.sh` 也额外 export，直接 `ros2 launch` 也能跑。

## 构建

```bash
cd /home/ztl/git/sl_ws/Super-LIVO/solution_d_fastlivo2
./scripts/build_d.sh          # 首次会下载 Sophus deb、克隆 U-AMC vikit（需 GitHub）
JOBS=2 ./scripts/build_d.sh   # 限制并行
REBUILD=1 ./scripts/build_d.sh
```

产物：`ws/install/fast_livo/lib/fast_livo/fastlivo_mapping`。

## 运行

```bash
./scripts/run_d_live.sh                       # 输出 ~/slam_data/output/live_d_MMDD_HHMMSS
./scripts/run_d_live.sh /path/to/out
IMG_TIME_OFFSET=-205383152 ./scripts/run_d_live.sh   # 跳过现场标定
USE_RVIZ=1 ./scripts/run_d_live.sh
```

Ctrl-C 停止（FAST-LIVO2 在退出时 `savePCD()` 才写图，`kill -9` 会丢图）。

产物（脚本把 `third_party/FAST-LIVO2-ROS2/Log` 软链到本次输出目录）：

- `<out>/log/pcd/all_raw_points.pcd`：彩色整图
- `<out>/log/pcd/all_downsampled_points.pcd`：`filter_size_pcd=0.02` 降采样
- `<out>/log/result/scene_d.txt`：`t x y z qx qy qz qw`
- `<out>/app.log`

## 与方案 A 对比

公平起见建议同一段数据跑两遍。两种方式：

1. **录 bag 回放（推荐，可复现）**

   ```bash
   # 先录一段（传感器已在跑）
   ros2 bag record -o /home/ztl/slam_data/bag_demo /livox/lidar /livox/imu /left_camera/image
   # A：实时链路回放（A 的 offset 在回放时必须手填实测值）
   # D：先 IMG_TIME_OFFSET=<实测值> 再启动，bag 侧用 0.5× 回放
   ros2 bag play /home/ztl/slam_data/bag_demo --rate 0.5
   ```

2. **实时轮流跑**：先 `tools/visual_a_live.sh`，再 `scripts/run_d_live.sh`，
   两段都走同一路线；比较彩色点云的错色/纹理、轨迹 `evo`、CPU 占用。

对比要点：

- **几何**：`evo_traj` 比轨迹（D 的 `scene_d.txt` 与 A 的 `evo` 输出，A 需开
  `evo.pose_output_en: true`）。
- **着色**：同视角看 `all_raw_points.pcd` 与 A 的 `super_livo_visual_a_colored.pcd`，
  重点看运动方向上的错色（A 已知存在 +48 ms 系统性相位偏置）。
- **实时性**：两脚本的 `app.log` 均有逐帧耗时；R 上可 `top -H` 看 `fastlivo_mapping`
  的 CPU 与内存（FAST-LIVO2 的体素地图 + 视觉 patch 比 A 重得多）。

## 已知限制

- FAST-LIVO2 输出路径在编译期由 `ROOT_DIR` 写死，脚本用软链方式隔离到输出目录。
- `Log/` 若被改成真实目录（需手工创建），脚本不再建软链，产物会落到
  `third_party/FAST-LIVO2-ROS2/Log`。
- 本机相机读出时间未标定，`rolling_shutter.enable` 保持 `false`。
