# A 图像链路 × Super-LIO / FL2 LIO 组合测试结果

日期：2026-12-06。以下均为 Retail_Street 短窗冒烟，不是精度、重影、实时性或视觉收益结论。

## 1. 构建与单元测试

- 普通构建：`SUPER_LIVO_BUILD_COMBO=OFF`，`CMAKE_DISABLE_FIND_PACKAGE_fast_livo_split_msgs=TRUE`；`visual_a_app`、`test_factor_snapshot` 成功，`ldd` 未见 split messages 依赖。
- 组合构建：`-DSUPER_LIVO_BUILD_COMBO=ON`；生成 `a_lio_image_node`、`a_fl2_pose_bridge` 及测试。
- `test_factor_snapshot`：PASS；非单位 T_wl/T_lc、depth 逆序、额外未跟踪点、无效深度、空 blocks；最大投影误差 `1.13687e-13 px`。
- `test_fl2_pose_bridge`：PASS；单位/非单位 T_il、非零 delta、字段保持、过期/未来/NaN/错误 body_frame/超限/重复 sequence、关闭直通。
- `test_lio_image_mapping`：PASS；有效帧映射、退化四元数/NaN 拒绝，以及 `image_time`、`header_or_scan_end`、严格 `header` 选择。
- `run_combo_group.sh`：`bash -n` 通过；已有输出目录拒绝测试通过，sentinel 内容未改变。

## 2. 最终四组与回注矩阵

最终原始证据：`/home/ywj/p2_tmp/a_lightweight/runs_final/`。每次运行均有独立 `manifest.txt`、节点日志、播放日志和实际 TUM（若录制器启动）。TUM 行数只表示录制器收到的 odom 数量，不是有效评估时长或精度指标。

| LIO | image | 回注/桥 | 配置窗口与速率 | 真实结果 | TUM 行数 |
| --- | --- | --- | --- | --- | ---: |
| Super-LIO | none | 无 A 因子 | offset 20 s，22 s，1.0x；`final_none` | 桥持续出帧，factor received/applied=0；无 A 图像 | 4068 |
| Super-LIO | a | `inject=false` | 同上；`final_a_noinject` | frames=194、snapshots=199、published=197、empty=2；有效约束 16650；桥 applied/rejected/stale=0 | 3960 |
| Super-LIO | a | `inject=true` | 同上；`final_a_inject` | frames=188、published=191、A empty=1、有效约束 15787；桥 applied=136、rejected=43、stale=3、duplicate=5、桥 empty=2 | 3945 |
| FL2 | none | 无 A 因子 | offset 20 s，50 s，0.5x；`final_none` | LIO 处理到 frame=175；无 A 图像；SIGINT 后段错误 | 176 |
| FL2 | a | 无桥/VIO | offset 20 s，50 s，0.5x；`final_a_noinject` | frames=7、snapshots=11、published=11；有效约束 991；无 6D delta；SIGINT 后段错误 | 18 |
| FL2 | a | 桥开启，无 VIO | offset 20 s，100 s，0.25x；`final_bridge_imagetime` | frames_in/out=11、applied=10、rejected=0、late/stale/future=0、no_match=3、ignored_non_pose=13；6D pub=12 | 12 |
| FL2 | a | 桥开启 + 未修改 VIO | offset 20 s，150 s，0.2x；`final_bridge_vio` | frames_in/out=14、applied=13、rejected=0、late/stale/future=0、no_match=4、ignored_non_pose=17；A published=17；VIO processed=6 | 10 |

补充轮次：`final_bridge_rawfeed` 在旧 header 口径下 applied=8；`shutdown_recheck` 仅用于复核退出，处理到 frame=57，TUM 65 条，仍在 SIGINT 后出现段错误。`exit_recheck_final` 使用当前最终脚本，FL2 处理到 frame=36，manifest 记录 time_relay/camera/tum exit=0、fl2_lio exit=245；Super-LIO `exit_recheck` 的 super_lio/tum exit=0。

### Super-LIO 口径

- 三次最终运行的窗口参数相同，但处理滞后导致实际覆盖的 bag 区间不同；TUM 频率和行数不能直接用于轨迹精度比较。
- `inject=false` 时桥仍接收/发布帧，但不应用视觉修正；`applied=0`。
- `inject=true` 的拒绝、过期和重复计数必须与 applied 一起保留，不能只引用成功数。未做 ATE 或视觉收益评估。

### FL2 口径

- 当前默认脚本对 FL2 的 A 宿主与桥均使用 `image_time` 作为图像 cut 对应的位姿时间，不再把 `header.stamp` 假定为图像时刻。该显式选项是在早期 `final_a_noinject` 之后加入的：该 A-only 组仍使用当时的 header/scan-end 回退口径，不能 retroactively 标成 `image_time`；后续 `final_bridge_imagetime`、`final_bridge_vio` 才是显式 `image_time` 证据。
- 桥开启时 A 订阅 `/lio/a_combo/frame_raw`；桥等待并发布修正后的 `/lio/a_combo/frame`。这消除了早期“A 等桥输出、桥等 A 因子”的接线循环。
- `applied` 表示桥对匹配原始帧写入有界 6D 左乘修正；`no_match` 表示该帧关闭时没有可用 6D 因子；`ignored_non_pose` 是同一 factor topic 上的 m 维因子，属于预期忽略。
- `fl2_vio_node processed=6` 表示未修改 VIO 的图像回调完成了 6 次处理，**不是 6 次视觉状态更新，也不是 6 次桥 applied**。没有逐帧证明每次 VIO 处理对应哪个修正 sequence，更没有精度或收益结论。

## 3. 关键实现与排障记录

- A 独立宿主复用原 `loadPipelineOptions`，避免两套相机/KLT/深度/外参默认值；默认不启用导出、彩色落盘、PCD 或轨迹输出。
- 快照在重投影 build 后按 feature id 同时匹配 tracked 与 depths，不依赖数组顺序；m 与 6D 共用单调 sequence。
- 外部原始 LIO 基准模式不累计 A 自己的 `pose_offset_`；缺失曝光位姿时丢弃旧 pending correction，避免下一帧误发过期 delta。
- Retail 使用 `config/retail_lio.yaml`、`config/retail_fl2.yaml`、A 包内 `combo_retail_camera_fl2.yaml`；A/FL2 图像 offset 均为 `+0.1 s`。
- FL2 `world_cloud` 非空时不再叠加 `points.point_w`，避免同一 `_pv_list` 重复加权。
- 回放/处理滞后时不放宽未来位姿安全门，不把旧因子 clamp 到新帧；采用降速、有界图像延迟队列和可配置 pose history 跨度。
- 6D 桥接模式显式打开辅助门控（FL2 不提供 Super-LIO 退化签名）；m 维因子组不改变该门控。
- 运行器使用独立 ROS domain（≤232）、setsid 进程组和本轮 PID 清理，无全局 pkill。当前最终版本向 `ros2 run` 的直接节点子进程发 SIGINT，再对残留本轮进程组 KILL，并记录包装器退出状态。`exit_recheck`（Super-LIO LIO-only）与 `exit_recheck_final`（FL2 LIO-only）已直接验证当前脚本：前者 super_lio/TUM exit=0，后者 time_relay/camera/TUM exit=0、fl2_lio exit=245。早期 `shutdown_recheck` 的 `exit=...;final_exit=...` 来自上一版回收逻辑，不能当作当前脚本的逐进程记录；早期 `runs_final` 主矩阵同样没有回填退出码。
- 输出目录必须原子新建，防止显式 `OUT` 覆盖旧 manifest/log/trace；TUM 录制器已处理 SIGINT/外部 shutdown 的正常退出。

## 4. 未通过/未验证项与限制

1. **FL2 SIGINT 段错误**：LIO-only、A image 和桥接组均出现。`shutdown_recheck` 与当前脚本的 `exit_recheck_final` 均只向真实节点发一次 SIGINT，仍记录 `signal_handler(signum=2)` 后 `[ros2run]: Segmentation fault`；当前 manifest 明确记录 fl2_lio `exit=245`（该数值不能直接换算为 128+signal）。因此它不是桥引入，也不是重复进程组信号造成；本轮未修改 D 去修复。已处理帧和 TUM 写盘在崩溃前完成，但不能声称“所有组干净退出”。
2. **D 零修改无法由 Git 证明**：`solution_d_fastlivo2/ws_src/` 整个目录当前为 untracked，`git diff` 为空和 manifest 的 status 哈希都没有修改前基线意义。只能声明本轮没有编辑 D `ws_src`，不能声称 Git 独立证明其历史未被修改。
3. 未做轨迹 ATE、同起止时刻/同有效时长的严格矩阵、重影、画质、CPU/延迟或实时性对比；各组实际覆盖窗口不同。
4. FL2 6D 修正只重算 `lidar_pose`、`propagated_pose`、`odom.pose`，保留点云、twist、速度、bias、重力、协方差和图像时间。它是有界世界左乘位姿辅助，**不等价于完整 19D 光度紧耦合，也不证明 full-state 一致性**。
5. 没有验证修正后的 LIO 内部地图、IMU 状态与桥接输出位姿在后续 LIO 传播中的一致性；桥接帧主要供下游 VIO 消费，不应据此声称 FL2 LIO 主状态已被闭环修正。
6. 普通运行仍可能加载系统 OpenCV 运行库，不能声称所有依赖 ABI 完全隔离。

## 5. 历史尝试

早期证据保留在 `/home/ywj/p2_tmp/a_lightweight/runs/`，其中包含 Super-LIO 初次注入、FL2 时间 offset 定位、world cloud 重复、m/6D sequence 碰撞和 `late_factor` 排查。它们是调试历史，不应替代上述最终矩阵；尤其早期“FL2 applied=0”的结论已被 `runs_final` 的 raw-frame 独立供给与 `image_time` 复测 supersede。
