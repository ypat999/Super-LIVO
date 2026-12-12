# C 独立 VIO 的 LioFrame / VisualFactor 分组适配

本包只包含方案 C 的分组实验适配：C 因子导出器、FL2/Super-LIO 宿主、
pose-6 更新器、合成探针与四组顺序脚本。C 算法库 `super_livo_visual_c`
不链接 FL2/Super-LIO；D 的共享 exporter、A/B、Super-LIO 子模块和 FL2 fork
均不在本包中修改。

## 1. 构建与 source 顺序

```bash
cd ~/git/Super-LIVO
source /opt/ros/humble/setup.bash
source install/setup.bash
source solution_d_fastlivo2/ws/install/setup.bash
source third_party/Super-LIO/install/setup.bash
MAKEFLAGS=-j2 taskset -c 10,11 colcon build \
  --base-paths solution_c_high_precision_vio \
  --packages-select super_livo_visual_c_split_bridge \
  --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source solution_c_high_precision_vio/install/setup.bash
```

实际机器若使用 `~/fastlivo2_ws` 与 `~/git/3d_dog_navi_ros2`，先 source
这两个工作区，再 source 主工作区。脚本会按以下顺序 source：

```text
/opt/ros/humble
~/fastlivo2_ws（若存在）
Super-LIVO/install
~/git/3d_dog_navi_ros2/install（若存在）
solution_d_fastlivo2/ws/install
third_party/Super-LIO/install
solution_c_high_precision_vio/install
```

## 2. 四组实验

```bash
PKG=solution_c_high_precision_vio/super_livo_visual_c_split_bridge

# 先展开命令，不启动节点
OUT_ROOT=/tmp/c_matrix_dry DRY_RUN=1 \
  bash $PKG/scripts/run_matrix.sh

# 四组顺序执行；默认 banner4、45 s、2x、CPU 8,9、domain 131..134
OUT_ROOT=/tmp/c_matrix_001 BASE_DOMAIN=130 CPU_SET=10,11 \
  PLAY_SECONDS=45 RATE=2.0 \
  bash $PKG/scripts/run_matrix.sh

# 只跑部分组（不要用 GROUPS，它是 Bash 只读数组）
MATRIX_GROUPS='super_vio super_c' OUT_ROOT=/tmp/c_super_001 \
  bash $PKG/scripts/run_matrix.sh
```

单组：

```bash
OUT=/tmp/c_super_c_test ROS_DOMAIN_ID=141 CPU_SET=10,11 \
  PLAY_SECONDS=35 RATE=1.0 INJECT=true \
  bash $PKG/scripts/run_group.sh super_c
```

支持 `fl2_vio|fl2_c|super_vio|super_c`。`fl2_vio` 复用 D 的
`run_split_bag.sh`；`super_vio` 使用 Super 桥 + FL2 光度 VIO；
`fl2_c`/`super_c` 使用本包 C exporter 与对应 LIO 宿主。

**参数覆盖规则**：Humble 实测后加载的 params-file 可能覆盖先前的命令行
`-p`。脚本把每组的最终差异写入输出目录的 `*_overrides.yaml`，并放在所有
基础 YAML 之后；不要再依赖命令行同名 `-p` 覆盖 YAML。

FastDDS 下 `ROS_DOMAIN_ID` 不要超过 200（脚本会拒绝 >200），否则可能在
节点启动前报 `Calculated port number is too high`。

## 3. 坐标、时间与回注边界

| 组 | 宿主状态/因子 body | C 的 T_bc | 说明 |
|---|---|---|---|
| `fl2_c` | `imu` / `imu` | `T_ic` | FL2 `_state` 是 T_wi |
| `super_c` | `imu` / `imu`（兼容旧 `lidar`） | `T_ic`（lidar 模式为 `T_il^-1 T_ic`） | 当前 Super-LIO `NavState/ESKF` 与 `/lio/imu/odom` 是 T_wi；D 公共桥可自动转换 body |

`c_split.T_il` 与 `split.T_il` 使用标准行优先 4×4：

```text
T_il = [ R_il(3x3), t_il(3); 0 0 0 1 ]
p_i = R_il p_l + t_il
```

C exporter 额外接受 `c_split.T_il` 的 12 项简写
`[t(3), R row-major(9)]`。`super_c` 会检查 LioFrame 内的 T_il 与配置是否
一致；不一致时拒绝该帧并增加 `invalid_frame`，不会静默混用外参。

图像时刻统一为 `header.stamp + super_livo_visual.img_time_offset`。
C 快照中的每个观测携带 `host_stamp`，在宿主 T_wb 历史中插值；超出历史
边界不钳制、不外推。世界点由**宿主位姿**固定，不把 C 独立 VIO 世界经
Sim3 对齐后冒充宿主世界。

FL2 首版回注明确为：

```text
state_update=pose6-only
timing=deferred-post-lio
map_effect=next-frame-no-map-rewrite
```

只更新 `_state.rot_end/pos_end`、19×19 协方差及高频 IMU 前向链的种子；
不重写当前体素地图，不更新速度、bias、重力或曝光数值。原始里程计已经
发布，修正位姿只写入独立 `fl2_corrected.tum` 和后续传播，不改变已发布
历史。Super-LIO 使用其既有 `UpdateObserve/UpdateObserveFull` 路径。

## 4. 输出与计数

每组输出到 `$OUT_ROOT/<group>/`：

- `summary.json` / `summary.md`：拓扑、body、inject、deferred 语义、
  节点退出状态、帧/因子计数、配置与源码哈希、HEAD。
- `node_status.tsv`：本脚本直接启动节点的 PID 与 wait 退出码。
  `139`/`245` 通常对应 SIGSEGV，`137` 多为脚本收尾 SIGKILL；runner 的
  `returncode=0` 不代表节点没有崩溃。
- `c_exporter.log`：`published/rejected/no_history/future_snapshot/
  invalid_frame/resets/duplicate_frame/history`。
- `super_host_trace.csv`：Super 宿主每次因子结果。
- `fl2_host_trace.csv`、`fl2_corrected.tum`：FL2 因子结果与 raw/corrected
  位姿（仅在节点运行到 hook 后产生）。
- `c_export_trace.csv`：每个 C 快照的发布/拒绝原因和历史长度。
- `run_overrides.yaml`：实际最后加载的组级参数。

缺失计数显示 `null`，不是 0。`published/applied` 只证明消息或状态更新
链路，**不证明精度提升**。

## 5. 合成因子探针

真实 C 快照可能因跟踪/尺度/时间门控而为 0。此时可用真实 LioFrame 构造
有界合成重投影因子，单独验证宿主订阅与更新路径：

```bash
# Super-LIO：先启动 super_c 与 bag，再在另一个终端 source 同一 ROS 环境
python3 scripts/probe_live_factor.py \
  --frame-topic /lio/superlio/frame \
  --factor-topic /lio/c/visual_factor \
  --body-frame lidar --sequence 9501 \
  --shift-px 20 --repeat-publish 5 --timeout 15

# FL2（节点稳定运行后）
python3 scripts/probe_live_factor.py \
  --frame-topic /lio/c_fl2/frame \
  --factor-topic /lio/c/visual_factor \
  --body-frame imu --sequence 9601 \
  --shift-px 20 --repeat-publish 5 --timeout 15
```

合成点是用当前宿主位姿和单位 `pose_bc` 生成的，只证明 ROS 订阅、门控、
去重与状态更新，不证明真实相机外参或精度。

## 6. 当前已知限制（2026-12-06）

- `super_c` 已实测：`inject=1`、`ExternalObserve` 持续调用；合成因子
  seq 9501 产生 `applied=1, rows=16`，重复发布只增加 `duplicate`。
  真实 bag 的 4 个 C 快照曾全部因 `future_snapshot` 未导出，因此该轮
  `published=0/applied=0`，不能称为真实视觉闭环。
- `fl2_c` 的 pose-6 数学、门控、sequence 去重和 raw/corrected 记录已
  实现并有单元测试；但 C 专属节点在当前工作树的首帧 LIO 数值阶段存在
  段错误，尚未完成真实 bag 消费验证。`host_enabled=false` 也可复现，
  崩溃点位于 `VoxelMapManager::StateEstimation`，早于 C 的 LioFrame/因子
  hook。矩阵必须把该组视为阻塞，不能用 D 的 `fl2_lio_node` 结果替代。
- `super_vio` 不消费 C 因子，summary 的 `inject=null` 是正确语义。
- 已知 `test_init_aligner.RecoversScaleGravityBias` 仍失败，属于 C 初始化
  旧问题；本包新增 10 个测试全部通过，C 既有 10 个测试套件 31 用例与
  D `test_split_types` 通过，不声称全量测试全绿。
