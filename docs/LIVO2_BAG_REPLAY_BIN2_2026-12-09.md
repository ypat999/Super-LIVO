# FAST-LIVO2 离线回放出彩色点云（2×2 binning bag）

适用：把 `bag_record` 录出的 `/left_camera/image + /livox/lidar + /livox/imu` 单 bag，
用 `third_party/FAST-LIVO2-ROS2` 离线跑紧耦合，输出彩色点云与轨迹。
验证日期 2026-12-09，验证 bag `20261209_121920`（2×2 binning，640×512，120 s）。

## 1. 前提

- bag 图像已按 binning 缩小（本例 640×512），雷达是 `livox_ros_driver2/msg/CustomMsg`
- 编译工作区 `/home/ywj/fastlivo2_ws`（`src/fast_livo` 软链到 `third_party/FAST-LIVO2-ROS2`，
  `src/rpg_vikit` 是 vikit 副本，Sophus 在 `deps/`）
- 源码若有改动必须先重编，否则跑的是旧二进制：

```bash
cd /home/ywj/fastlivo2_ws && ./build.sh --packages-select fast_livo
```

## 2. 两处必改的标定

### 2.1 内参：按 binning 比例缩小

以 `solution_d_fastlivo2/config/camera_hik_pinhole.yaml`（12-02 棋盘标定，RMS 0.281 px）
为基准，`fx/fy/cx/cy` 与宽高同乘 0.5，畸变系数不变。2×2 → 640×512：

```yaml
/**:
  ros__parameters:
    cam_model: Pinhole
    cam_width: 640
    cam_height: 512
    scale: 1.0
    cam_fx: 355.80453335875      # 711.6090667175 / 2
    cam_fy: 355.66758799025      # 711.3351759805 / 2
    cam_cx: 323.21932393475      # 646.4386478695 / 2
    cam_cy: 245.5105762872       # 491.0211525744 / 2
    cam_d0: 0.0
    cam_d1: 0.0
    cam_d2: 0.0
    cam_d3: 0.0
```

`cam_d*` 必须留 0：本仓库 vikit 的 `PinholeCamera::world2cam` 会按 `cam_d` 再加一次畸变，
而图像已经在 `LIVMapper::img_cbk` 里用 `camera.dist_coeffs` 去过畸变，两者同时开会重复加畸变。

### 2.2 主参数：在 solution_d 配置上改三处

以 `solution_d_fastlivo2/config/fastlivo2_mid360_hik.yaml` 为底：

```yaml
time_offset:
  img_time_offset: <实测值>        # 例：bag 20261209_121920 为 -206597948.056173
camera:
  undistort_en: true
  dist_coeffs: [4.9717086700000000e-02, -4.8341262900000000e-02,
                -1.9732120000000000e-04, -1.3450570000000000e-04]   # 与 2.1 同一套标定
pcd_save:
  pcd_save_en: true
  filter_size_pcd: 0.02
  interval: -1
```

时间偏移不用现场标定脚本，直接按 bag 统计：相机戳是宿主墙钟（≈1.79e9），雷达戳是
模拟 GPS 的 2020 纪元（≈1.59e9），差约 −2.066e8 s。把 bag 里每张图按**收包时间**最近邻
配到雷达帧，取 `lidar_stamp - img_stamp` 的中位数即可；配对抖动约 ±50 ms，所以
`rolling_shutter.td_estimate_enable` 保持 true 跟踪慢漂。

外参 `Rcl/Pcl` 直接用 `solution_d` 那套（LiDAR→Camera），binning 不改变外参。

## 3. 运行

```bash
#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source /home/ywj/fastlivo2_ws/install/setup.bash
export ROS_DOMAIN_ID=77               # 与其它实验隔离

BAG=/path/to/bag                      # 含 metadata.yaml + *.mcap
CFG=/path/to/config                   # 上面两份 yaml 所在目录
SRC=/home/ywj/git/Super-LIVO/third_party/FAST-LIVO2-ROS2
OUT=/home/ywj/slam_data/output/livo_$(date +%m%d_%H%M%S)
mkdir -p "$OUT/log/pcd" "$OUT/log/result"

# 产物路径由编译期 ROOT_DIR 决定，软链到本次输出目录
[ -L "$SRC/Log" ] || { [ -d "$SRC/Log" ] && mv "$SRC/Log" "$SRC/Log.bak.$(date +%s)"; ln -s "$OUT/log" "$SRC/Log"; }

# 相机内参走 parameter_blackboard，vikit 的 getRemoteParam 跨节点读取
/opt/ros/humble/lib/demo_nodes_cpp/parameter_blackboard \
  --ros-args -r __node:=parameter_blackboard --params-file "$CFG/camera_bin2.yaml" &
PB=$!; sleep 3

/home/ywj/fastlivo2_ws/install/fast_livo/lib/fast_livo/fastlivo_mapping \
  --ros-args --params-file "$CFG/fastlivo2_bin2.yaml" &
APP=$!; sleep 5

ros2 bag play "$BAG" --rate 1.0

# 关键：等积压处理完再退出（见第 4 节）
# 轮询 app.log 的最后一条 "Get LiDAR" 时间，达到 bag 末端后再发 SIGINT
```

停止：`kill -INT $APP`，等进程真正退出（退出时才写 PCD）。不要 `kill -9`。

产物：

```
$OUT/log/pcd/all_raw_points.pcd          彩色整图（未降采样）
$OUT/log/pcd/all_downsampled_points.pcd  filter_size_pcd=0.02 降采样
$OUT/log/result/<seq_name>.txt           TUM 轨迹
```

## 4. 坑

1. **必须等积压清空再发 SIGINT**。回放速度高于处理速度时积压会到 30 s 量级；shutdown 后
   还有缓冲帧要走，代码会去建 publisher，抛
   `could not create publisher: rcl node's context is invalid` 直接 abort。判据：`app.log`
   里最后一条 `Get LiDAR, its header time` 达到 bag 末端且日志 5 s 不再增长。
   按此处理后，PCD 正常写完（退出瞬间仍可能段错误，但文件已落盘）。
2. **`ros2 run` 的 SIGINT 不下发**给子进程，别对 wrapper 发信号；直接控制二进制 PID 或用
   `ros2 launch`。
3. 残留的 `parameter_blackboard` 会让 `camera_loader` 读到空/旧参数。不同 `ROS_DOMAIN_ID`
   互不影响，同一域内先清掉再启动。
4. 回放时 `rosbag2_player` 报 `Message queue starved` 是处理跟不上导致的正常告警，不影响
   结果，只是把回放拉长。
5. 相机偶发丢一两帧（≈3%）不影响雷达建图与着色；视觉帧被坏帧护栏跳过属预期。

## 5. 验收

`20261209_121920` 实测：

| 项 | 值 |
|---|---|
| 雷达 / 相机 / IMU | 1207 帧 / 1162 张 / 24150 条 |
| VIO 接受 | 1001 帧（LIO 1207） |
| 彩色整图 | 1,238,379 点，19 MB |
| 降采样 | 548,368 点，8.4 MB，着色率 100% |
| 包围盒 | 41 × 28 × 4.3 m |

## 6. 全量着色（默认配置）

`preprocess.filter_size_surf: 0.0` 表示**不做体素降采样**：LIO 与着色都直接用去畸变原始点。
配合本节两处代码改动（已在 `src/LIVMapper.cpp`）：

1. 叶长为 0 时跳过 `setLeafSize`，并把 `feats_down_body` 直接置为 `feats_undistort`；
2. 着色云在 `filter_size_surf<=0` 时强制取 `feats_undistort`；
3. **关键**：LIO 帧也把整帧扫描缓存进 `pcl_wait_pub`，等下一次 VIO 一并着色。
   否则 VIO 触发时刻不固定，大量事件只拿到小半个扫描（实测中位数仅 758 点），
   这才是原来点云稀疏的主因。

默认配置见：
`solution_d_fastlivo2/config/fastlivo2_mid360_hik_bin2_dense.yaml`（主参数，2×2 binning）
+ `solution_d_fastlivo2/config/camera_hik_bin2_pinhole.yaml`（640×512 内参）。

回放速度：**用 1.0 倍速，不要慢放**。实测同一 bag：

| rate | 彩色 raw 点数 | 文件 |
|---|---|---|
| 0.5 | 3,159,075 | 49 MB |
| 1.0 | **6,546,564** | 100 MB |

慢放反而更差：VIO 触发次数随慢放减少，每次要一次性着色更多帧，而着色只用单一位姿，
攒得越多、位姿越不匹配，落在视场内的点越少。1.0 倍速下 VIO 触发更密，平均 2 帧/次。

全量模式对比原默认（`filter_size_surf: 0.1`）：

| | 0.1 | 0.0 |
|---|---|---|
| 彩色点数 | 1,238,379 | 6,546,564（5.3×） |
| 5 cm 体素 | 203,317 | 423,701 |
| 末端位姿 | (-12.50, -2.76, 0.39) | (-12.50, -2.49, 0.40) |

注意：**板端实时建图不要用 0.0**。RK3568 上单帧 1.8 万点做 5 次迭代会明显掉速，
实时配置保持 `0.1`；全量只用于离线出图。
