# 雷达-相机时间同步与帧内相位排查记录（time_sync）

- 日期：2026-12-04
- 数据包：`/home/ywj/slam_data/livo_bag/time_sync`
- 场景：机身原地静置，用纸板在相机前快速晃动，观察雷达点云与图像中运动目标的对应关系
- 目标：判断同步后雷达与相机是否真正同时曝光，以及能否测出相机曝光落在雷达扫描帧内的偏移
- 本文口径：**已证实** = 有日志/数据/源码直接支持；**推断** = 与证据一致但未独立验证；**未证实** = 现有数据无法判定

> 本文主体记录 `time_sync` / `time_sync_1` 数据包相关实验。§12 为 2026-12-05 至 2026-12-07 的补充：扩展到 `Retail_Street`、第三方“时间戳对齐度量”脚本复核，以及更换相机 USB 线后的链路复测；不涉及彩色地图质量分析。

---

## 0. 结论摘要

1. **同步板同时做两件事，但它们不是同一种同步：**
   - 以 10 Hz 上升沿触发相机；
   - 通过模拟 GPS（PPS + GPRMC）给 Mid-360 提供设备时钟基准。Viewer 中 `last sync time` 持续刷新说明 GPS 校钟有效；没有真实 GPS 时，设备时间停在模拟 GPRMC 中的纪元（约 2020-05）是正常现象。
2. **GPS/PPS 是 1 Hz 的校钟信号，不是逐帧扫描触发。** 它不能证明雷达扫描帧与相机曝光在帧级或帧内相位上锁定。
3. **软件驱动可能丢弃雷达 GPS 设备时间。** 生产 launch 默认 `LIVOX_HOST_TS=1`，使 `GetEthPacketTimestamp()` 对每个 UDP 包返回宿主 `now()`，即使包类型是 `kTimestampTypeGps`。因此必须先确认录制时该开关状态，才能解释 bag 中的 stamp 与 `offset_time`。
4. **time_sync bag 的雷达 stamp 表现为宿主收包时间轴**：2026 纪元、帧间隔 std ≈ 4.2 ms，符合 `LIVOX_HOST_TS=1`。所以本文测到的约 **−50 ms** 最优偏移，只是“宿主收包/组帧时间 vs 相机 dev_ts→宿主映射”的**软件时间轴差异**，不能直接解释为相机硬件曝光滞后。
5. **帧内相位未能可靠测定。** 按现有 stamp 统计，图像位于雷达帧首后 6.6–25.9 ms（中位 18.1 ms），但该统计基于宿主时间戳，不是真实设备采样时刻；纸板运动速度和棕色掩码也不足以分辨 10 ms 级切片。
6. 要回答“是否同时曝光、帧内偏移多少”，需要用 **`LIVOX_HOST_TS=0`** 重录，并同时保留雷达 GPS 时间戳、相机 `dev_ts` 与触发沿/PPS 记录，再配合高速锐利边缘目标测量。
   - **已完成一轮重录（`time_sync_1`，原始设备时间戳）**：雷达点时间轴已干净（发布间隔 std 0.23 ms），测得相机 stamp 相对 **GPS 100 ms 发布桶首点**约 **44 ms**。但该“帧首”是驱动按 GPS 时间切出的桶首点，不一定是物理扫描帧首；相机 `nDevTimeStamp` 的事件语义也未获官方明确，因此 **44 ms 不能当作曝光相对真实扫描窗的帧内偏移**。详见 **§10.6.1、§11**。
7. **2026-12-05—12-07 补充**：`Retail_Street` 的 1355 对图像/雷达 header 逐纳秒相同，但这不能证明物理同步；光流—IMU 复测支持约 **+108 ms** 的有效处理时间补偿。第三方“0 ms”脚本的配套驱动会把雷达 `base_time` 注入图像 header，且最近邻匹配会折叠 100 ms 整周期。12 月 7 日换线后相机仍只能间歇出帧并伴随 USB reset，尚不能评价新线改善。详见 **§12**。

---

## 1. 数据包基本信息

| 项目 | 数值 |
|---|---|
| 时长 | 10.49 s |
| 图像 `/left_camera/image` | 98 帧，1280×1024，`bgr8` |
| 雷达 `/livox/lidar` | 105 帧，Mid-360 CustomMsg |
| IMU `/livox/imu` | 2107 条 |
| 相机曝光（rosout） | **9900 µs**，增益 16 dB |
| 图像 stamp 间隔 | 397/399 个样本为 100 ms，仅少量 200 ms 缺口 |
| 雷达 stamp 间隔 | 中位 99.89 ms，范围 86.5–110.3 ms，std ≈ 4.16 ms |
| 雷达帧内 `offset_time` | 最大约 92.6 ms |

图像与雷达 stamp 均为 2026 年纪元（`17963744xx`），与录制宿主时钟一致。

### 1.1 纸板运动时间段

通过相邻图像差分，纸板大致以约 1.3–1.4 s 为周期往复晃动，中间有短暂静止间隙：

- 2.8–3.8 s
- 4.2–5.2 s
- 5.6–6.5 s
- 6.9–7.9 s
- 8.3–9.3 s
- 9.6–10.3 s（末尾纸板可能出画，结果不可靠）

---

## 2. 同步与时间戳链路

### 2.1 相机

源码：`tools/hik_camera_cpp/src/hik_camera_publisher.cpp`

- `TriggerMode=ON`；
- `TriggerSource=Line2`（可覆盖为 Line5/Software）；
- `TriggerActivation=0`，上升沿；
- `ExposureAuto=OFF`、`GainAuto=OFF`；
- `ExposureTime` 从设备读取，本包实测 9900 µs；
- `dev_ts` 为相机 100 MHz 设备计数器（1 tick = 10 ns）；
- `makeStamp()` 用启动阶段 `now() - dev_sec` 的 10% 分位作为固定 host 偏移，之后不再更新。

**物理语义**：触发上升沿启动曝光，曝光持续约 9.9 ms，曝光中点约在触发后 5 ms。`dev_ts` 具体对应触发沿、曝光开始还是曝光结束，需要向海康确认；当前代码注释只写“触发沿附近”，并非曝光中点。

### 2.2 雷达设备层：模拟 GPS 校钟

Livox 官方 GPS 同步原理：

1. GPS 时钟源每秒发出一个 PPS 硬件脉冲；
2. 随后通过 GPRMC/GNRMC 数据给出该脉冲上升沿对应的时间；
3. 设备收到 PPS 上升沿并解析时间后，把点云时间设为 GPS 时间并持续累加，后续 PPS 继续校准。

因此：

- Viewer 的 `Sync Type = GPS`、`last sync time` 持续刷新，说明**设备时间基准正在被 PPS/GPRMC 校准**；
- 无真实 GPS 时，触发板发出的模拟 GPRMC 仍可提供一个有效但“虚构日期”的时间基准（约 2020-05）；
- **PPS 频率为 1 Hz，不负责逐帧触发扫描，也不决定相机曝光落在雷达扫描窗口的位置。**

### 2.3 雷达驱动层：`LIVOX_HOST_TS` 可能覆盖 GPS 时间

当前源码 `third_party/livox_ros_driver2/src/comm/pub_handler.cpp`：

```cpp
uint64_t PubHandler::GetEthPacketTimestamp(uint8_t timestamp_type,
                                          uint8_t* time_stamp,
                                          uint8_t size) {
  LdsStamp time;
  memcpy(time.stamp_bytes, time_stamp, size);

  // 强制宿主时间戳：见文件顶部 kForceHostTs 注释
  if (kForceHostTs) {
    return std::chrono::high_resolution_clock::now().time_since_epoch().count();
  }

  if (timestamp_type == kTimestampTypeGptpOrPtp ||
      timestamp_type == kTimestampTypeGps) {
    return time.stamp;
  }

  return std::chrono::high_resolution_clock::now().time_since_epoch().count();
}
```

`kForceHostTs` 由环境变量 `LIVOX_HOST_TS=1` 启用；生产 launch `tools/livox_mid360/msg_MID360_launch.py` 默认启用：

```python
additional_env={'LIVOX_HOST_TS': '1'},
```

启用后：

- 每个 UDP 包的 `packet.time_stamp` 被替换为**收包时刻**；
- 包内点仍按 `i × point_interval` 累加；
- 驱动同时关闭 `is_timestamp_sync_`，强制走墙钟 `publish_interval` 分帧（`pub_handler.cpp` 约 L113-116）；
- 因此 `base_time / offset_time` 含有网络接收与调度抖动，**不再是严格的设备采样时间轴**。

### 2.4 CustomMsg 的 stamp 与 offset 定义

在保留设备时间的情况下：

- `lddc.cpp::InitCustomMsg()`：`timestamp = pkg.base_time`，同时写入 `timebase` 与 `header.stamp`；
- `pub_handler.cpp::GetLidarBaseTime()`：`return points_clouds_.at(0).offset_time`；
- 每个点：`offset_time = pkt.time_stamp + i * pkt.point_interval`；
- `FillPointsToCustomMsg()`：`point.offset_time = point.offset_time - pkg.base_time`。

即：

- `header.stamp` = 该发布帧**第一个点的时间**，不是帧中点或帧尾；
- 每点 `offset_time` 是相对帧首的采样偏移；
- 一帧覆盖约 0–93 ms（旧包）。

> **术语修正（见 §10.6.1）**：GPS 同步模式下，这里的“帧”是驱动按 GPS 整 100 ms 条件切出的**发布时间桶**；桶首点不一定是 Mid-360 物理扫描窗起点。因此 `header.stamp + offset_time` 能给出每个点的准确设备时间，但不能自动给出“相对物理扫描帧首”的相位。

在 `LIVOX_HOST_TS=1` 时，上述结构不变，但 `pkt.time_stamp` 已变为宿主收包时刻。

---

## 3. 纸板投影测量

### 3.1 外参和内参

使用 FAST-Calib 结果：

```text
p_cam = Rcl · p_lidar + Pcl

Rcl = [-0.012272, -0.999870, -0.010512,
        0.480654,  0.003320, -0.876904,
        0.876825, -0.015814,  0.480550]
Pcl = [ 0.018498, -0.150825, -0.040557]

fx=711.609, fy=711.335, cx=646.439, cy=491.021
```

图像先按 `k1=0.0497171, k2=-0.0483413, p1=-0.000197321, p2=-0.000134506` 去畸变。

静态背景下，雷达点投影与墙面、红色标语、玻璃隔断、桌面边缘基本重合，说明外参可用于本次定性/相对测量。

### 3.2 点时刻还原

对每个雷达点：

```text
t_point = lidar_header_stamp + offset_time
```

注意：在 `LIVOX_HOST_TS=1` 时，这只是“宿主收包时间 + 包内假定点间隔”，不是真实设备采样时刻。

### 3.3 图像纸板掩码

纸板典型区域的 HSV：

| 区域 | H 中位 | S 中位 | V 中位 |
|---|---:|---:|---:|
| 纸板 | 18 | 114 | 105 |
| 浅绿墙面 | 43 | 58 | 184 |

使用阈值：

```text
H ∈ [9, 28], S ≥ 70, V ∈ [35, 200]
```

并做 9×9 邻域均值平滑，容忍 1–2 px 投影误差。

### 3.4 delta 扫描

对每个候选“图像曝光偏移” `delta`：

1. 为每个雷达点选择 `t_img + delta` 最近的图像；
2. 将点投影到该图像；
3. 统计投影位置落在纸板棕色概率图上的平均命中率；
4. 在 `delta ∈ [−100, +20] ms` 内以 5 ms 步长扫描。

主要统计距离为 **1.1–1.9 m** 的近距点（纸板主体），并用 3–8 m 背景点作对照。

---

## 4. 测量结果

### 4.1 总体曲线

近距点棕色命中率（`|dt| < 50 ms`）：

| delta | 命中率 |
|---:|---:|
| −100 ms | 0.755 |
| −80 ms | 0.772 |
| −60 ms | 0.783 |
| **−50 ms** | **0.786** |
| −40 ms | 0.786 |
| −20 ms | 0.777 |
| 0 | 0.758 |
| +20 ms | 0.735 |

峰值约在 **−50 ms**，−40～−55 ms 为平台。

远距背景点（3–8 m）命中率仅约 **0.04–0.08**，且不随 delta 明显变化，说明曲线不是外参或投影整体偏移造成的。

### 4.2 分时间段

| 时间段 | 最优 delta |
|---|---:|
| 2.8–3.8 s | −40 ms |
| 4.2–5.2 s | −50 ms |
| 5.6–6.5 s | −50 ms |
| 6.9–7.9 s | −20 ms |
| 8.3–9.3 s | −40 ms |
| 9.6–10.3 s | −100 ms（疑似出画，不可靠） |

有效段的最优值大致落在 **−20～−60 ms**，方向一致，但存在约 ±20 ms 的段间波动。

### 4.3 如何解释这个 −50 ms

在本实验的时间轴上，`delta < 0` 表示把参与匹配的图像时刻向更早方向调整后，投影命中率提高。

但由于：

- 雷达 stamp/offset 很可能是 `LIVOX_HOST_TS=1` 的宿主收包时间；
- 相机 stamp 是 `dev_ts + 固定 host 偏移`；
- 两者都含不同的传输、排队和组帧延迟；

因此 **−50 ms 只能解释为两条软件时间轴之间的相对偏差**，不能直接等同于：

- 相机曝光滞后 50 ms；
- 雷达扫描滞后 50 ms；
- PPS 与相机触发存在 50 ms 硬件相位差。

---

## 5. 帧内相位统计（宿主时间轴）

按每帧图像 stamp 与最近雷达帧首的关系：

```text
phase = t_img_stamp − lidar_header_stamp
```

结果：

- 匹配到 97 帧；
- 范围 **6.6–25.9 ms**；
- 中位 **18.1 ms**；
- 直方图（10 ms 桶）：
  - 0–10 ms：1 帧
  - 10–20 ms：85 帧
  - 20–30 ms：11 帧

雷达周期中位 99.89 ms，图像周期 100.00 ms，因此两者相位存在缓慢变化的条件。

**但必须限定**：这些数值来自宿主收包/组帧时间戳，不是真实扫描采样时刻，不能用来断言“相机曝光在雷达帧内 18 ms 处”或“真实硬件相位一定漂移”。

---

## 6. 帧内切片测量为何没有成功

尝试按雷达点相对帧首的 `offset_time` 分桶（0–100 ms，10 ms/5 ms 桶），统计各桶投影到纸板棕色区域的概率：

- 各桶命中率约在 **0.72–0.84** 之间波动，没有出现窄峰；
- 不同相位组的 top 桶不一致，且频繁出现在扫描边界；
- 因此无法可靠给出“曝光对应雷达帧内第几毫秒”。

主要原因：

1. 纸板在约 93 ms 扫描窗内持续移动，但运动速度不足以让 5–10 ms 的切片产生显著颜色/轮廓差异；
2. 棕色阈值包含少量木色背景，掩码不够锐利；
3. Livox 非重复扫描使不同 offset 桶的空间覆盖不均匀，桶间差异可能来自采样位置而非运动；
4. `LIVOX_HOST_TS=1` 使 offset 基于收包时刻，进一步模糊了真实采样时间；
5. 单帧图像是 9.9 ms 曝光，本身也会在运动方向上产生少量拖影。

---

## 7. 限制与未证实项

> 以下是 `time_sync` 旧包时点的判定；`time_sync_1` 复测及外部资料核查后的更新见 **§10.6.1、§11**。其中“雷达发布帧首”已进一步明确为驱动的 GPS 100 ms 时间桶首点，不等于物理扫描帧首。

### 已证实

- 相机为 Line2 上升沿触发，曝光约 9.9 ms；
- 雷达设备层可通过模拟 GPS/PPS 校钟，Viewer 的同步刷新与 2020 纪元并不矛盾；
- `LIVOX_HOST_TS=1` 会在驱动中用宿主 `now()` 覆盖 GPS/PTP 包时间；
- time_sync 的雷达 stamp 与该行为一致；
- 纸板投影的棕色命中率随软件时间轴 delta 呈平滑变化，峰值约 −50 ms。

### 推断

- time_sync 录制时很可能启用了 `LIVOX_HOST_TS=1`；
- −50 ms 主要反映两条软件时间轴的传输/组帧/标定差异；
- 相机曝光窗口与雷达扫描帧之间是否存在固定硬件相位，目前没有证据可以确认或否认。

### 未证实

- 相机曝光中点相对雷达真实帧首/扫描窗口的精确 offset；
- 雷达扫描帧是否被触发板事件级同步（补丁注释中有“同步板同时触发雷达与相机”的设计意图，但本次未获得触发波形或设备帧复位证据）；
- `dev_ts` 对应触发沿、曝光开始还是曝光结束；
- PPS 与相机 10 Hz 触发网格的硬件相位关系；
- 卷帘/读出是否引入行级时间偏差。**外部资料已确认 MV-CB013-A0UC-S 为全局快门（见 §11），因此不存在卷帘曝光行级倾斜；但读出/传输延迟及 `nDevTimeStamp` 对应的事件点仍未确定。**

---

## 8. 下一步：如何测准真实帧内偏移

### 8.1 必须先统一到真实设备时间

重录时：

1. 设置 `LIVOX_HOST_TS=0`（或移除该环境变量）；
2. 确认雷达数据包 `timestamp_type=2`（GPS）且 stamp 为模拟 GPRMC 的纪元；
3. 保留相机 `dev_ts` 与 host 映射日志；
4. 记录触发板 PPS、相机触发脉冲；如有条件，用示波器/逻辑分析仪同时抓：
   - PPS；
   - 相机 Line2 触发；
   - 雷达相关同步输入。

### 8.2 目标：产生毫秒级锐利事件

纸板持续晃动不够，建议：

- 用白色硬板快速划过镜头，使边缘在 <10 ms 内跨越多个像素；
- 或用闪光/激光脉冲产生瞬时亮度边缘；
- 在不同雷达帧相位重复多次，覆盖整个 0–100 ms 窗口。

### 8.3 分析方法

1. 用真实 `stamp + offset_time` 把雷达点分到 2–5 ms 桶；
2. 对每个桶投影到同一图像，计算点到运动边缘的距离或边缘梯度响应；
3. 找到响应峰值对应的 offset，即为图像曝光在雷达扫描窗内的等效切片；
4. 按 PPS 秒边界和相机触发序号分组，判断该切片是固定相位还是随时间漂移；
5. 用静态背景点和 3–8 m 点作对照，排除外参与深度误差。

---

## 9. 复现用文件与中间数据

仓库内代码/配置：

- `tools/hik_camera_cpp/src/hik_camera_publisher.cpp`
- `tools/livox_mid360/msg_MID360_launch.py`
- `tools/livox_mid360/patches/host_timestamp.patch`
- `third_party/livox_ros_driver2/src/comm/pub_handler.cpp`
- `third_party/livox_ros_driver2/src/lddc.cpp`

本次生成的临时数据和脚本（不在仓库内）：

- `/tmp/sync_lidar.npz`：逐帧 xyz + offset_time + stamps；
- `/tmp/sync_imgs/`：从 bag 导出的图像；
- `/tmp/sync_project.py`：单帧投影可视化；
- `/tmp/sync_brown.py`：棕色命中率与 delta 扫描；
- `/tmp/intra_frame_phase.py`：帧内 offset 分桶；
- `/tmp/sync_delta_curve.png`：delta-命中率曲线；
- `/tmp/sync_proj_*.jpg`：投影叠加图。

---

## 10. time_sync_1（原始设备时间戳）复测对比

- 数据包：`/home/ywj/slam_data/livo_bag/time_sync_1`（`time_sync_1_0.mcap`，ros2/mcap）
- 录制设置：**`LIVOX_HOST_TS=0`**，即不再用宿主 `now()` 覆盖，保留雷达 GPS 设备时间戳
- 目的：用真实设备采样时间重做 §4（delta 扫描）与 §5（帧内相位），检验 §0 结论

### 10.1 基本信息

| 项目 | time_sync（旧，HOST_TS=1） | time_sync_1（新，原始时间戳） |
|---|---|---|
| 时长 | 10.49 s | 20.23 s |
| 图像 | 98 帧 | 193 帧 |
| 雷达 | 105 帧 | 202 帧 |
| IMU | 2107 | 435 |
| 雷达 stamp 纪元 | 2026（宿主） | **2020-05-23 00:13:24（模拟 GPRMC）** |
| 雷达发布帧间隔（非物理扫描周期） | 中位 99.89 ms，std ≈ **4.16 ms** | 中位 **99.84 ms**，std ≈ **0.226 ms**；均值 99.998 ms |
| 每桶 offset_time 覆盖 | ≤92.6 ms | **约 0–99.8 ms（约 100 ms 发布桶）** |
| 图像帧间间隔 | 100 ms | 中位 100.0 ms（192 个间隔中 191 个≈100 ms，仅 1 个 >150 ms 缺口） |

### 10.2 已证实：原始时间戳确实生效

- 雷达 `header.stamp` 为 **1796… → 1590…**：从宿主 2026 纪元变为 GPS 2020 纪元，正是模拟 GPRMC 提供的伪日期，符合 §2.2 描述；若仍启用 `LIVOX_HOST_TS=1`，stamp 必然是 2026 宿主纪元，故可判定该开关已关闭。
- 雷达**发布间隔** std 由 **4.16 ms → 0.226 ms**，每桶 `offset_time` 由 ≤92.6 ms 恢复到约 **0–99.8 ms**：说明 `base_time + offset_time` 现在是严格的设备采样时间轴，不再是"收包时刻 + 假定点间隔"。这里的“帧”仍是 ROS 驱动的发布时间桶，不是物理扫描帧（见 §10.6.1）。
- 发布桶首点稳定落在 GPS 整 100 ms 后的 0.01–0.49 ms，**这是驱动按 100 ms 条件分帧的结果**，不是“物理扫描帧首被 PPS 对齐”的证据（详见 §10.6.1）。

### 10.3 时间轴换算（host ↔ GPS）

同一 bag 内，雷达文件记录时间（host）与 GPS stamp 的差近似为常数：

```text
OFF = median(record_time − gps_stamp) ≈ 206187746.865 s   （≈ 6.5 年，两套时钟纪元不同）
该差值逐帧抖动 std ≈ 46.4 ms（网络收包 + 调度，非等时）
```

相机侧：图像 `record_time − header.stamp` 中位 **69.7 ms**（p10 36 ms，p90 138 ms），即相机 stamp 相对其入库时刻普遍滞后数十毫秒，映射到 host 的固定偏移与传输延迟混在一起，与 §2.1 的 `makeStamp()` 固定偏移一致。

### 10.4 delta 扫描（棕色/运动掩码）在本包不具判别力

- 本包场景与旧包不同：运动目标是**近距大纸箱**贴在镜头右前方晃动，单帧内占据画面近半（棕色像素数在 6.2 万–42.7 万间剧烈变化），近距（0.2–1.2 m）雷达点稀疏（中位约 200 点/帧）。
- 棕色命中率与运动掩码命中率随 delta 的曲线都**接近平坦**（棕色 ≈0.58、运动掩码 ≈0.46，±120 ms 内仅 ±0.03 起伏），没有旧包那种 −50 ms 的清晰峰。
- 原因：目标太大太近，任意时间偏移下近距点都落在箱体范围内，空间判别力不足；因此旧包 §4 的 −50 ms 峰在本包**无法复现**，不能据此比较。

### 10.5 改用运动时间序列互相关定对齐

运动目标使"图像棕色像素数"与"近距右侧雷达点数"随时间同步起伏，用两序列互相关求两条时间轴最佳对齐：

```text
把 lidar 时间 lf = gps_stamp + OFF(+shift) 插值到图像 stamp 上，与图像棕色像素数求相关
峰值 shift ≈ −10 ms（相对 §10.3 的收包时刻锚定），corr ≈ 0.54
峰形很宽：−25…0 ms 平台都≈0.54，±50 ms 才降到 0.52
```

- 含义：以"收包时刻 + 真实帧内偏移"作为雷达时间基准，已能与图像时间序列对齐到 **±20–30 ms**；受限于峰宽，本场景**无法把两条时间轴对齐到 10 ms 以内**。

### 10.6 相对 GPS 100 ms 发布桶的相位（不是物理扫描帧内相位）

以收包时刻锚定的雷达**发布桶首点**为基准：

```text
phase = t_img − lidar_frame_start(OFF 锚定)
中位 44.2 ms，范围 43.3–45.3 ms（20 s 内稳定，因雷达周期极稳、两者约 10 Hz 同频）
```

- 即图像（相机 stamp）稳定落在雷达帧首后约 **44 ms**，接近帧中点（50 ms）。
- **但**该值叠加了两个未知常数：相机 stamp 的固定映射误差、雷达网络收包延迟（`OFF` 里含中位网络延迟）。互相关残差 −10 ms 与 46 ms 抖动说明其绝对精度约为 **±20–30 ms**，不能当作 10 ms 级的"曝光中点相对帧首"。
- 与旧包 §5 的 18.1 ms（宿主收包时间轴）不同，差异主要来自锚点不同（旧：每包宿主收包时刻；新：GPS+中位收包延迟），**两值不可直接相减当作物理量**。

### 10.6.1 关键修正：这里的“雷达帧”是驱动的 GPS 100 ms 时间桶，不是物理扫描帧

上一版曾用“相位不漂移”推断“雷达帧已被同步板锁相”。进一步核对代码和帧首小数后，**该推断不成立，现撤回**。

本包 202 个 `header.stamp` 相对 GPS 整 100 ms 网格的余数：

```text
(stamp mod 100 ms)：最小 0.010 ms，中位 0.235 ms，最大 0.489 ms，std 0.142 ms
202/202 帧都落在 0–1 ms 桶内
帧间隔分布：99.8 ms ×135，100.3 ms ×65，100.4 ms ×1；均值 99.998 ms
```

这不是“物理扫描帧恰好对齐 GPS 整百毫秒”的证据，而是驱动分帧规则的直接结果：

- `pub_handler.cpp` L178-188：`is_timestamp_sync_=true` 时，只有 `recent_time_ms % publish_interval_ms_ == 0` 且桶内跨度达到 `publish_interval - 1 ms` 才发布；
- `pub_handler.cpp` L73-76 + `comm.h` L65-67：`publish_freq=10` → `publish_interval_=100 ms`，容差 1 ms；
- `pub_handler.cpp` L298-315、L405：`base_time` / `recent_time` 分别是已缓存点云首/末点时间，而每点时间 = UDP 包时间 + `i × point_interval`；
- `lddc.cpp` L363-373、L395：`header.stamp = timebase = pkg.base_time`，`offset_time = point_time - base_time`。

因此准确表述是：

> **驱动把设备时间落入约 100 ms 的 GPS 时间桶，`header.stamp` 是桶内第一个保留点的时间，不一定是传感器物理扫描窗的起点。** GPS/PPS 让这些点拥有准确的设备时间，也让发布桶对齐整 100 ms；它没有证明 Mid-360 的扫描机构在每 100 ms 边界被硬件复位。

同时修正漂移估算：不能用雷达间隔**中位数** 99.84 ms 代表周期，因为 99.8/100.3 ms 交替，**均值为 99.998 ms**。

```text
雷达平均周期 99.9982 ms；相机有效间隔平均 99.9910 ms
差 0.0072 ms/帧 × 192 帧 ≈ 1.38 ms
实测相位展开漂移 −1.69 ms（斜率 −0.0090 ms/帧，残差 std 0.142 ms）
```

实测漂移与两个平均周期之差同量级。因此这 1.7 ms **既不能证明硬件锁相，也不能证明自由运行**；它只是说明在 20 s 内两者平均频率很接近，且雷达发布桶本来就由 GPS 100 ms 网格重置。

**对“是不是雷达没有同步”的准确回答：**

- 已证实：雷达**时钟**被 GPS/PPS 校准，点时间戳可信；ROS 发布桶与 GPS 100 ms 网格对齐。
- 未证实：同步板是否另有一根逐帧触发/复位线到 Mid-360；Mid-360 的物理扫描窗是否与相机触发沿锁定。
- 所以不能因为“相机由同步板触发”就排除雷达物理帧未锁定；也不能仅凭上面的相位稳定就断言雷达已锁相。这个问题目前**没有被数据回答**。

44 ms 仍只是“相机 stamp 相对 **GPS 100 ms 发布桶首点**”的相位，叠加了：相机时间戳映射常数、雷达网络延迟、以及“桶首点 vs 物理扫描起点”的未知偏差，不能解释为曝光相对真实扫描窗的位置。

### 10.7 复测结论（对 §0 的修正）

1. **雷达点时间已可信**：原始设备时间戳生效，驱动发布间隔 std 0.23 ms、每桶 offset 覆盖约 100 ms，设备时间轴干净（对比旧包 4.16 ms）。此前 §0 第 3/4 条"stamp 被宿主时间覆盖"的问题在本包已消除。
2. **雷达物理帧是否同步仍未判定**：发布帧首对齐 GPS 100 ms 是驱动分帧规则造成的，不能当作"物理扫描帧被同步板锁相"的证据；也不能反过来认定雷达没有逐帧同步。需要原始 UDP 的 `udp_cnt` / 设备帧边界或触发板接线、波形才能判定。
3. **44 ms 的含义收窄**：它只是"相机 stamp 相对 **GPS 100 ms 发布桶首点**"的相位；不是相对物理扫描窗，也不是曝光中点。除相机时间戳映射和网络延迟外，还多了"桶首点 vs 物理扫描起点"的未知项，因此不能给出毫秒级物理帧内 offset。
4. **相机触发可信 ≠ 时间戳可信**：相机由同步板 10 Hz 硬件触发有直接记录（§11 引触发板排查文档）；但 `nDevTimeStamp` 的事件语义未获官方明确，不能把它直接当作触发沿/曝光中点，`dev_ts + host 固定偏移` 也与 GPS 无公共参考。
5. **下一步不是继续靠图像命中率拟合**：应先查清原始 UDP 帧边界和相机时间戳事件语义，再用共同时基（PPS + 触发沿波形 / 相机 ExposureStart 事件）测量。外部资料核查见 §11。

### 10.8 复测用文件

- `/tmp/ts1_lidar.npz`：逐帧 xyz + offset_time + gps_stamp + record_time + timebase；
- `/tmp/ts1_imgs.npz`：图像 stamp / record_time / 文件名；
- `/tmp/ts1_imgs/`：导出的 193 帧图像；
- `/tmp/extract2.py`：mcap 抽取；`/tmp/ts1_brown.py`：棕色 delta 扫描；
- `/tmp/ts1_measure.py`：运动掩码 delta 扫描；`/tmp/ts1_series.py`：运动序列互相关；
- `/tmp/ts1_proj_*.jpg`：投影叠加图。

---

## 11. 外部资料核查：哪些“无法推断”能被官方/他人记录确定

核查日期：2026-12-04。等级：**P0 官方**（Livox/Hikrobot 协议、手册、本机 SDK）＞ **P2 专业社区/实测** ＞ P3 一般资料。互相转载不算独立来源。

### 11.1 已能确定（有官方或本机直接证据）

| 原未证实项 | 外部结论 | 证据与等级 |
|---|---|---|
| Mid-360 是否支持逐帧外部触发/复位扫描 | **未找到任何官方“外部触发帧同步”能力**。官方列出的数据同步只有 **IEEE 1588-2008 (PTP v2) 与 GPS**；GPS 段只描述 PPS+GPRMC 校准点云时间。Mid 系列 Sync+ 引脚是“秒脉冲”输入。**不能据此断言绝对没有私有帧触发命令，但公开协议/手册未提供。** | [Mid-360 QSG](https://dl.djicdn.com/downloads/Livox/Mid-360/QSG/Livox_Mid-360_Quick_Start_Guide_multi.pdf)（P0）；[Livox 时间同步说明](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/common/time_sync.html)（P0）；[Mid 系列用户手册](https://www.livoxtech.com/3296f540ecf5458a8829e01cf429798e/downloads/20190827/Livox%20Mid%20Series%20User%20Manual%20v1.2%2020190827.pdf)（P0） |
| PPS 是否让扫描帧对齐整 100 ms | **官方只说设置/持续累加“点云时间”，没有说复位扫描机构或定义帧边界。** 因而 GPS 整秒对齐 ≠ 物理扫描帧首对齐。 | 同上时间同步说明：“set the point cloud time as the GPS time, and keep this time base for continuous accumulation”（P0） |
| 旧版通用设备的独立 PPS“清零”模式 | 旧 Mid/Horizon/Avia 文档另描述过一种 **PPS 同步模式**：PPS 上升沿把点云时间戳清零，之后时间表示“距上一个 PPS 上升沿的间隔”。**这是独立的 PPS 同步机制，不能拿来证明当前 Mid-360 的 GPS（PPS+GPRMC）模式会复位扫描周期。** | [Livox Mid 系列手册](https://www.livoxtech.com/3296f540ecf5458a8829e01cf429798e/downloads/20190827/Livox%20Mid%20Series%20User%20Manual%20v1.2%2020190827.pdf)（P0/P1，旧产品）；[Avia 文档镜像](https://robotopian.com/community/wiki/livox-2/livox-avia-lidar)（P2 转载） |
| Mid-360 的“帧”与 `frame_cnt` | 协议：`frame_cnt` 每帧点云（10 Hz/15 Hz 等）加 1，但**“对于非重复扫描，此字段无效”**；同一协议又注明重复扫描/低帧率重复扫描“Not Support Now”，即 Mid-360 当前公开工作模式就是非重复扫描。所以不能用 `frame_cnt` 证明存在固定物理扫描周期或帧复位。 | [Mid-360 通信协议](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)（P0） |
| 每包 timestamp/点间隔语义 | 每包 timestamp 是**该包第一个点**的时间；包内 N 点等间隔，总间隔为 `time_interval`。这与驱动 `pkt.time_stamp + i*point_interval` 一致。 | 同上通信协议 Timestamp 节（P0） |
| 相机是否卷帘 | **MV-CB013-A0UC-S 为 CMOS 全局快门**，1280×1024、4.8 µm；因此没有卷帘行级曝光倾斜。 | [FST 产品参数页](https://fst.com.tr/urunler/endustriyel-kameralar/board-level-camera/mv-cb013-a0uc-s/)（P2，转述厂商规格）；与海康 [MV-CB013-A0UM-S 官方页](https://www.hikrobotics.com/cn/machinevision/productdetail/?id=9706) 的型号系列一致，但官方页未直接列快门，故仍建议以本机 XML `SensorShutterMode` 为最终准 |
| 相机是否真的由同步板 10 Hz 触发 | **是，且本仓库已有直接波形/计数器记录**：LineStatusAll 185 s 测到 3700 个边沿、严格 50.000 ms 方波（10 Hz、50% 占空比）、零缺失；`dev_ts` 间隔 99.990929 ms、std **19 ns**。这排除了“相机触发不稳定/丢脉冲”。 | 本仓库 [TRIGGER_BOARD_INVESTIGATION_2026-12-02.md](file:///home/ywj/git/Super-LIVO/docs/TRIGGER_BOARD_INVESTIGATION_2026-12-02.md) L36-40、L60、L73（实测） |

### 11.2 仍不能由外部资料唯一确定

| 问题 | 查到的说法 | 为什么仍不能定论 |
|---|---|---|
| 海康 `nDevTimeStamp` 对应哪个物理事件 | 本机 MVS V4.9.0 `CameraParams.h` L444-445 只写“时间戳高/低 32 位”；[SDK 文档](file:///opt/MVS/doc/Machine%20Vision%20Camera%20SDK%20Developer%20Guide%20Linux%20(Python)%20V4.9.0/html/class_camera_params__header_1_1_m_v___f_r_a_m_e___o_u_t___i_n_f_o___e_x.html) 同样没有事件定义。社区有时序图称其为“**时间戳打包到 leader 包时刻**”，并非曝光开始；另一篇 PTP 实测称海康用“**数据产生的时间点**”，与别家“触发时间点”相差约一个曝光时间。 | 两种二手说法不完全一致，且都不是针对 MV-CB013-A0UC-S + 当前固件的官方承诺。**不能把它直接当触发沿或曝光中点。** 可确定性的验证：开启 `ExposureStart`/`ExposureEnd` 事件，比较事件 `nTimestamp`、帧 `nDevTimeStamp`、Line2 边沿。来源：[CSDN 时序整理](https://blog.csdn.net/lovely_yoshino/article/details/139663302)（P2/P3，非官方）；[京航 PTP 文档](https://www.jinghangtech.com/media/ug/UG003_PTP%E6%97%B6%E9%97%B4%E5%90%8C%E6%AD%A5.pdf)（P2 第三方实测） |
| 同步板是否同时逐帧触发/复位 Mid-360 | 仓库 `pub_handler.cpp` 顶部注释写有“同步板已保证雷达与相机事件级同时触发”的**设计意图**；但本次未找到对应固件、接线图、触发波形或 Mid-360 官方帧触发接口。 | 注释是开发者陈述，不是独立验证；公开资料也不支持 Mid-360 有这种帧同步输入。**“雷达物理帧被同步板锁定”仍属未证实。** |
| PPS 与相机 10 Hz 网格的硬件相位 | 已知二者可能来自同一块板，但没有 PPS 与 Line2 同屏波形，也没有板内分频/相位设计资料。 | 无法由 GPRMC 时间或图像内容反推硬件相位。 |
| 他人是否测到可直接套用的 Mid-360—相机帧相位 | 找到的雷达—相机时间同步案例多报告“时间戳差值 <1 ms”或 PTP 对齐，不是“曝光相对物理扫描窗”的相位测量。 | 指标不同，不能借用其数值。 |

### 11.3 三层问题模型：不要再把“帧”混为一谈

| 层次 | 当前状态 | 判据 |
|---|---|---|
| **A. 时钟同步**：雷达是否使用 GPS 时间？ | **已证实** | stamp 为 2020 GPS 纪元，`time_type=2` 与原始时间戳行为一致，点时间连续 |
| **B. 设备数据组织**：Mid-360 是否存在稳定的约 100 ms UDP 包组边界？ | **待原始 UDP 验证** | `udp_cnt` 清零、包 timestamp 连续性、边界相对 GPS 网格的相位与抖动 |
| **C. 物理采样同步**：相机实际曝光窗口与雷达逐点采样时间是什么关系？ | **未证实** | 相机曝光事件语义 + 公共硬件时基/触发波形；不能由 ROS 发布帧或 `frame_cnt` 代替 |

即使 B 测出稳定的 100 ms UDP 边界，也只能称“**协议数据包帧边界**”或“设备数据组织周期”，**不能命名为物理扫描帧首/扫描复位点**。C 仍需独立证据。

### 11.4 实验一（优先）：相机事件自证，但必须区分设备事件时间与主机回调时间

同一会话开启 `ExposureStart`、`ExposureEnd`、`FrameStart`、`FrameEnd`（以当前固件实际支持的事件为准）。每条事件至少记录：

```text
event_type
event_timestamp_raw      # 相机设备生成的事件时间，保留原始 tick
event_frame_id           # 若固件提供；不可用则明确记 NA，不得伪造
nDevTimeStamp            # 对应图像帧的设备时间戳（原始 high/low 拼接值）
host_callback_monotonic_ns
host_callback_system_ns  # 仅记录回调到达，不参与曝光时刻判定
frame_num                # 图像帧号，用于和事件尽力关联
exposure_time_us         # 本帧/当前配置曝光时长
```

关键要求：

1. **`host_callback_*` 不是事件发生时间**。C++ 回调里的 `steady_clock::now()` 已包含 USB 传输、线程调度和回调排队，只能用于诊断延迟。
2. 先验证事件 timestamp 的 tick 单位（是否同为 100 MHz），再换算；不要未经验证直接乘 10 ns。
3. 优先用 FrameID/BlockID 把事件与同一图像帧关联。但本机 MVS `CameraParams.h` L1099-1100 明确注释 `nBlockIdHigh/Low` **“暂无固件支持”**，因此很可能只能用“同帧号（若事件带）+ 最近设备时间 + 帧顺序”关联；关联规则要原样记录，不能把最近时间匹配说成确定同帧。
4. 若关联成立，直接计算：
   - `nDevTimeStamp − ExposureStart`
   - `nDevTimeStamp − ExposureEnd`
   - `ExposureEnd − ExposureStart`（应接近配置 9900 µs）
   - `ExposureStart/End − FrameStart/End`（若事件可用）
5. 全局快门只排除行间曝光倾斜，**不证明 `nDevTimeStamp` 等于曝光开始**。曝光中点可在确认事件语义后按 `ExposureStart + ExposureTime/2` 计算。

### 11.5 实验二：原始 UDP 的目标是“数据组织周期”，不是物理扫描复位

绕过 ROS 驱动与 `pub_handler`，直接绑定原始点云 UDP 端口，逐包记录：

```text
host_recv_monotonic_ns / host_recv_system_ns
udp_cnt, frame_cnt, data_type, time_type
packet_timestamp_raw, time_interval, dot_num
```

分析：

1. 找 `udp_cnt` 从非零回到 0（或异常跳变）的包，定义为一次**协议包组边界**；
2. 统计边界间隔，以及边界首包 timestamp 相对 **GPS 整秒 / 整 100 ms 网格**的相位、漂移和抖动；
3. 检查相邻包 timestamp 是否连续、包内 `time_interval` 是否与点数匹配、是否有丢包/乱序/重复；
4. 与 ROS 发布桶首点对比，确认驱动的 100 ms 条件分帧在原始包序列上具体切在哪里。

**能证明**：设备协议的数据分组边界及其 GPS 相位、稳定性。
**不能单独证明**：物理扫描机构在该时刻复位，或该边界就是扫描窗起点。原因是官方虽称 “point cloud frame”，同时明确非重复扫描的 `frame_cnt` 无效；数据组织边界与物理扫描过程不能直接等同。

### 11.6 两项实验的交叉判据

| 相机曝光事件 | 原始 UDP `udp_cnt` 边界 | 可支持的结论 |
|---|---|---|
| 与 UDP 边界稳定同相 | 稳定 | 支持设备数据组织周期与相机触发存在固定相位关系；仍不等于证明扫描起点差 |
| 稳定 | 相对 GPS 稳定 | 两者都有稳定时间基准；是否存在共同硬件触发仍需接线/波形 |
| 稳定 | 相对 GPS 相位漂移 | 不支持两者存在固定数据帧相位关系 |
| 稳定，且与 UDP 边界相对相位固定但非零 | 稳定 | 可测出稳定的设备事件相位差；不能直接命名为“扫描起点差” |

`dev_ts` 间隔 std 19 ns 可作为**相机设备计数器稳定性**的证据，但不能直接当作曝光时刻精度或触发沿精度；事件语义仍需实验一确定。

### 11.7 执行顺序与最终判据

1. **先做相机事件自证**：成本最低，直接解决 `nDevTimeStamp` 语义这一最大未知；
2. **再抓原始 UDP**：确定设备侧包组周期及 GPS 相位，绕开 ROS 100 ms 发布逻辑；
3. **最后做同一时基下的硬件波形**：若前两项仍不能确定绝对相位，用逻辑分析仪同时抓 PPS、Line2、ExposureActive（必要时再抓 Mid-360 Sync/GPS 输入）；
4. 完成前两项前，不再反复做纸板运动拟合——它无法把上述三个层次的常数分开。

---

## 12. 补充验证：第三方脚本、Retail_Street 与换线复测（2026-12-05—2026-12-07）

### 12.1 第三方“多传感器时间戳对齐度量”的适用边界

资料：

- Gitee 维基《硬件同步系列之外接雷达和双相机》，“同步验证”小节：
  `https://gitee.com/gwmunan/ros2/wikis/pages?sort_id=16834495&doc_id=4855084`
- 维基仓库核查提交：`132fc1995b0fb7313efd5254b216681cf07a10bb`。
- 配套驱动：`https://github.com/xuankuzcr/LIV_handhold`，核查提交 `4567a0543a2d8e7f098e69b2f3e3d7aa41933c90`。

该脚本比较：

1. `msg.header.stamp`；
2. bag 记录时间；
3. 最近邻匹配差值、60 ms 匹配窗口、50 ms 帧间跳变和异常帧。

它适合发现时间戳偏移、重复/缺失帧、记录链路抖动和整帧错配，但**不读取图像内容、点云、逐点时间、曝光事件或硬件波形**，所以不是物理曝光—扫描同步测量。

更重要的是，配套驱动存在显式时间戳注入：

- 雷达发布时把 `pkg.base_time` 写入共享内存 `pointt->low`：
  [lddc.cpp L300-L314](https://github.com/xuankuzcr/LIV_handhold/blob/4567a0543a2d8e7f098e69b2f3e3d7aa41933c90/livox_ros_driver2/src/lddc.cpp#L300-L314)
- 相机取帧后直接读取该值作为 `rcv_time`，再写入图像 `header.stamp`：
  [grab_trigger.cpp L223-L234](https://github.com/xuankuzcr/LIV_handhold/blob/4567a0543a2d8e7f098e69b2f3e3d7aa41933c90/mvs_ros_driver/src/grab_trigger.cpp#L223-L234)、
  [grab_trigger.cpp L266-L268](https://github.com/xuankuzcr/LIV_handhold/blob/4567a0543a2d8e7f098e69b2f3e3d7aa41933c90/mvs_ros_driver/src/grab_trigger.cpp#L266-L268)

因此教程示例中的相机—雷达 stamp 差值恒为 0，主要证明“雷达时间戳共享给相机”的软件机制生效，**不能证明实际曝光时刻与雷达采样时刻相同**。我们的相机节点使用设备计数加启动阶段固定宿主偏移，不应为了追求 0 ms 而照搬上述赋值。

最近邻匹配还存在 10 Hz 整周期模糊：真实偏差若约为 `+108 ms`，可能被配到下一雷达帧，只留下约 `+8 ms`。使用此类脚本时必须同时保留帧序号、原始未折叠差值、前后候选帧和整周期展开结果，不能只报告滤波后的均值/标准差。

### 12.2 两个 bag 的整数时间戳审计

本次直接从原始 CDR 的 `sec` / `nanosec` 整数字段提取 header，避免此前先转浮点秒造成的亚微秒精度损失；MCAP 使用 reader 提供的 `log_time`，SQLite 包使用 `messages.timestamp`。审计只读原始数据，没有修改 bag。

#### `time_sync_1`

路径：`/home/ywj/slam_data/livo_bag/time_sync_1/time_sync_1_0.mcap`。

| 项目 | 结果 |
|---|---|
| 消息数 | 雷达 202、图像 193、IMU 435 |
| 雷达 header 间隔 | 均值 99.998 ms，std 0.226 ms，中位 99.840 ms，无 >150 ms 缺口 |
| 图像 header 间隔 | 中位 99.991 ms，出现 1 次 199.982 ms 缺口（约少 1 帧） |
| 雷达 log 间隔 | std 41.673 ms，最大 426.801 ms，5 次 >150 ms 缺口 |
| 图像 log 间隔 | std 53.205 ms，最大 622.166 ms，15 次 >150 ms 缺口 |
| 相机 `log-header` | 中位 69.707 ms，P95 184.277 ms，最大 564.802 ms |
| 图像—雷达最近邻 log 差 | 均值 −0.125 ms，std 27.987 ms；32 次 >50 ms 的差值序列跳变，可能含相邻帧错配，不能直接等同于 32 次同步故障 |

用雷达 `median(log-header)` 得到经验常数 `C = 206187746.864991 s`，把雷达 GPS header 平移到宿主纪元后，图像相对最近雷达帧的 header 差为：

```text
mean +44.253 ms, median +44.218 ms, std 0.519 ms,
range +43.299 ~ +45.288 ms, 193/193 位于 ±60 ms 内
```

`C` 只是由本包记录时刻反推的经验映射，**不是独立校准的 host−GPS 时钟偏移**；`+44 ms` 仍是相机戳相对驱动 GPS 100 ms 发布桶的位置，不能命名为曝光相对物理扫描起点的延迟。

#### `Retail_Street`

路径：`/home/ywj/slam_data/livo_bag/Retail_Street`。SQLite 中实际 topic 类型为 `livox_ros_driver/msg/CustomMsg`，与 metadata 中声明的 `livox_ros_driver2/msg/CustomMsg` 不一致；本次直接按已知 CDR 布局读取，不修改原包或 metadata。

| 项目 | 结果 |
|---|---|
| 消息数 | 雷达 1355、图像 1355、IMU 27447 |
| 图像—雷达同序号 header | **1355/1355 逐纳秒完全相同** |
| 两者 header 间隔 | 均为均值 100.000 ms、std 0.289 ms，无回退、重复或 >150 ms 缺口 |
| 图像—雷达同序号 log 差 | 均值 +3.470 ms，std 3.754 ms，范围 −7.034～+13.127 ms |
| 最近邻 log 差 | 与同序号结果相同，无 >50 ms 跳变 |
| IMU header 间隔 | 均值 4.937 ms、std 0.433 ms，无 >7.5 ms 缺口；但 log 时间呈成簇到达，不能用 log 间隔评估 IMU 采样周期 |

结论：该包的 header 层没有漂移，记录链路也比 `time_sync_1` 稳定；但逐纳秒相同的图像/雷达 header 与“软件统一赋值/吸附”特征一致，**不能作为物理同步证据**。

另发现雷达 `timebase` 在零基索引 **435→436** 发生异常：

```text
index 435: header - timebase = 160 s
index 436: header - timebase = 200 s
timebase 回退约 39.89971 s，而 header 继续保持连续
```

因此本包运动分析使用连续的 image/lidar header 与 IMU header，不使用异常 `timebase`。若下游算法直接依赖 `timebase`，需要单独检查该回退的影响。

### 12.3 Retail_Street 光流—IMU 复核：约 108 ms 有效补偿

方法：对相邻图像做 KLT 光流，使用鲁棒中位位移；将图像对区间内的 IMU 陀螺做梯形积分并投影到相机轴，扫描图像时间补偿量 `Δ`，使积分角速度/转角与光流最相关。

复算结果：

- 全序列网格最优：`Δ ≈ 108 ms`，平均相关系数 **0.985272**；
- 抛物线插值峰值：**108.167 ms**；
- 两轴相关系数：约 **0.976 / 0.994**；
- 拟合尺度：约 **1.049 / 1.042**；
- 四个运动分段（120–400、400–700、700–1000、1000–1250）：最优均约 **110 ms**；
- 300 次 70% 帧重采样：峰值中位 **108 ms**，范围 **108–109 ms**；
- 100 次、50 帧一块的 block bootstrap：峰值仍为 **108–109 ms**。

因此，在该包连续 header/IMU 时基下，图像运动内容约需 **+0.108 s** 的有效时间补偿。仓库原有 `img_time_offset: 0.1` 与该最优值相差约 8 ms，且 `+100 ms` 时相关系数仍为 0.98108。

这个数值是**算法处理/时间戳语义层面的有效偏移**，不是经标定的曝光延迟，也不是雷达物理扫描相位。上述 bootstrap 只评估所复用样本和模型的部分统计稳定性，不包含外参误差、滚动快门、平移运动、IMU 时基和图像时间戳语义等系统误差。

将图像 header 人为平移 `+108 ms` 后再做最近邻雷达匹配，差值会折叠为约 **+8.07 ms**（首帧可能为 108 ms 并被 60 ms 窗口剔除）。这直接证明“最近邻差值接近 0/8 ms”不能排除约一个雷达周期的真实偏移。

### 12.4 2026-12-07 更换相机 USB 线后的复测

开发板：`ztl@192.168.144.100`（有线优先），ROS 域 `93`。

已恢复/确认：

- 有线网络可达，ICMP RTT 约 0.5–0.8 ms；无线也可达；
- Mid-360 雷达驱动与 IMU 持续运行，IMU `ros2 topic hz` 约 173 Hz；
- 相机为 `MV-CB013-A0UC-S`，USB 枚举速率 **5000 Mbps**；
- 未主动重启雷达驱动；算法进程在本次排查期间由系统服务重启过（PID 5069→5105），本文不把它当作受控对照实验。

相机故障现象：

```text
MV_CC_GetImageBuffer / MV_CC_GetOneFrameTimeout: 0x80000007（取帧超时）
kernel: usb 6-1: reset SuperSpeed Gen 1 USB device ...
kernel: usb usb6-port1: Cannot enable. Maybe the USB cable is bad?
```

进行过的隔离：

1. 重启相机节点；
2. 清理重复实例，确保最后为单进程打开设备；
3. 改为内部连续触发 `trigger:=false`，排除外部触发缺失；
4. 通过 `/sys/bus/usb/devices/6-1/authorized` 重新授权 USB 端口；
5. 删除并重建共享内存，直接读取 `latest_frame_seq`，不依赖默认关闭的 DDS 大图话题。

期间曾偶尔出帧：内部触发测试共享内存序号到 4，硬触发测试一度到 28；但随后分别连续 10 s、20 s 无新增帧。因此最终状态应记为：

> **USB 可枚举、相机可打开、偶发出帧，但持续取帧超时并伴随 USB reset，不能稳定采集。**

排查初期曾因进程 comm 被截断而按完整进程名清理失败，出现多个实例并存；后续已使用 `pgrep -x hik_camera_publ` 精确清理，上述“内部触发仍失败”和“20 s 零新帧”的结论基于单实例及重新授权后的测试。

测试结束后已恢复原运行参数：`trigger:=true`、`max_fps:=0.0`，未保留 `publish_image:=true`。由于没有获得连续稳定的新图像流，**本轮不能评价新线对相机记录延迟、帧率或同步质量的改善**。

下一步应优先物理直连另一个 USB 3.0 口、绕过 Hub、重新插紧两端，或换回已验证稳定的线作对照。相机稳定出图后，再录制至少 60 s 数据，统计设备戳间隔、共享内存帧序号增长、丢帧和宿主到达延迟；若继续做同步归因，还需保留 `LIVOX_HOST_TS=0` 的雷达原始设备时间戳及相机曝光事件/原始 UDP 证据。

### 12.5 本轮证据边界汇总

| 命题 | 状态 |
|---|---|
| Retail_Street 图像/雷达 header 完全相同 | **已证实**（1355/1355，整数 ns） |
| Retail_Street 记录链路约有数 ms 相对抖动 | **已证实**（同序号 log 差 mean +3.47 ms、std 3.75 ms） |
| Retail_Street 光流—IMU 最优有效补偿约 108 ms | **数据支持，但含模型系统误差** |
| 108 ms 等于相机曝光滞后雷达扫描 108 ms | **不成立/未证实** |
| time_sync_1 存在明显记录延迟与卡顿 | **已证实** |
| time_sync_1 的 +44 ms 是曝光—物理扫描相位差 | **不成立/未证实** |
| 第三方脚本的 0 ms 能证明物理同步 | **不成立**，其配套驱动会把雷达 base_time 注入图像 header |
| 新 USB 线已改善相机传输 | **未证实**，当前只能间歇出帧并继续 reset/超时 |
