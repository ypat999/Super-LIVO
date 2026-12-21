# 原版 / port PCD 对比结果

日期：2026-12-11（实验运行于 2026-12-10 至 2026-12-11）

## 结论摘要

1. **FL2 original 与 port_off 有同覆盖时段的配对地图**：二者均覆盖约 53.9 s 图像时间，可直接在原始世界坐标系中观察和计算最近邻差异。
2. **有效 port_aug 已实际运行，但当前地图不能与 original/off 直接比较**：55 s 墙钟只处理约 9.5 s 图像，而 original/off 处理约 53.9 s；覆盖范围不同，点数、均值和最大差异均不能用于评价增广收益。
3. **Super-LIO 前 48.6 s 的 original/port 最终地图逐字节相同**：这只能说明该短段、该配置下默认路径输出一致，不能代表所有数据集或可选能力。
4. 所有最近邻数字均为**无配准、无 SE3/Sim3/尺度对齐的几何差异**，不是 ATE，也不是精度排名。没有真值，不能判断谁更准确。

## FL2 / Retail_Street

### 输入与运行

- Bag：`/home/ywj/slam_data/livo_bag/Retail_Street`
- 基础配置：`config/retail_fl2.yaml`，SHA-256 `04ebcb4e11a315f4cc97556cc4b77e76661efd4e18ee5e33c858831120687400`
- original binary SHA-256：`f1a3a5b74a8ef8f5c754b4da43bf27583e2c1d39644809c534c308896f543fbb`
- port binary SHA-256：`815d110f38af01bc249da07cf550f9655ac7cef58102931fc385b5a5fd61a6aa`
- PCD：world frame，`pcd_save.filter_size_pcd=0.15`，`interval=-1`
- original/off：55 s 回放超时，各 407 条诊断帧，图像时间跨度约 53.900 s。
- 有效 aug：55 s 回放超时，96 条诊断帧，图像时间跨度约 9.500 s；95 帧 `augmented_active>0`，累计 39,190 VIO joint updates、469 LIO joint updates。这里的累计值按诊断行/迭代记录求和，不是唯一状态数。
- original 保存地图后退出码为 139；port_off 和有效 aug 均为 0。不能把这次地图保存说成 original 崩溃已被修复。

### 可手动查看的 PCD

| 文件 | 点数 | 含义 |
|---|---:|---|
| `fl2/original_49541points.pcd` | 49,541 | original，约 53.9 s 覆盖 |
| `fl2/port_off_49496points.pcd` | 49,496 | port，augmented/row 新能力关闭，约 53.9 s 覆盖 |
| `fl2/port_aug_ACTIVE_85662points.pcd` | 85,662 | 已核实激活的 aug，仅约 9.5 s 覆盖；不能与上面两张图直接排名 |
| `fl2/port_off_to_original_distance.pcd` | 49,496 | port_off 每点到 original 的最近邻距离着色 |
| `fl2/original_to_port_off_distance.pcd` | 49,541 | original 每点到 port_off 的最近邻距离着色 |
| `fl2/port_off_overlay_original_red_variant_cyan.pcd` | 99,037 | 原版红、port_off 青的叠加图 |

### original/off 最近邻统计

| 方向 | 平均 | 中位 | P95 | 最大 |
|---|---:|---:|---:|---:|
| port_off → original | 0.006616 m | 0.003233 m | 0.027673 m | 0.325112 m |
| original → port_off | 0.006711 m | 0.003236 m | 0.028050 m | 0.350803 m |

这些数值包含体素采样、输入点选择和回放非确定性造成的最近邻差异，不能全部解释为轨迹误差。完整分布和阈值比例见 `fl2/distance_metrics.json`。

### 已作废的第一次 aug 结果

第一次编排脚本用 `sed` 替换了错误的 `enable: false`，实际修改的是 `rolling_shutter.enable`，而 `rs_trajectory.enable` 仍为 false。该次 407 帧全部未激活，VIO/LIO joint updates 均为 0。

因此旧的 49,538 点 `port_aug` 地图以及“平均 0.010149 m、P95 0.035121 m”的 aug 对比**无效**，已移入 `fl2/invalid_inactive_aug/`，不要用于结论。修正后的脚本逐项写配置，并在运行结束后调用 `check_fl2_activation.py`；请求 aug 但没有 active frame 或 joint update 会直接失败。

### 对新增能力是否有效的判断

- 稳定性/生命周期修复有在线证据：两次 port 运行正常退出，original 在保存地图后仍出现已知 139。
- 增广数学链路确实执行：有效 aug 有实际 VIO/LIO 联合更新，不是仅参数开启。
- **尚无精度或地图质量改善证据**：缺少同覆盖时段配对，也没有真值；后段大 clone 修正的原因仍未定位。
- 性能代价明显：本次 55 s 墙钟内 aug 只推进约 9.5 s 图像，而 off 推进约 53.9 s。不能把该单次计时当成严格 benchmark，但足以阻止“aug 已实用且更好”的结论。

## Super-LIO / home3

### 输入与运行

- Bag：`/home/ywj/slam_data/lio_bag/home/build_map_record_home_3`
- 基础配置：`third_party/Super-LIO/src/super_lio/config/livox_360_drone.yaml`，SHA-256 `a76c114a346927b5316d92c75ad530d8cd68b6f714e78fed9b92f0c9b34f29f4`
- original binary SHA-256：`1f6c4773d23d96e5e4f94ec7ef1dffe62674430de0d0f15c2b5840a942e81f58`
- port binary SHA-256：`b5511d71f14d933cd28f560bdd6dd1b99cbfebd37a314edd3ae9fe0f43fa02a9`
- 50 s 回放超时；original/port 各 487 条 debug 帧，处理时间跨度 48.6 s。
- `save_map=true`，`ds_size=0.25`，`save_interval=50`，动态剔除流程按当前默认配置执行；通过 `/map_save` 合并并保存最终地图。

### 文件一致性

| 文件 | original/port 点数 | original/port SHA-256 |
|---|---:|---|
| `map.pcd` | 7,327,679 / 7,327,679 | `0c03de7e9f195d120c56c72fda59db8b6162ff4a198b61979cc228df4954d931`（两者相同） |
| `map_ori.pcd` | 7,514,789 / 7,514,789 | `4991bf9dcdd322c07ee43e40451755a7182791dde29819de3d7aedaaf50696ab`（两者相同） |

两组文件的 XYZ 数组也逐点完全相同。归档中的 `superlio/original_and_port_identical_0p10m.pcd` 只是为手动查看生成的 0.10 m 可视化副本（42,190 点），不是上述完整地图。完整原始 PCD 仍在：

```text
/tmp/paper_ports/pcd_compare_20261210/superlio_ab_215654/{original,port}/map{,_ori}.pcd
```

该结果不覆盖完整 940.5 s home3 地图，也不代表 batch、multimap、suppression 等本次未启用的可选能力没有差异。

## 复现与分析工具

脚本位于 `third_party/paper_ports/tools/pcd_comparison/`。本机路径可用 `BAG`、`BASE`、`ORIGINAL_FL2_BIN`、`PORT_FL2_BIN`、`ORIGINAL_FL2_ROOT`、`PORT_FL2_ROOT`、`ORIGINAL_SUPERLIO_PREFIX`、`PORT_SUPERLIO_PREFIX` 等环境变量覆盖。

```bash
# FL2：建议先分别跑 original/off，再跑 aug，并保留各自 OUT_ROOT。
OUT_ROOT=/tmp/paper_ports/pcd_compare/fl2_original_off \
  bash third_party/paper_ports/tools/pcd_comparison/run_fl2_pcd_ab.sh original port_off
OUT_ROOT=/tmp/paper_ports/pcd_compare/fl2_aug \
  bash third_party/paper_ports/tools/pcd_comparison/run_fl2_pcd_ab.sh port_aug

# 只对覆盖一致的 original/off 生成双向最近邻指标和热图。
python3 third_party/paper_ports/tools/pcd_comparison/analyze_pcd_pair.py \
  --run-root /tmp/paper_ports/pcd_compare/fl2_original_off \
  --out /tmp/paper_ports/pcd_compare/fl2_off_verified \
  --reference original --variants port_off

# Super-LIO original/port 地图。
OUT_ROOT=/tmp/paper_ports/pcd_compare/superlio \
  bash third_party/paper_ports/tools/pcd_comparison/run_superlio_pcd_ab.sh original port
```

Python 依赖：`numpy`、`scipy`、`open3d`、`matplotlib`。回放还需要 ROS 2 Humble、对应工作空间和数据集。

PCD、PNG、HTML 和运行日志不提交到 Git；它们保留在本目录或 `/tmp/paper_ports/pcd_compare_20261210`。仓库只保存实验脚本、指标和结论文档。
