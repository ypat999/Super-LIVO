# D 方案交接：B/LIO 实验暴露的新需求

日期：2026-12-10
接收方：负责 D 方案（`solution_d_fastlivo2`）的 agent
来源：2026-12-10 的 Retail_Street 在线实验（FL2 LIO + B 固定世界点重投影因子）

## 0. 一句话

本轮实验发现 D 的**启动参数、实验入口和审计字段**不足以支撑"彩色地图生成 + 权重对照 + 换序列验证"，
需要先补齐下列改动；这些改动**不涉及** A/B/C 主算法，也不改变因子坐标、单位、时间戳语义。

**禁止据此宣称精度提升。** 当前无真值 ATE。轨迹终点、残差下降、修正量增大、VALID、PCD 点数
都不是精度证据。

## 1. 本轮已核实的事实（改动依据）

1. 视觉权重存在两层串联降权：
   - B 端 `quality = 点数因子 × 1/(1+平均像素误差)`，快速运动帧 quality 只有 0.11–0.22；
   - 宿主默认 `b_recompute_huber=true`，按 `1/max(1,|r|)` 重算，忽略 B 的 `obs.weight`。
2. 同条件 35 s、0.5×、cpus 0-3 的在线对照（只作机制证据，不作精度排名）：
   - 旧行为（residual quality + host huber）：`dx_pos` 中位约 9 µm，最大速度 1.118 m/s；
   - 去掉残差全局降权（`quality_uses_residual=false`）：中位约 36 µm，最大速度 1.108–1.116 m/s；
   - 再加 `huber_delta=2` + `b_reuse_source_huber:=true`：中位约 134 µm，最大 514 µm。
   - 第二次重复 run 只有 90 个 accepted factor，而首次 176 个 → **同配置两跑覆盖率不可比**。
3. PCD 链路：B 端 `VisualPipeline::submitBodyCloud` → `colored_map_` → 退出时 `saveColoredMap()`。
   需要 `split.enable_body_color=true` 且 `LioFrame.body_cloud` 非空，并且 `pcd.max_points>0`
   才会累积；`pcd.save_interval_frames=0` 表示只在退出时写整图。
4. `compose.launch.py` 的 `common_visual` 当前默认：
   `pcd.max_points: 0`、`pcd.save_interval_frames: 0`、`pcd.save_dir: run_output`。
   因此本轮所有 d_b run 都没有生成 PCD。
5. 参数优先级已确认：`b_factor_exporter` 节点参数顺序为
   `visual_b_params_file, split_cfg, common_export, extra_overrides`，
   即 `--extra-params-file` 在最外层，**可以覆盖** `common_visual`，但这一点此前没有任何文档说明，
   也没有被实验入口校验。

## 2. 需求清单

### P0-1 打通 PCD 生成与后验校验

现状：
- 只在 `--launch-arg enable_body_color:=true` 且 extra params 覆盖 `pcd.*` 时才可能出图；
- 没有运行后校验；出图路径依赖 `pcd.save_dir` 替换；
- 退出时集中写整图，若 SIGINT/grace 处理不当会丢图。

要求：
1. 在 `compose.launch.py` 增加显式 launch 参数并传入 `common_visual`：
   `pcd_max_points`（默认 0）、`pcd_save_interval_frames`（默认 0）、
   `pcd_save_uncolored`（默认 false）；不要只依赖 `extra_params_file` 的隐式覆盖。
2. `fl2_experiment.py` 在 run 结束后自动检查：
   - `super_livo_visual_b_colored.pcd`（或 `colored_XXXXX.pcd`）是否存在、mtime 是否在本 run 内；
   - 解析 PCD 头部 `POINTS`、`FIELDS`（期望 `x y z rgb`）；
   - 结果写入 `manifest.json`（新增 `pcd` 段落），缺失时把 run 标为 `PCD_MISSING`，
     不得把"没有文件"记录为成功。
3. 退出顺序：SIGINT 后必须等待 B 端日志出现"彩色地图已保存"或文件大小稳定，
   再进入 drain 结束；超时则记 `PCD_SAVE_TIMEOUT`。
4. 验收：连续两次同一命令（35 s、0.5×）都产生 PCD，点数一致量级，manifest 可复现。

涉及文件：
- `solution_d_fastlivo2/launch/compose.launch.py`
- `solution_d_fastlivo2/scripts/fl2_experiment.py`

### P0-2 manifest 自动收集 B 诊断产物与覆盖率

现状：
- B 的 `*_residuals.csv`、`factor_information_debug.csv`、factor trace 需要人工找；
- 覆盖率（accepted factor 数 / 残差帧数）没有机器可判定字段，导致 176 vs 90 的重复 run
  只能事后发现。

要求：
1. run 结束后自动定位并记录（存在才记录，缺失要显式写 null）：
   - B 残差 CSV（`*_residuals.csv`）；
   - 宿主 `factor_information_debug.csv`；
   - `export_trace_csv` / factor trace；
   - 每个文件的路径、行数、SHA256。
2. 计算并写入 manifest：`residual_frames`、`accepted_factors`、`coverage_ratio`、
   `residual_px_median`、`huber_median`、`obs_weight_median`、
   `huber_source`（`host_recomputed` / `b_source`）。
3. 提供 `--min-coverage` 之类的有效性门槛（默认关闭），低于门槛标 `LOW_COVERAGE`。
4. 验收：同一命令两次 run 的上述字段均可从 manifest 直接读取，无需打开 CSV。

### P0-3 恢复宿主目标可构建（权重实验前置条件）

现状：
- `fast_livo_split` 无法在当前源码树重编：
  `fast_livo_split_msgs/srv/process_vio_frame.hpp` 不在 colcon 搜索路径；
  手工加 include 后又出现 `local_setup.bash` 缺失和链接失败；
  源码中的 `fl2_lio_node.cpp` 依赖 `parity_vio_client_`、`vio_process_hook` 等并行改动，
  与旧 `rebuild_ws` 安装的 `fast_livo` 库不匹配。

要求：
1. 用独立输出目录恢复 `fast_livo_split` 的 Release 构建，不覆盖其他任务正在使用的 install；
2. 记录 build/install ELF 与源码哈希；
3. 若确认必须由并行任务补齐依赖，写明最小依赖清单和等待条件，不要自行修改 A/B/C 或 Super-LIO。

### P1-1 宿主 Huber 参数化（实验项，默认不变）

现状：
- `factor_adapter.hpp` 中 `current_huber = 1.0 / std::max(1.0, norm)` 硬编码；
- `b_recompute_huber` 默认 true，B 的 `obs.weight` 默认不被使用。

要求：
1. 增加 `b_huber_delta_px`（默认 1.0），仅在 `b_recompute_huber=false`
   或显式实验配置下生效；默认行为与当前完全一致。
2. `b_reuse_source_huber`、`b_huber_delta_px`、`b_recompute_huber` 三个值必须写入 manifest。
3. 该参数只作为实验开关；没有同覆盖率重复实验前，不得改默认值。

### P1-2 质量语义可复算

现状：
- B 端已把 `quality` 与日志里的 `diagnostic_quality` 分离
  （`reproj.quality_uses_residual: false`），但导出 CSV 无法区分两者。

要求：
1. `b_factor_exporter` 的 debug 输出（或每帧日志）同时给出：
   `quality_injected`、`quality_coverage`、`quality_diagnostic`；
2. 记录每个因子使用的 `obs.weight` 来源（B 源权重 / 宿主重算）；
3. 验收：用 CSV 即可复算 `quality` 与权重，不需要回读 B 源码。

### P1-3 换序列支持（Bright_Screen_Wall）

现状：
- `fl2_experiment.py` 的 `DEFAULT_BAG`、Retail 的图像时钟偏移、
  `compose.launch.py` 默认加载的 `visual_b_params.yaml` 都是 Retail 专用；
- 相机内参 yaml、`T_il`/`T_cl`、FL2 参数文件没有按序列校验。

要求：
1. 提供 per-sequence profile（建议 `config/sequences/<name>.yaml` 或命令行参数组）：
   `bag`、`img_time_offset`、`camera_intrinsic_yaml`、`visual_b_params_file`
   （内含该序列 `T_il`/`T_lc`）、`fl2_params_file`；
2. 启动前校验必需项，缺任何一项直接 fail-fast，不允许沿用 Retail 外参；
3. `fl2_experiment.py` 增加 `--sequence` 或 `--profile` 入口，manifest 记录 profile 路径与哈希；
4. 验收：Bright_Screen_Wall 的短窗 run 能启动，manifest 中内参/外参/时间偏移均可追溯。

### P2-1 文档边界修正

- `D_REMEDIATION_FOR_ACCURACY_EVAL_20261208.md` 写"不得修改 A/B/C"，
  但 2026-12-10 已在 `solution_b_tight_coupled/super_livo_visual_b` 内加入失配隔离状态机
  与多视恢复代码（默认关闭）。
- 要求：在该任务书中补充"经用户直接授权的 B 配置/参数级改动"白名单，
  说明当前默认值来源，避免接手方误判为越界或回退。

## 3. 当前 B 侧默认值（D 侧不要擅自回退）

| 参数 | 当前默认 | 说明 |
|---|---|---|
| `reproj.mismatch_pixel_error` | 12.0 | 失配隔离状态机；0 为完全关闭 |
| `reproj.mismatch_streak` | 3 | 连续 3 帧越线才隔离 |
| `reproj.mismatch_variance_scale` | 4.0 | 观察期方差放大 |
| `reproj.mismatch_global_fraction` | 0.6 | 全局保护阈值 |
| `reproj.quality_uses_residual` | false | 默认取消残差全局降质 |
| `reproj.recover_isolated_anchors` | false | 多视恢复默认关闭 |
| `reproj.huber_delta` | 1.0 | 2/3 仅作实验项 |

证据：关闭失配隔离后，同段后段残差中位由约 4–5 px 升至 11–14 px，
accepted factor 从 176 降至 134；3 倍先验膨胀无效（35 s 仅 28 个 factor）。

## 4. 参考运行命令（PCD 生成）

```bash
python3 /home/ywj/git/Super-LIVO/solution_d_fastlivo2/scripts/fl2_experiment.py \
  --mode d_b \
  --bag /home/ywj/slam_data/livo_bag/Retail_Street \
  --start 0 --window 35 --rate 0.5 --cpus 0-3 --domain 229 \
  --out /home/ywj/slam_data/output/b_lio_quality_20261210/pcd_gen \
  --d-workspace /home/ywj/slam_data/output/d_unified_abc_20261208/rebuild_ws \
  --msg-workspace /home/ywj/slam_data/output/d_unified_abc_20261208/rebuild_ws \
  --adapter-workspace /home/ywj/slam_data/output/b_lio_quality_20261210 \
  --extra-params-file /tmp/b_pcd.yaml \
  --launch-arg enable_body_color:=true \
  --factor-debug --timeout 480 --grace 3 --drain-timeout 10
```

`/tmp/b_pcd.yaml` 示例（利用 extra params 最后覆盖 `common_visual`）：

```yaml
/**:
  ros__parameters:
    super_livo_visual:
      pcd.max_points: 20000000
      pcd.save_interval_frames: 0
      pcd.save_uncolored: false
```

期望输出：`<out>/super_livo_visual_b_colored.pcd`（整图）或 `<out>/colored_XXXXX.pcd`（分片），
字段 `x y z rgb`，binary。**点数只能说明出图成功，不能评价精度。**

## 5. 约束（沿用整改任务书）

- 只改 `solution_d_fastlivo2` 的适配、启动、录制、实验脚本；
- 不 commit / 不 stage / 不回滚其他并行任务修改；
- 不复用其他任务的 ROS domain；domain 限制 `<=230`；
- 失败 run 保留并标记原因，不覆盖历史结果；
- 没有真值或独立精度指标时，只能描述机制与覆盖率，不能给出精度排名。

## 6. 建议执行顺序

1. P0-1 PCD 闭环（最快能产出可见结果）
2. P0-2 manifest 自动审计（后续所有对照的前提）
3. P1-3 序列 profile（为 Bright_Screen_Wall 做准备）
4. P0-3 宿主可构建 → P1-1 宿主权重参数化
5. P1-2 质量语义字段
6. P2-1 文档边界修正
