# FL2 PCD 结果

完整说明见上级目录 [PCD_RESULTS.md](../PCD_RESULTS.md)。

- `original_49541points.pcd`：原版，49,541 点，约 53.9 s 图像覆盖。
- `port_off_49496points.pcd`：改版关闭增广，49,496 点，约 53.9 s 图像覆盖。
- `port_aug_ACTIVE_85662points.pcd`：已核实增广激活，85,662 点，但仅约 9.5 s 图像覆盖；**不能与前两张图直接比较覆盖、点数或地图均值**。
- `port_off_to_original_distance.pcd` / `original_to_port_off_distance.pcd`：双向最近邻距离着色。
- `port_off_overlay_original_red_variant_cyan.pcd`：原版红、port_off 青的叠加图。

port_off → original 的平均/P95/最大最近邻距离为 **0.006616 / 0.027673 / 0.325112 m**；反向为 **0.006711 / 0.028050 / 0.350803 m**。未做配准，不是 ATE，也不代表精度提升。

第一次 aug 因回放脚本改错开关而未激活，其地图和统计已作废并移入 `invalid_inactive_aug/`。该目录内容不得作为 augmented 结果引用。

## 全袋未降采样 PCD（2026-12-12）

以下均为节点直接保存的 `all_raw_points.pcd`，未做二次体素降采样或异常点过滤：

| 文件 | 点数 | 实际运行/覆盖 | SHA-256 |
|---|---:|---|---|
| `FULL_original_6605368points.pcd` | 6,605,368 | 1×，播放 rc=0；收到 1,354 张图像，时间跨度 135.30 s；1,023 条 LIO 位姿；node_rc=139（地图已保存） | `64167a228921e7af2fa267583b01b6c8a2fa635a7aca93eae072fc285e742b37` |
| `FULL_port_off_6605447points.pcd` | 6,605,447 | 0.25×，播放 rc=0、node_rc=0；1,022 条诊断帧，图像跨度 134.80 s；1,023 条 LIO 位姿 | `8bb763cf4df45b108ccfc1f8777d00a8ac2dd7ee28d451100b814e2467b6c7f8` |
| `FULL_port_aug_ACTIVE_8731066points.pcd` | 8,731,066 | 0.05×，播放 rc=0、node_rc=0；1,349 条诊断帧，图像跨度 134.90 s，1,330 帧激活；1,350 条 LIO 位姿 | `4b10f5b3f7670a51788a68ee8e8ffb77117718e4a9006f0778192ed24ea43a66` |

Bag 标称时长 135.47 s、1,355 张图像/雷达帧。上述“图像跨度”是实际诊断/日志记录的首尾时间差，不等于每帧都通过保护并完成 VIO；日志中的 guard skip 仍需单独统计。original/off/aug 的完整原始运行目录分别为：

```text
/tmp/paper_ports/pcd_full_20261212/fl2_original_off/original
/tmp/paper_ports/pcd_full_20261212/fl2_off_quarter/port_off
/tmp/paper_ports/pcd_full_20261212/fl2_aug_slow/port_aug
```

同一组 FULL PCD 已复制到 `/home/ywj/slam_data/output/paper_pcd_comparison_20261212/fl2/`，并核对 SHA-256 一致。未做 ICP/SE3/Sim3 对齐，也尚未基于这些全袋点云计算精度或排名。

## 2026-12-12 结论：aug 默认关闭，优先查同步/guard 与有效帧率

用户直接观察全袋 PCD 后认为 aug 效果极差。该反馈与轨迹统计方向一致：在最近时间戳、无对齐、仅共同 1,023 个位姿的比较中，port_off vs original 平均/中位/P95/最大位置差为 **0.006755 / 0.006812 / 0.013649 / 0.030549 m**；port_aug vs original 为 **0.053224 / 0.057513 / 0.098372 / 0.142938 m**。这不是 ATE，也不能证明 original 更准确，但足以否定“aug 已显示出地图/轨迹改善”的说法。

- 节点 `rs_trajectory.augmented` 与普通 RS YAML 本来即为 false；本次又把旧长袋/全袋脚本的默认 `AUG` 改为 false，并确保默认关闭全部 RS row/query/residual/color 实验路径。只有显式 `AUG=true` 才开启。配置 Python 测试与 `rs_config_presets` CTest 通过。
- original 与 port_off 均只有 **1,023** 条 LIO/evo 位姿；guard 最后一条累计值分别为 **330 / 331**，警告样本的 `lidar_gap` 中位数约 **200.5 ms**。这与 1,355 个输入帧中约 1/4 未进入 LIO 观测相符。
- aug 在 0.05× 慢速回放中只有 **4** 次 guard 累计跳过，产生 **1,350** 条 LIO 位姿。因此 aug 与 original/off 的差异同时包含“处理帧率/跳过集合不同”的混杂，不能全部归因于增广数学模型；但其当前计算成本和输出表现都不支持默认启用。
- off 的 LIO 分段耗时：ICP 平均 **41.65 ms**、P95 **63.98 ms**，LIO 当前总耗时平均 **47.77 ms**、P95 **77.22 ms**；VIO Jacobian 中位 **1.97 ms**、EKF 中位 **2.67 ms**。这说明不能简单归结为“每帧 LIO 都超过 100 ms”，需要先查 `sync_packages` 的包合并/时间戳记录、guard 取包内最后一帧的口径，以及实时队列/调度。

后续优先级：1) 为 sync/guard 记录每个输入雷达头、包内首尾头、LIO/VIO 标志、窗首尾 IMU 缺口和实际跳过原因；2) 用同一慢速、同一处理帧集合做 original/off 对照，先消除 330 帧级别的观测缺失；3) 再评估 ICP 有效点、体素地图更新和 VIO 无点问题。没有真值前不做精度提升宣称，也不靠放宽 guard 阈值或删除观测来制造“完整轨迹”。

## Guard 分组间隔修复与验证（2026-12-12）

通过 `RS_DEBUG_LIDAR_GAP=1` 的临时结构化日志（验证后已移除）确认：

- 输入雷达头间隔正常，短段 85 个间隔的中位数为 **99.847 ms**；不存在输入断流。
- 修复前短段 21 次 guard 跳过中，**20 次为 `gap_over`，且这 20 个同步组全部 `consumed=2`**。LIVO 一个同步包消费两帧时，guard 用“上一组最后头→本组最后头”计算，得到约 **200 ms**，把正常的两个 100 ms 间隔误判为断档。
- 首帧/少量其他跳过来自 IMU 首尾覆盖；没有证据支持“时间戳被 VIO 覆盖写坏”。
- 同速 original 0.25× 全袋仍累计跳过 **331** 帧、1,023 次 LIO，说明该分组误判是原版继承问题，不是 port 新增开销造成。

修复方式：在 `LIVMapper` 中记录本包消费的相邻真实雷达头最大间隔，并包含上一组尾帧到本组首帧的跨组边界；guard 仍使用原 **200 ms** 阈值和原 IMU 30 ms 覆盖条件，点云切分、IMU 传播、噪声和阈值均未改变。真实输入丢帧形成的相邻 >200 ms 间隔仍会被拦截。

全袋 post-fix 证据（`/tmp/paper_ports/debug_evidence_lidar-gap-guard/postfix_full/port_off`）：

- play_rc=0、node_rc=0；1,355 个雷达回调、1,354 个同步组，其中 330 组消费两帧。
- guard 跳过记录降至 **13**，`gap_over=0`；**1,340** 条 LIO/evo 位姿，而修复前为 1,023。
- `[ VIO ] No point` 日志由 331 降到 **14**；无 solve failure / non-finite 记录。
- 轨迹最大相邻位移约 0.284 m，最大分段速度约 **1.99 m/s**，未见米级跳变。
- FL2 重新构建成功，CTest **6/6 passed**，`rs_config_test.py` 通过。

**尚未证明精度改善**：恢复更多观测后，LIO 平均/P95 耗时升至 **86.53/215.59 ms**（ICP 75.30/189.40 ms）；与旧 original 1,023 位姿参考的最近时间戳位置差平均约 **0.071 m**、P95 约 **0.161 m**。不同处理帧集合和回放速率会混淆比较，且没有真值，因此不能把该差值解释为退化或提升。下一步应分析恢复帧的 IMU 覆盖/传播窗口和 ICP 有效点数，并用同一处理帧集合做轨迹与地图评估。

实验分析脚本和原始证据保留在 `/tmp/paper_ports/debug_evidence_lidar-gap-guard/` 与 `/tmp/paper_ports/pcd_full_20261212/`，不作为仓库内长期调试工件。

## IMU 覆盖与 ICP 有效点核查（2026-12-12）

在保留 guard 修复的版本上，以 `RS_DEBUG_COVERAGE=1` 临时记录 IMU 传播窗口、同步组、体素表、有效点和 match/solve 耗时；验证后插桩已移除。全袋 run：`/tmp/paper_ports/debug_evidence_imu-icp-coverage/full/port_off`，1,351 条 LIO/evo 位姿，play/node rc=0。

### IMU：未发现空窗口或传播区间错误

- 1,351 个 LIO 传播窗口全部有 IMU，每窗口 19–24 条；`imu_count=0` 为 0。
- `prop_end-prop_beg` 全部约 100 ms，无负值；min/median/max 为 99.816/99.845/100.726 ms。
- IMU 头部缺口 mean/median/P95/max 为 2.507/2.478/4.745/5.035 ms；尾部为 2.479/2.472/4.744/5.061 ms，均远低于 30 ms 阈值。
- `pcl_proc_cur` 点数 median 22,063，curvature 跨度 median 99.835 ms；没有证据表明双帧同步组把两帧原始点无时间窗地并入当前 LIO。

### ICP：有效点充足，没有退化到点数枯竭

- 每帧 downsample 点数 median 10,296；effective 点数 mean/median/P95/min 为 **10,051 / 10,106 / 11,098 / 7,744**。
- 迭代次数：1,221 帧为 5 次、125 帧为 4 次、5 帧为 3 次；与修复前分布接近。
- 平均残差 median 0.02166 m、最大 0.03080 m；没有出现有效点骤降或残差爆炸。
- 本轮 match/total 时间 median 19.418/30.708 ms，P95 24.310/38.251 ms；solve（total-match）median 11.221 ms。体素表 median 13,076，match 时间与体素数的相关系数仅约 0.07，不支持“地图越大 kNN 越慢”的简单解释。

### 运行间差异与未解决项

上一轮 A（`lidar-gap-guard/postfix_full`）曾记录 LIO mean/P95 86.53/215.59 ms；本轮 B 为约 31.0/38.3 ms。相近点数和地图规模下该高耗时未复现，因此不能把上一轮慢归因于恢复帧或地图规模，机器负载/执行波动/计时口径仍需单独控制。

A/B 有 1,339 个相同时间戳，不存在最近邻错位，但轨迹位置差 mean/median/P95/max 为 **0.0664 / 0.0515 / 0.1575 / 0.1753 m**。B 与旧 original 1,023 位姿参考的平均差约 **0.0195 m**，而 A 约 0.071 m。说明恢复观测后的轨迹存在明显运行间不确定性，不能用单次 A 的差异判定 guard 修复造成退化，也不能用单次 B 宣称改善。

本轮全点 PCD：8,727,229 点，SHA256 `432abef6c84cfa8c8e897588a84cb6528fb9216e469030ac28930d1df5458a4a`，已复制到 `/home/ywj/slam_data/output/paper_pcd_comparison_20261212/fl2/FULL_port_off_guardfixB_8727229points.pcd`。下一步若继续查轨迹重复性，应固定线程/调度与数据关联随机性，逐帧比较双帧组、匹配平面和 EKF 更新，而不是继续调整 IMU 覆盖或有效点阈值。

## 论文核对与初始化 guard 时间窗修正（2026-12-12 晚）

依据 FAST-LIVO2 arXiv:2408.14035 的 IV-B/IV-C/IV-D、V-B、VI-A/VI-B 静态核对：19D Eq.(11) 的先验误差、`G=KH` 和收敛后协方差更新与代码对应，未发现可证实的更新方程偏差；点面残差与 H 使用同一未归一化法向，平面中心/法向协方差通过 `J_nq` 进入权重。Eq.(20) 的光束发散附加测距项在 port 与上游/original 中均未实现，当前只有固定 TOF 测距方差和轴承方差；这是论文完整度差异，不是 A/B 跨运行差异的已证实原因，本轮未同时修改噪声模型。

最早的 A/B 分叉来自首帧是否建图：A 在 `946685437.799984` 完成首次更新，B 以陈旧的 `last_lio_update_time` 算出 `imu_head_ms=201.463` 并跳过，直到 `.899828` 才首次更新，导致该公共时刻相差 **3.25 cm**。初始化阶段不执行正常传播，`last_prop_end_time` 要到初始化完成后才有效。修正为：仅当初始化完成且传播起点有效时启用 IMU 覆盖检查，并在 `Process2` 前记录实际的 `p_imu->lastPropagationEnd()`。雷达相邻间隔检查、200 ms/30 ms 阈值、扫描切分、噪声和 IEKF 均未改变。

两次 0.25× 全袋修正版 C/D 均 `play_rc=0,node_rc=0`，各 **1,352** 条 LIO 位姿和地图更新、0 guard skip、0 solve failure/non-finite。C/D 全部 1,352 个时间戳相同，无对齐位置差：

| 对照 | 公共位姿 | mean | median | P95 | max |
|---|---:|---:|---:|---:|---:|
| 原 B vs A | 1,339 | 0.066448 m | 0.051545 m | 0.157539 m | 0.175340 m |
| C vs A | 1,340 | 0.015549 m | 0.010737 m | 0.036472 m | 0.100574 m |
| C vs B | 1,351 | 0.054970 m | 0.044463 m | 0.123046 m | 0.130418 m |
| D vs C | 1,352 | **0.008374 m** | **0.008160 m** | **0.016818 m** | **0.036281 m** |

这表明初始化分支修正显著缩小了运行间差异，但没有达到逐位或既定容差等价，也不构成 ATE/精度结论。A 另有 0.509 s IMU 时间戳跳变和大量 loop-back；C 有 3 条 loop-back，D 为 0。C/D 最早观察到的输入差别是 C 在初始化完成前多收到一条 `946685437.545941` IMU，二者最终 `last_imu` 相同但重力均值略异；它是否是后续毫米至厘米级变化的唯一种子仍需受控实验。

完整原始点云与位姿已保存到 `/home/ywj/slam_data/output/paper_pcd_comparison_20261212/fl2/guard_origin_fix_full/`：

- `FULL_guard_origin_C.pcd`：8,732,095 点，SHA256 `c534e8511f37cc6aba10b33a2e21c0b71f3d5b4a21cec4852018266da1b5ce19`。
- `FULL_guard_origin_D.pcd`：SHA256 `551c047bdd3eba9b220de5f9d97a31886537117e83f86b965ce7469316e232a2`。
- 对应 `*_downsampled.pcd` 与 `*_lidar_poses.txt` 同目录保留；这些地图没有做 ICP/SE3/Sim3 对齐，也没有真值精度评估。

结构化统计：`/tmp/paper_ports/debug_evidence_paper-lio-repeatability/full_comparison.json`。FL2 CTest 6/6、Super-LIO CTest 4/4 通过。TR-5.4 的 original-vs-port 默认关闭确定性/容差等价仍未完成。
