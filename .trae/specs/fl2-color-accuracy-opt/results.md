# FL2 参照的点云着色精度交叉对比与 A 内部优化 - 结果

日期：2026-12-07。结论仅适用于本轮 Bright_Screen_Wall / Retail_Street 短窗和现有数据，不是精度、ATE 或全场景泛化结论。

## 1. 最终结论

1. **统一 ABCD 矩阵不能直接回答着色精度**：现有 `/tmp/unified_*` 结果主要包含 factor/export trace 和 TUM，没有可比较的最终彩色 PCD。`applied` 数量不等于颜色更准。
2. **Bright FL2/A/B 地图存在明显覆盖差异**：同一文字 ROI 中 FL2 为 60,908 点，A 历史结果约 14,512–35,485，B 为 7,667；G 中位数均约 73–75，G90 约 127–132。不能用亮像素或点数直接判清晰度。
3. **发现并修复了 A feature-pose 的真实接线缺陷**：旧路径在精确相机节点尚未发布时立即回退 LIO；由于彩色线程通常领先特征求解约一帧，accepted 修正实际没有用于取色。修复为短暂等待同一 stamp 的结果，不借用相邻修正。修复后 Bright 96/398、最终冒烟 88/387 个着色帧实际使用非零修正。
4. **当前 feature-pose 没有证明跨帧净收益**：同一批文字点投影到同帧图像，G 误差中位 5.155→2.122；投影到下一帧却 11.051→12.064。训练/留出误差下降主要说明拟合本帧锚点，不能证明解决跨帧位姿/颜色不一致。
5. **200 Hz 高频 odom 也不是充分修复**：Bright 同图 3.994→2.988，下一帧 10.638→11.109；Retail 整帧代理指标基本不变。它改善了图像时刻插值一致性，但没有带来跨帧净改善。
6. **Retail feature-pose 未获得有效锚点**：深度新旧冲突严重（`rejdz` 中位 83、`mf=0`、accepted=0），不能通过放宽到 0.5 m 以上来制造“成功”。
7. **未修改共享 `pointcloud_colorizer`、D/FL2 或 Super-LIO 定位后端**。当前证据不足以把问题归因到共享采样/遮挡，因此没有为完成计划而强行改共享层。
8. **不建议把 feature-pose 或高频 cam-odom 默认开启**。前者默认仍 false；后者只有显式配置 `color.cam_odom_topic` 才生效。两者均未改变同 run 的 LIO/visual TUM。

## 2. 数据与评价工具

新增 A 包 `tools/`：

- `color_quality_eval.py`：PCD XYZRGB 解析、ROI、逐帧体素 G 一致性、覆盖分子/分母、SHA 和空样本 `null`；`--self-test` PASS。
- `cross_frame_reprojection.py`：固定世界点和已知旋转的跨帧投影诊断。
- `evaluate_color_pose_dumps.py`：读取每帧 `T_wc_lio/T_wc_used`，按图像时间索引比较同图/下一帧 RGB 误差。

旧 162 帧 Bright 数据对账：

| voxel | 指标 | 新工具 | 旧结果 |
| --- | --- | ---: | ---: |
| 1 cm text | eligible / decisive / mixed | 5174 / 4303 / 1374 | 5174 / 4302 / 1374 |
| 1 cm text | mixed fraction | 31.931% | 31.939% |
| 1 cm blue | mixed fraction | 0% | 0% |
| 2 cm text | mixed fraction | 52.164% | 52.106% |

微小差异来自旧 Open3D 颜色转 float 与原始 PCL RGB 位模式的临界分类差别。

证据 JSON：`/home/ywj/slam_data/output/fl2_color_accuracy_opt/spec_evidence/` 下的 `bright_final_map_roi.json`、`bright_candidates_final_roi.json`、`bright_candidates_voxel.json`、`bright_retryfix_same_image.json`、`bright_retryfix_next_image.json`、`bright_highrate_same_image.json`、`bright_highrate_next_image.json`、`retail_highrate_same_image.json`、`retail_highrate_next_image.json`。

代表图 `/home/ywj/slam_data/output/fl2_color_accuracy_opt/spec_evidence/bright_text_roi.png` 只是简单正射点绘制，小字不可读，**不用于支持画质改善结论**。

## 3. 在线短窗记录

所有新运行现位于 `/home/ywj/slam_data/output/fl2_color_accuracy_opt/color_opt/runs/`（迁移前为 `/home/ywj/p2_tmp/color_opt/runs/`），输出目录原子新建；脚本在仓库外，未改统一 runner。

| 场景 | 组 | 结果 |
| --- | --- | --- |
| Bright | `bright_current_base1` | node_rc=0，完整 PCD + 逐帧 shard；feature off |
| Bright | `bright_retryfix1` | node_rc=0，398 个取色位姿，96 个非零修正；同图改善、下一帧略差 |
| Bright | `bright_highrate1` | node_rc=0，406 帧使用 200 Hz 插值；同图改善、下一帧略差 |
| Bright | `bright_final_smoke1` | 提取 lookup 后复测：387 帧、88 个非零修正，LIO/visual TUM 完全一致 |
| Retail | `retail_current_base1` | node_rc=0，约 227 帧；完整彩色地图 |
| Retail | `retail_current_feature1` | node_rc=0；无有效多帧锚点，accepted=0 |
| Retail | `retail_highrate1` | node_rc=0；228 个采样帧，整帧颜色误差无实质改善 |

Bright 跨 run 的 LIO 轨迹存在差异（base/feature 共同 404 个样本的位置差中位约 7.6 cm、最大约 0.18 m），因此最终地图体素翻转率只作为代理，不能把差异归因于相机修正。

## 4. 代码改动边界

A：

- `src/pipeline/visual_pipeline.cpp`：feature-pose 未就绪时等待而非永久回退；外部 cam-odom 独立优先级；逐帧诊断和实际取色位姿 dump（仅显式配置路径时写盘）。
- `include/.../pipeline/visual_pipeline.hpp`、`app/visual_pipeline_options.hpp`：对应选项/状态。
- `include/.../pipeline/color_pose_lookup.hpp`、`test/test_color_pose_lookup.cpp`、`CMakeLists.txt`：精确节点查找与回归测试。
- `src/app/visual_a_app.cpp`：配置 `color.cam_odom_topic` 时启用外部位姿模式。
- `tools/*.py`：只读评价工具。

默认行为：`color.feature_pose_refine=false`，`color.feature_pose_diag_csv`、`color.pose_dump_dir` 和 `color.cam_odom_topic` 为空；未新增默认写盘。

验证：CTest 4/4 通过（factor snapshot、color pose lookup、FL2 bridge、LIO mapping），Python 自测和 `git diff --check` 通过。共享 colorizer 零改动，因此没有进行针对它的 B 重编译。

## 5. 未验证 / 后续建议

1. 未取得 Retail FL2 彩色 PCD，因此没有完成 Retail FL2/A 的同场景直接画质排名；需要一次专门的原生 FL2 出图短窗。
2. 未建立严格固定的“同一批点、同一图像、同一位姿，仅切换策略”的 C++ 离线 colorizer 重放；当前是同 run 保存的世界点与位姿诊断比较，证据等级低于完整离线重放。
3. 未定位 Retail 深度冲突的根因（局部地图生命周期、点云时间/坐标系或 KLT ID 复用）；在修复前不应继续调大锚点距离或重投影门限。
4. 下一候选应是更稳定的多帧/地图锚点与逐点时间补偿，而不是继续增大旋转修正或扫描权重；必须先在固定集上证明下一帧/共视帧误差同向改善。
5. 无 ATE、重影、文字可读性人工评分或实时性结论；本轮没有证明超过 FL2。

## 6. 追加：FL2 LIO + A 图像修正反向组合（2026-12-07）

用户反馈 Super-LIO + FL2 VIO 效果很差后，本组停用 FL2 VIO，改为 FL2 LIO 提供 `/lio/fl2/frame`，由 D 侧 A exporter 运行 A 视觉前端/更新，并把 FL2 `body_cloud` 送入 A 彩色线程。**未修改 FL2/Super-LIO 算法或消息；本轮新增代码限于 A exporter 的彩色模式。**

运行目录：`/home/ywj/slam_data/output/fl2_color_accuracy_opt/fl2_a_color/runs/`；当前可复跑脚本：`/home/ywj/slam_data/output/fl2_color_accuracy_opt/fl2_a_color/run_fl2_a_color.sh`。迁移前二者位于 `/home/ywj/p2_tmp/fl2_a_color/`；归档的 `spec_evidence/fl2_a_run_script.sh` 保留当时实际使用的旧路径版本。bag 为 Retail_Street，`--start-offset 20 --rate 0.5`，FL2 图像 offset=0.1 s。

| 组 | A 更新/因子 | FL2 回注 | 关键配置 | 着色帧 / PCD 点数 | 结果 |
| --- | --- | --- | --- | ---: | --- |
| `fl2_a_color_only1` | off | off | 默认曝光位姿路径 | 163 / 2,264,062 | 彩色 PCD 完整 |
| `fl2_a_inject1` | on | on | 默认 `use_exposure_pose=true`、gap=1.5 | 152 / 2,191,688 | A accepted=0、published=0，无实际因子 |
| `fl2_a_diag_base1` | off | off | 诊断门控 | 163 / 2,301,447 | 彩色 PCD 完整，作为诊断对照 |
| `fl2_a_diag_inject1` | on | on | 诊断门控 | 164 / 2,276,715 | A accepted=150、published=150；FL2 recv=150、applied=110、dup=40、future=1、rejected/stale=0 |

诊断门控为 `visual.use_exposure_pose=false`、`gate.assist_degeneracy=0`、`gate.high_degeneracy=1e-6`，其他跟踪/深度/重投影门限未放宽。因此它不是 A 默认配置结果，也不能与默认 `fl2_a_inject1` 直接当成同配置重复。

### 6.1 投影一致性代理

两组诊断 PCD 均各随机取 150,000 点（seed=7），使用相同 24 张原图、raw 畸变投影、`image_offset=0.1`、`pose_max_gap=0.55`、插值位姿和遮挡容差。**TUM/PCD 均为 LiDAR `T_wl`/`p_lidar`，所以 `--t-il 0 0 0`；不得再叠加 Retail `[0.04165,0.02326,-0.0284]`，否则会重复计入 T_il。**

| 组 | 多视角观测行 | 2+ 视角点 | RGB mean abs | RGB median abs/MAD | RGB p90 |
| --- | ---: | ---: | ---: | ---: | ---: |
| `fl2_a_diag_base1` | 2,542,892 | 148,824 | 13.587 | 7.739 | 33.864 |
| `fl2_a_diag_inject1` | 2,539,564 | 148,575 | 14.874 | 8.765 | 36.765 |

注入组的均值、中位和 p90 均未改善；两组有效观测数接近，`pose_unavailable=0`。逐视角看，24 个共同图像中 21 个注入组 RGB MAD 更高、3 个更低，注入减基线的视角 MAD 差中位为 +0.591。这是**不同在线地图、不同随机点集的非配对最终 PCD 代理**，不是同点/同图/同位姿严格消融或配对显著性检验，也不是 ATE，不能据此宣称统计意义上的严格更差。

注入组共同 150 个 LIO 时间戳的平移差：中位 0.01084 m、p95 0.01749 m、最大 0.03234 m，未出现 NaN/发散。该数值只是跨 run 同世界系差异。`visual_scene_move.tum` 有 236 行，而 LIO TUM 为 165 行；用 visual TUM 评价同一 PCD 得到 RGB mean/MAD=28.124/22.059，明显不适用。原因是 `color.use_own_odom=false` 时彩色使用原始 LIO 缓存，而 visual TUM 是 A 的另一条修正轨迹；两种 TUM 不能混用。

### 6.2 退出与证据缺口

- 四组 A exporter 均 cleanly finished 并保存完整 PCD；但四组 FL2 LIO 节点均在 SIGINT 后报告 `exit code -11`。这不是注入组独有，却也不能排除注入相关退出问题。`launch_rc=0` 不代表所有节点正常退出。
- overrides 请求了 `factor_trace.csv`，实际未生成；最终计数只引用 `nodes.log`，没有声称 trace 已落盘。
- `visual_factor_adapters` Release 增量构建和 `test_visual_adapters` 1/1 通过；D `test_color_accuracy` 14/14 通过。
- 机器可读证据：`/home/ywj/slam_data/output/fl2_color_accuracy_opt/spec_evidence/fl2_a_reverse_color.json`；四组 PCD 副本在 `/home/ywj/slam_data/output/fl2_color_accuracy_opt/spec_evidence/pcd/`，其 SHA-256 与 run 文件一致。完整评价：各 run 的 `color_accuracy_raw_full.json`，另有注入组 `color_accuracy_raw_visualtum.json` 作为错误轨迹口径的诊断记录。迁移清单与新旧路径映射：`/home/ywj/slam_data/output/fl2_color_accuracy_opt/migration_verify.json`。
- 独立只读审查未发现 P0、内参重复缩放、关闭因子后仍发布、坐标/body 云语义错误或单次 SIGINT 死锁。遗留条件性风险：诊断 `use_exposure_pose=false` 的最新位姿无 0.15s 新鲜度检查；`pose_history_max_gap_sec=1.5` 没有同步到共享 colorizer 的 `pose_max_gap`（默认 0.5）；`statsString()` 有既存诊断数据竞争。本轮轨迹最大间隔约 0.40s，未观察到这些风险实际触发；若后续测试更稀疏 LIO、停更或迟到图像，应先加新鲜度门控并统一插值间隔。

**反向组合结论：FL2 LIO + A 彩色链路已跑通并能输出彩色 PCD；诊断配置下因子也确实到达并改变 FL2 轨迹，但本轮投影代理没有显示画质改善。默认 A 曝光位姿路径仍产生 0 因子。不建议仅凭 applied=110 将该组合视为优于 Super-LIO + FL2 VIO 或原 FL2。**
