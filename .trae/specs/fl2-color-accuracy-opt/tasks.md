# FL2 参照的点云着色精度优化 - 实施计划

## Task 1: 固定数据清单、代码/运行基线与评价口径
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 核对 Bright/Retail 的 FL2、A、B 彩色 PCD、逐帧点、原图、TUM/T_wc、诊断 JSON 和统一矩阵结果；记录绝对路径、大小、时间窗和缺失项。
  - 保存本轮 A/colorizer 源码哈希、当前参数、构建与进程环境；不修改其他 agent 的 D/FL2 运行。
  - 将评价证据输出到本 spec 的 `evidence/`（小 JSON/CSV/代表图），大型中间 PCD 放 `/home/ywj/p2_tmp/color_opt/` 或既有输出区。**2026-12-07 迁移后：全部运行、PCD 与证据统一移至 `/home/ywj/slam_data/output/fl2_color_accuracy_opt/`，spec 仅保留需求/计划/结果文档。**
- **Acceptance Criteria Addressed**: AC-1, AC-6
- **Test Requirements**:
  - `rule` TR-1.1: 数据清单中每条结论可追溯到实际存在的文件；缺失字段标 `null/not_available`，不伪造 0。
  - `rule` TR-1.2: 至少确定一组 Bright FL2/A 同 ROI 数据及一组 Retail 可用 A/参照数据，并注明是否能固定点/图/位姿重放。
  - `rubric` TR-1.3: 可比性分级；scale 1–5；1=只列路径，3=有时间窗和坐标说明，5=明确输入观测、运行配置、覆盖和可做的消融类型；threshold >=4。
- **Completion Evidence**:
  - Bright FL2/A/B 地图、218–224 逐帧点/图像/T_wc、162 帧文字 shard、10/200 Hz TUM 均存在；统一 ABCD 目录主要是 trace/TUM，没有最终彩色 PCD，不能直接做画质排名。
  - Retail 未找到 FL2 彩色 PCD；Open Question 保留 not_available，不用 Bright 替代。
  - 数据可比性为 4/5：Bright 可做固定世界点/图像重投影和同 run 位姿 A/B；跨在线 run 的轨迹不同（base vs feature 中位差约 7.6 cm），最终地图比较降级为代理指标。
  - 证据：`/home/ywj/slam_data/output/fl2_color_accuracy_opt/spec_evidence/bright_final_map_roi.json`、`bright_current_base_vs_feature_roi.json` 及本目录 results 草稿。

## Task 2: 建立并自检可复现的着色质量评价
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 优先复用 `debug-single-multi-color`、`debug-frame-projection-error` 的离线脚本/统计口径；缺失脚本在 A 包 `tools/` 或仓库外实验目录补齐，避免重复实现。
  - 支持 binary PCD XYZRGB 读取、ROI/公共覆盖、点密度与颜色翻转/局部对比统计；如可取得逐帧 T_wc 和原图，支持跨帧重投影误差及分位数。
  - 输出机器可读 JSON/CSV、命令和输入 SHA；生成 Bright 文字 ROI 与 Retail 代表视角图。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-5
- **Test Requirements**:
  - `rule` TR-2.1: 小型合成 PCD 的坐标/RGB 解析正确；零扰动投影误差 <1e-6 px，已知像素偏移能被检出。
  - `rule` TR-2.2: 每个比率均带分子/分母、有效点数、覆盖或对应数；无对应时为 `null` 并给原因。
  - `rule` TR-2.3: 对同一输入重复运行 JSON 指标一致（确定性随机种子），不修改输入文件。
  - `rubric` TR-2.4: 指标可解释性；scale 1–5；anchors 同 AC-2/AC-3；threshold >=4。
- **Completion Evidence**:
  - 新增 `tools/color_quality_eval.py`：binary/ascii XYZRGB、ROI、逐帧体素颜色一致性、SHA、分子/分母和空样本 null；`--self-test` PASS。
  - 与旧 162 帧脚本对账：text 1cm 5174 eligible/4303 decisive/1374 mixed/31.931%（旧 31.939%）；blue 0%；2cm 52.164%（旧 52.106%），1 个临界 decisive 差异来自 RGB 解码。
  - 新增 `cross_frame_reprojection.py` 与 `evaluate_color_pose_dumps.py`：同帧 G MAE≈0.42–0.48，跨帧基准与拟合旋转可区分；输出对应数和覆盖。
  - Rubric 4/5：指标可重算且带分母； Retail 专用 ROI/控制区尚未标定，不能直接沿用 Bright 坐标。

## Task 3: FL2/A/B 交叉对比与优化分支选择
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 在相同 ROI 和指标下比较已有 FL2/A/B 结果；区分几何分层、跨帧颜色翻转、单帧投影偏差、覆盖/稀疏和累积填孔。
  - 将统一矩阵的 factor/TUM 仅用于判断位姿修正是否可能相关，不直接当作画质收益。
  - 按证据排序候选：高频图像位姿/feature-pose、图像时间/插值、采样与遮挡/质量门控、点云逐点时间；排除已证伪且无新证据的分支。
- **Acceptance Criteria Addressed**: AC-1, AC-3, AC-5
- **Test Requirements**:
  - `rule` TR-3.1: 至少完成 Bright FL2 vs A 的受限 ROI 对照；Retail 若无 FL2 彩色 PCD，明确标 not_available，不用其他序列替代。
  - `rule` TR-3.2: 每个候选有“支持证据/反证/需要的最小实验/停止条件”，每轮最多改变一个主要变量。
  - `rubric` TR-3.3: 对照变量控制达到 AC-3 threshold；不能严格固定输入时明确降级。
- **Completion Evidence**:
  - Bright 最终地图同 ROI：FL2 60,908 点、A 14,512–35,485、B 7,667；G 中位均约 73–75、G90 127–132，点密度/覆盖差异大，不能用亮点数直接判清晰度。
  - 固定世界点：同帧 G 误差约 0.42；跨帧基准 5.83，SIFT 理想旋转后 2.58，支持“图像时刻小旋转/位姿不一致”分支。
  - 候选排序为：先修 feature-pose 实际接入，再测高频位姿；体素平均/固定像素偏移/通用光度对齐不重复实施。Retail FL2 彩色参照缺失，明确 not_available。
  - Rubric 4/5：Bright 可做同输入位姿对照；最终地图跨 run 只作受限代理，未做严格 FL2 同观测集重放。

## Task 4: 固定观测集离线重放与 A feature-pose 修复
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 若现有逐帧点/图/位姿完整，建立固定观测集离线重放：同一批世界点、图像、内参/外参和 LIO 位姿，仅切换 feature-pose 或指定着色变量。
  - 审查并修复 A `color.feature_pose_refine` 的实际 production 路径：深度锚点、训练/留出、旋转/平移参数、限幅拒绝、每帧基准/修正缓存与覆盖回退。
  - 增加逐帧 CSV/JSON 诊断：stamp、corr/train/holdout、base/opt RMSE、dr/dp、accept/reject 原因、回退和耗时；不写高频日志除非 debug 开启。
  - 默认仍关闭，不修改 ESKF、LIO pose cache、odom/TUM 或 factor 主链路。
- **Acceptance Criteria Addressed**: AC-3, AC-4, AC-5
- **Test Requirements**:
  - `rule` TR-4.1: 合成已知小旋转扰动可被估计；错误深度/不足 holdout/NaN/顶限幅被拒绝并返回基准；无有效修正时着色不中断。
  - `rule` TR-4.2: 接受帧的留出 RMSE 与覆盖改善可复核；拒绝帧不污染相邻帧（精确 stamp 查找，不跨帧插值修正量）。
  - `rule` TR-4.3: 同输入下 LIO/ESKF 调用与 TUM 不受彩色开关影响；默认配置仍 false。
  - `rubric` TR-4.4: 离线优化证据达到 AC-3 >=4；若数据不足，记录 blocked，不用在线 applied 数替代。
- **Completion Evidence**:
  - 增加逐帧 pose/anchor/holdout CSV 与实际 `T_wc_lio/T_wc_used` dump。发现并修复关键接线缺陷：彩色 worker 首次快照缺少本帧 feature-pose 时立即回退 LIO，导致旧实现即使 accepted 也从未用于取色。现改为精确节点未就绪时返回 false，由有界 pending-color 重试；不借用相邻修正。
  - 新增 `color_pose_lookup.hpp` 与 `test_color_pose_lookup.cpp`，覆盖精确匹配、未就绪等待、禁止相邻/未来外推和 NaN；PASS。
  - `bright_retryfix1`：398 个着色帧中 96 个实际使用非零修正；`bright_final_smoke1`：387 帧中 88 个，LIO/visual TUM 逐位相同。默认 feature_pose_refine 仍 false。
  - 同图固定点 G 中位 5.155→2.122，但下一帧 11.051→12.064；说明拟合本帧锚点不等于跨帧改善。Rubric 3/5：完成同输入位姿对照，但没有证明净着色收益，不能达到建议开启的 4 分。

## Task 5: 共享 colorizer 的证据驱动单变量优化
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 4
- **Description**:
  - 仅当 Task 3/4 显示主要残差来自共享采样、遮挡、深度边缘、图像同步或位姿插值时实施；否则取消该任务的代码改动并保留原因。
  - 为新行为增加默认关闭的独立参数和单元测试；不改变既有默认 RGB/质量结果。
  - 若修改共享层，检查 A/B 调用方的兼容性，避免只修 A 却破坏 B。
- **Acceptance Criteria Addressed**: AC-2, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-5.1: 合成遮挡/越界/深度边缘/无效位姿用例证明新开关行为与回退正确。
  - `rule` TR-5.2: 开关 OFF 时既有输出与测试保持一致；ON 时报告 assigned/quality/reject 与覆盖，不靠大面积丢色降低误差。
  - `rule` TR-5.3: A/B 编译和至少一个共享 colorizer 测试通过；无未说明的 D/FL2 改动。
- **Completion Evidence**:
  - 未修改 `pointcloud_colorizer`：现有证据指向图像时刻位姿/锚点稳定性，尚不足以把残差归因到共享采样、遮挡或深度边缘；按任务约束不实施无依据改动。
  - TR-5.1/5.2 不适用（无新开关）；既有 A 构建与 4 个 CTest 通过。B 未重新编译，因为共享层零改动，Task 7 仍需做最终边界核查。
  - 该任务以“调查后不改代码”完成，不声称完成了共享层优化。

## Task 6: Bright/Retail 在线短窗复核与轨迹守门
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 4, Task 5
- **Description**:
  - 只对离线有净收益的候选运行在线 baseline/candidate；若没有候选达到门槛，不强行跑多组参数扫描。
  - 同包、同窗口、同 rate/CPU/标定，独立 domain/OUT 和本轮进程组；保存 PCD、TUM、日志、参数 SHA、退出码及资源统计。
  - 比较轨迹、有效着色帧、点数/覆盖、重投影/颜色指标和耗时；至少一组重复或固定集复核，避免把单次在线抖动当收益。
- **Acceptance Criteria Addressed**: AC-4, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-6.1: 每组有完整 manifest/退出状态和实际生效参数；未干扰其他 agent 进程。
  - `rule` TR-6.2: 着色候选未改变定位轨迹；inject/reinject 无非预期计数，无 NaN/发散。
  - `rubric` TR-6.3: 按 AC-5 评分；无改善则形成可复核负结果，不宣称优化成功。
- **Completion Evidence**:
  - Bright 同脚本 baseline/feature/highrate 各一轮，均 node_rc=0、约 400 个逐帧 shard 和完整 PCD；feature/highrate 与 baseline 的最终 ROI 点数为 35,281/35,481 vs 35,485，无明显覆盖损失。
  - Retail baseline/feature/highrate：feature 因深度冲突（rejdz 中位 83、mf=0、accepted=0）无法验证；highrate 228 个采样帧同图/下一帧整体颜色指标基本无净改善。Retail 无可靠局部墙面 ROI，整帧代理误差大，不能与 Bright 横比。
  - 轨迹守门：同 run lio/visual TUM 完全一致；跨 run LIO 轨迹有差异，未用于精度排名。
  - AC-5 自评 3/5：完成可复核的负结果并排除“修正未生效”的接线问题，但没有净着色改善，不建议默认开启或扩大参数扫描。

## Task 7: 最终构建、证据汇总与独立 Review
- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 6
- **Description**:
  - 最终 Release 构建 A/colorizer 与相关测试；检查默认配置、`git diff --check`、变更文件和临时产物。
  - 在本 spec 写 `results.md`（若需要）汇总矩阵、负结果、限制和复现命令；同步 A README 仅在参数/运行方式变化时更新。
  - 由全新只读审查者核对指标可复现性、轨迹零污染、默认关闭、共享层回归和结论边界；修复 actionable findings。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-4, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-7.1: 所有最终构建/测试有命令、退出码和日志；未运行项明确列出。
  - `rule` TR-7.2: 独立 Review 无遗留 actionable 高优先级问题；D/FL2/Super-LIO 后端无本轮未授权修改。
  - `rubric` TR-7.3: 交付可复现性与结论边界达到 AC-1/AC-3/AC-5 要求。
- **Completion Evidence**:
  - Release 构建 A app 成功；CTest 4/4 通过；Python `--self-test`、`git diff --check` 通过。
  - `results.md` 记录矩阵、负结果、覆盖、轨迹守门、默认开关与未验证项；证据 JSON 现统一在 `/home/ywj/slam_data/output/fl2_color_accuracy_opt/spec_evidence/`。
  - Task 1–6 的 A 优化阶段未编辑 D/FL2/Super-LIO 或共享 colorizer；A/B 共享层零改动，因此未把 B 重编译列为已运行。后续 Task 8 的反向组合仅编辑 D 侧 A 导出器，不能据此声称整个 Task 7 期间 D 零改动。
  - AC-5 未达到建议开启的 4 分（自评 3/5），不宣称优化成功；Task 7 的独立 Review 仍待完成。

## Task 8: FL2 LIO + A 图像修正反向组合与彩色 PCD
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 7 的既有评价工具；用户追加的反向组合要求
- **Description**:
  - 停用 FL2 VIO，以 FL2 LIO `/lio/fl2/frame` 驱动 A 可视化管线；将 `body_cloud` 输入 A 彩色线程并保存 XYZRGB PCD。
  - 先验证只出图，再验证默认 A 因子通路；发现曝光时刻位姿与历史间隔问题后，用明确标记的诊断配置完成注入/未注入对照。
  - 核验 PCD 非空、RGB、有限坐标、轨迹和桥接计数；用同一 D 多视角评价器计算最终地图投影代理，不把 applied 数当画质收益。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-5, AC-6, AC-7
- **Test Requirements**:
  - `rule` TR-8.1: 每组有独立输出、生效参数、PCD/TUM/日志和退出状态；PCD 点数与日志一致。
  - `rule` TR-8.2: 注入组记录 A 发布与 FL2 接收/应用/拒绝/重复/ future 计数；无因子组不得伪造应用记录。
  - `rubric` TR-8.3: 评价明确 `T_wl`/`T_il`/`T_lc` 口径、随机点非配对限制、诊断配置与退出异常，不做无真值 ATE 或严格同点集排名。
- **Completion Evidence**:
  - 四组均生成完整 binary XYZRGB PCD，所有点坐标有限且 RGB 非零：`fl2_a_color_only1` 2,264,062；`fl2_a_inject1` 2,191,688；`fl2_a_diag_base1` 2,301,447；`fl2_a_diag_inject1` 2,276,715。
  - `fl2_a_inject1` 使用默认曝光位姿路径时 A accepted=0、有效约束=0、published=0，不能称为“注入有效”。`fl2_a_diag_inject1` 改用 `use_exposure_pose=false`、`assist_degeneracy=0`、`high_degeneracy=1e-6` 后 A 视觉帧=241、accepted=150、有效约束=30,689、published=150；FL2 最终可见计数 recv=150、applied=110、rejected=0、stale=0、future=1、dup=40。
  - 诊断对照：base 为 factors/update=false + inject=false；inject 为 factors/update=true + inject=true，是完整开关链比较，不是单变量因子隔离。
  - 同口径评价各 150,000 点、24 张原图、raw 模型、offset=0.1s、pose_max_gap=0.55s、seed=7：base RGB mean/MAD=13.587/7.739，inject=14.874/8.765；24 个视角中 21 个 inject MAD 更高、3 个更低。inject 未显示改善，且为不同在线地图的非配对代理，不宣称严格更差或统计显著。
  - 共同 150 个 LIO 时间戳的平移差中位 0.01084m、p95 0.01749m、max 0.03234m；不是 ATE。inject 的 visual TUM 有 236 行，用它评价同一 PCD 的 RGB mean/MAD=28.124/22.059，仅证明轨迹口径不可混用；彩色默认使用原始 LIO 缓存。
  - 四组均报告 FL2 节点在 SIGINT 后 `exit code -11`；A exporter 均 cleanly finished 且 PCD 保存完成。不能声称 launch_rc=0 等于所有节点正常退出，也不能排除注入相关退出问题。
  - 请求的 `factor_trace.csv` 未生成；最终计数仅来自 `nodes.log`，未声称 trace 落盘。
  - `visual_factor_adapters` Release 增量构建退出 0，`test_visual_adapters` 1/1 PASS；D `test_color_accuracy` 14/14 PASS。证据：`/home/ywj/slam_data/output/fl2_color_accuracy_opt/spec_evidence/fl2_a_reverse_color.json`、`/home/ywj/slam_data/output/fl2_color_accuracy_opt/fl2_a_color/verify_adapter.log`、`/home/ywj/slam_data/output/fl2_color_accuracy_opt/spec_evidence/fl2_a_color_accuracy_tests.log`。
  - 独立只读审查（仅覆盖 D exporter/本轮证据）：未发现 P0、内参重复缩放、factors=false 仍发布、T_wl/T_il/body 云语义错误或单次 SIGINT 死锁/重复保存。遗留：A `use_exposure_pose=false` 直接采用最新位姿且绕过 0.15s 新鲜度检查；`pose_history_max_gap_sec=1.5` 未同步到 `colorizer_options.pose_max_gap`（默认 0.5）；`statsString()` 诊断读取存在既有数据竞争。本窗口未观察到这些条件实际触发（轨迹最大间隔 0.40s、图像持续到达），不在本轮授权范围内修改 A/共享 colorizer，后续稀疏/停更场景需先加固。
  - FL2 SIGINT `-11` 与既有 `a-fl2-image-combos/review.md` 记录一致；用户此前选择“只记录，不修 D”。本轮未据此修改 FL2 后端。
