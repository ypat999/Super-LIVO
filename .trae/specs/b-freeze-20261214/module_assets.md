# 方案 B 模块资产表（冻结审计 2026-12-14）

## 口径

- **独立 B 链路**：`solution_b_tight_coupled/super_livo_visual_b` 的 `VisualPipeline` + `visual_b_app` + Super-LIO 宿主扩展。
- **D/FL2 代理实验链路**：`solution_d_fastlivo2/ws_src/visual_factor_adapters/b_factor_exporter.cpp` 复用 B `VisualPipeline`，但 `/frame` 输入、因子传输和 `fl2_lio_node` 的 post-LIO 6 维更新是另一套宿主路径。r5/r6 的实际因子更新属于后者，不能用独立 B 的 `visual_b_app` 调用关系代替。
- “保留/提取”是资产处置建议，不表示继续开发新功能。路径均相对 `/home/ywj/git/Super-LIVO`，行号以本次审计工作区为准。

| 资产 | 实际路径与调用证据 | 当前状态 | 测试/诊断 | 冻结处置 |
|---|---|---|---|---|
| Persistent Anchor | `constraint/lidar_visual_constraint.hpp:72-76,101,117,133-146`；`src/pipeline/visual_pipeline.cpp:1797-1802,1924-1934` | **当前实际因子来源**。`anchors_` 保存持久 LiDAR/地图锚点，`lv_residuals` 经 `publishVisualConstraint` 投递；另有颜色 `photo_map_anchor`，不是同一机制 | `tests/test_anchor_mismatch.cpp`；`lidar_visual_constraint` 的 residual CSV；r5/r6 factor observations | **提取给 A，思想供 D**。提取时保留锚点年龄、来源、深度/方差和 scan/map 版本；不得把颜色照片地图锚定与持久几何锚点混称 |
| FeatureTrack | `feature_map/feature_track.hpp`；`VisualPipeline::assembleTracks`，`visual_pipeline.cpp:2669-2676`；`keyframe_manager_->updateTracks`，`:1795` | **当前使用**，连接前端、关键帧和约束 | `tests/test_feature_geometry.cpp`；`tests/test_visual_factor.cpp` | **保留，供 D 参考/按需迁移**。跨 run 的 feature ID 可能重编号，禁止跨 run 同 ID 比较 XYZ |
| KeyframeManager | `feature_map/keyframe_manager.hpp`；`visual_pipeline.cpp:1782-1795,1853-1855` | **当前使用**：关键帧判定、track 池和 MSCKF/光度候选轨迹 | `test_feature_geometry.cpp:29-31` 等 | **保留，供 D 参考或迁移**。迁移时需同时明确历史位姿固定与滑窗相关性边界 |
| MSCKF | `constraint/msckf_constraint.hpp:18-21` 明确历史位姿固定、只输出当前 6×6；`visual_pipeline.cpp:1851-1881` 计算并计入质量，`:1924-1928` 明确不投递 MSCKF 因子 | **原型/诊断质量项，不是当前 D 注入因子**。README §4 的“尚未写入宿主”与独立 app 的实际 factor 选择一致 | `test_feature_geometry.cpp:104-157` 覆盖三角化/深度/裁剪等；没有完整历史协方差或联合位姿修正测试 | **保留原型及测试，停止扩展**。不得把 `msckf_eq` 的质量统计当成 r5/r6 的实际 H/b |
| PhotometricConstraint | `constraint/photometric_constraint.hpp`；初始化 `visual_pipeline.cpp:1883-1903`；默认开关见配置 `photo.enable` | **可选原型**。只在 `photo_options_.enable` 时把光度 H/b 加入本地 `H_vis`；实际发布仍只取 `lv_residuals_for_factor_`，因此不是当前 D 的直接光度注入实现 | 未发现独立 photometric 数值测试；只有编译和可选路径 | **保留原型，不作为 D 最终实现**。若未来提取，必须补 Patch warp、曝光、尺度和独立 Jacobian 测试 |
| UnifiedEstimator | `estimator/unified_estimator.hpp:33,82`；`src/estimator/unified_estimator.cpp`；全仓调用仅自身定义/实现和 `visual_pipeline.cpp:982` 的历史注释 | **历史独立估计器实现，当前 pipeline/app 未实例化或调用**。`lidar_visual_constraint.hpp:17` 的“由 UnifiedEstimator 注入”是过期注释 | 未发现当前 CTest 中的 UnifiedEstimator 专项测试 | **保留 B 基线源码，停止扩展**。冻结报告明确它不是 r5/r6 的实际更新器；D 的 `UnifiedEstimator` 同名/类似设计需另行核对，不得混为一体 |
| MapCommitScheduler | `estimator/map_commit_scheduler.hpp:25-46`；`src/estimator/map_commit_scheduler.cpp`；全仓未发现 pipeline/app 调用 | **未接入的历史延迟提交原型**。当前 `visual_pipeline.cpp:1938-1943` 的 map-commit 计时为空段，地图由宿主/LIO 与着色管线按既有顺序处理 | 未发现专项测试 | **保留并记录现有语义，停止扩展**。不能声称 r5/r6 使用该调度器；后续地图版本诊断应记录真实宿主提交而非此类名 |
| Degeneracy Prior | 公共 `common/super_livo_common/include/super_livo_common/degeneracy_signature.hpp`；`visual_pipeline.cpp:395-400,1269-1273,1712-1717,1932-1933`；`visual_b_app.cpp:455-465`；各向异性函数 `anisotropic_prior.hpp:24-37` 仅见 A `src/update/visual_update.cpp:77` 调用 | **退化签名解析和严重度传递仍在 B 使用**；`directionalPositionInformation` 的“B buildLidarPrior”描述已过期，当前 B/app 未找到调用。B app 另有 `info_ratio_*(1+4sev)` 信息上限，不等同于各向异性位置先验 | 未找到公共 degeneracy/anisotropic 的独立专项测试；D 的 r5/r6 不依赖独立 B app 的这一上限路径 | **只与 A 共用已验证的纯算法**。保留签名解析；不得把 A 的各向异性先验写成 B/r6 已生效。若提取，先补数值和方向测试 |
| Colorizer | `pointcloud_colorizer/`；B 调用 `visual_pipeline.cpp:988-1001,2033-2035,2284-2302`；D `b_factor_exporter` 使用同一公共包 | **公共模块，继续保留**。r6 `median_voxel_size=0`，不做体素颜色融合/空间去重 | `solution_d_fastlivo2/ws_src/fast_livo_split/tests/test_rgb_map_accumulator.cpp`；既有颜色准确率脚本和 PCD 审计 | **继续作为公共模块**。冻结后只修明确复现缺陷；不再以颜色参数搜索作为 B 精度主线 |
| 诊断与评测工具 | D `fl2_lio_node.cpp` factor_information_debug；`fl2_vio_node.cpp` frames/cov/match 日志与 `vio_match_trace`；`fl2_experiment.py` runner/validity；`record_lio_points.py`；`solution_d_fastlivo2/scripts/color_accuracy*.py`、`trajectory_accuracy.py`、`recolor_scan_pose_variants.py`；本规格 `freeze_baseline.py` | **D 代理链路的主要可复用资产**。r5/r6 的 H/b/P/延迟证据来自这里；r7 暴露 Python LioFrame 录制与退出清理缺陷 | `test_fl2_experiment_config.py`、`test_split_types.cpp`、`test_vio_match.cpp`；本次新增离线 `analyze_observability.py`、`analyze_generalized_info.py`、`perturbation_gain.py`（位于 output diagnostics，待纳入可复现工具位置） | **优先提取可复用部分**：消息计数、因子审计、有效性分类、PCD 完整性、固定 XYZ 配对和时间语义。r7 失败通道未修复前不得标为稳定 |

## 额外运行时事实

1. r5/r6 的 B `VisualPipeline` 负责特征/锚点和观测；`fl2_lio_node::accumulateReprojection + poseInformationUpdate` 负责实际 FL2 状态更新。`fl2_vio_node` 的原生 `VIOManager::processFrame` 是另一条代理 VIO 路径，不能与 B 的 MSCKF/UnifiedEstimator 混算。
2. 当前 README §4 对 MSCKF“只用于质量/诊断、不写宿主”的描述与 `visual_pipeline.cpp` 一致；但 `lidar_visual_constraint.hpp:17`、`common/super_livo_common/README.md:10-11` 的部分文字仍描述旧的 UnifiedEstimator/buildLidarPrior 接线，应以本表和调用点为准。
3. 独立 B 的历史 ATE/退化数字与 D r5/r6 不是同一二进制、同一宿主或同一实验口径；冻结报告不得相互替代。
