# Debug Session: b-color-coverage
- **Status**: [CLOSED]
- **progress_status**: complete
- **Issue**: 分析旧 Retail t563 对比中 B 有效上色覆盖率约为 A/FL2 一半的原因。
- **PROJECT_ROOT**: `/home/ywj/git/Super-LIVO`
- **EVIDENCE_DIR**: `/home/ywj/slam_data/output/trae-debug/b-color-coverage`
- **LOG_FILE**: `/home/ywj/slam_data/output/b_accuracy/retail/retail_color_stage05/node.log`

## Hypotheses
| ID | Hypothesis | Conclusion | Evidence |
|----|------------|------------|----------|
| C1 | 投影位姿/时间同步导致大量点在图外或失败 | **REJECTED（当前版本）；旧 run 无法完全归因** | 当前 `pose_fail=0`、`fov=0`，t563 `outside=7195/hits=13724`；新旧丢图、超时、位姿空洞次数一致；旧 `dt_img_cloud` 仅 1–5 ms |
| C2 | 遮挡/深度边缘过滤误删一半 | **REJECTED** | t563 当前仅 edge=292、occ=11、lowq=99、rgbfail=0；全窗口 edge 中位 139、occ=4、lowq=126，远不足一半 |
| C3 | 质量阈值/高光/RGB 采样失败导致低覆盖 | **REJECTED** | 当前 `assigned == quality_positive`，`rgb_assign_fail=0`；高光点计入 assigned，非主要损失 |
| C4 | 上色后地图累积/PCD 保存丢点 | **REJECTED** | 旧 PCD 8,418,697 ≈ 1301×6526×99.2%；新 PCD 17,294,001 ≈ 1302×13362×99.4%；累积按 quality>0 全量 append，无体素减点/上限触发 |
| C5 | 旧 run 与当前代码/库/运行状态不同版，旧运行本身每帧 hits/assigned 减半 | **CONFIRMED（旧运行差异）；具体旧代码行 INCONCLUSIVE** | 同一 bag、同一参数重跑，当前 B 恢复 1.33 万点/帧、PCD 1729 万，与 A 的 1728 万相当；旧 PCD 在共同 10 cm 体素内点数比中位 0.504；旧节点 13:57 使用的彩色库已在 19:10 被覆盖，无法还原当时完整运行组合 |

## Decisive Evidence
### 1. 新旧运行的每帧计数
- 旧 `retail_full04`：t563 前 114 个日志帧，输入中位 21,435，上色中位 **6,526**，比例 0.305。
- 当前 `retail_color_stage05`：t563 前 113 个日志帧，输入中位 21,419，上色中位 **13,362**，比例 0.626。
- 两次运行输入点数、丢图/超时/位姿空洞次数相同；不是雷达输入少或队列大面积丢帧。

### 2. 当前版本完整漏斗（t563 附近，`stage_current.csv`）
```text
input=20919
pose_fail=0
outside=7195
fov=0
hits=13724
edge=292
occ=11
lowq=99
rgbfail=0
assigned=13322
quality_positive=13322
```
整个 555–570 s 窗口：输入中位 21,160、hits 13,483.5、assigned 13,237；过滤损失合计仅数百点。

### 3. 最终 PCD 与每帧计数闭合
- 旧：8,418,697 点；按 1301 帧×6526 估算为 8,490,326，实际/估算 99.16%。
- 新：17,294,001 点；按 1302 帧×13362 估算为 17,397,324，实际/估算 99.41%。
- A：约 17,282,xxx（17.28 M）。
因此不存在额外的保存减半或体素精简。

### 4. 不是空间区域裁剪
同一 FL2 t563 相机下比较旧/新地图的像素覆盖：
- 中心 50%：旧 99.75% / 新 99.98%；
- 中心 80%：旧 98.14% / 新 99.45%；
- 外围 20%：旧 89.13% / 新 92.96%。
旧图并非某块 ROI 完全无点，而是同一像素/体素内观测密度约减半。B 的 `crop_ratio` 默认 1.0，YAML 未设置，A Retail 同样全幅。

### 5. 不是世界坐标整体错乱或轨迹尺度异常
- 新旧 PCD 的 xyz 范围与中位数几乎一致。
- 共同 10 cm 体素 167,926 个；旧/新点数比中位 **0.504**，共同体内总点数比 0.4895。
- 差异遍布全程，不是局部路段丢失。

### 6. 版本边界
- 旧 run：2026-12-05 13:57，记录 HEAD=a0ae7f0，但工作区有大量未提交修改。
- 旧 B 二进制链接 `/home/ywj/git/Super-LIVO/install/pointcloud_colorizer/lib/libpointcloud_colorizer.so`；该库在 **2026-12-05 19:10** 被重建覆盖。
- 16:39 冻结旧库为四参数 `process`；当前库含 Stats 与 raw-distortion 接口。
- 因此不能用当前源码/当前库反推旧 run 的具体内部计数；旧运行也未开启 color-stage 日志。

## Interpretation
1. **“B 方案的有效上色率天然只有 A 一半”不成立。** 当前代码在相同 bag 上已达到 A 的每帧与全图点数水平。
2. 旧 B 的稀疏画面主要是**每帧成功投影/保留的观测数约减半**，并原样累积到 PCD；不是保存、体素滤波、遮挡、边缘、低质量或高光过滤造成。
3. 旧运行的具体根因（当时未提交 B 代码、旧彩色库、或旧运行状态）无法仅凭现有产物唯一确定；不应编造为某一个参数 bug。
4. 之前用旧 B PCD 得出的“B 覆盖只有 A 一半、视觉注入导致差异”等结论需要标注为**旧运行结果**，不能代表当前 B。

## Next Actions
- 对比/验收统一使用当前 `retail_color_stage05` 或之后的新 run，不再使用 `retail_full04` 代表当前 B。
- 若必须追回旧根因，需要保留旧二进制及其依赖库（建议 frozen_libs 包含 `libsuper_livo_visual_b.so`、`libpointcloud_colorizer.so`、`liblio.so`），并在下次复现时开启 stage 统计。
- 后续每次跑批在 meta 中记录彩色库 md5、mtime 与 `ldd`，避免动态库事后被覆盖导致不可追溯。

## Evidence Files
- `stage_current.csv`：当前每帧完整漏斗。
- `voxel_density.json`：旧/新共同体素点数比。
- `coverage_regions.json`：中心/外围像素覆盖。
- `params_old_new.diff`、`old_visual_pipeline.cpp`、`old_visual_b_params.yaml`。
- `body_cloud_git_compare.txt`：旧/新 dense body 输入路径。
- `compare_colorizer_binaries.sh`：旧/新库符号与 md5。
- 当前 PCD：`retail_color_stage05/pcd/super_livo_visual_b_colored.pcd`。

## Final Evidence Gate
- **Evidence Sources**: 新旧节点日志、当前 stage CSV、新旧 PCD、共同体素/区域渲染、构建时间与动态库符号、git 版本。
- **progress_status**: complete
- **Conclusions**: C1–C4 在当前可验证口径下 REJECTED；C5 确认“旧运行与当前实现不同且旧每帧点数减半”，但旧版具体代码级原因 INCONCLUSIVE。未修改生产算法；临时 stage 插桩已清理，`visual_b_app` 已重新构建安装，`ctest -R 'feature_geometry|visual_factor'` 2/2 通过。
