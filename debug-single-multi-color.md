# Debug Session: single-multi-color
- **Status**: [CLOSED]
- **progress_status**: evidence_collected
- **Issue**: Bright_Screen_Wall 上方文字在 FL2 PCD 可辨，当前 B PCD 不可辨。先区分单帧投影/取色错误与多帧累积匹配错误，不提前改算法。
- **PROJECT_ROOT**: `/home/ywj/git/Super-LIVO`
- **EVIDENCE_DIR**: `/home/ywj/slam_data/output/trae-debug/single-multi-color`
- **LOG_FILE**: `/home/ywj/slam_data/output/b_accuracy/bright/bright_crossframe03/node.log`
- **OUTPUT_ROOT**: `/home/ywj/slam_data/output`（已由 `/home/ywj/slam_data/b_accuracy` 与 `/tmp/trae-debug/visual-pose-jitter` 迁移并校验文件数/字节数）

## Hypotheses
| ID | Hypothesis | Falsifiable signal | Conclusion |
|----|------------|--------------------|------------|
| F1 | 单帧点云投影到图像时已错位/采样错误 | 同一世界点跨帧投影到下一帧原图出现高颜色残差，小幅图像位移可显著降低 | **CONFIRMED（存在随帧变化的小幅投影偏差；不是整层固定大平移）** |
| F2 | 单帧颜色基本正确，多帧累积后才重影 | 单帧无明显错误，多帧后笔画扩散、孔洞填平 | **CONFIRMED（多帧扩散/填孔明显，但并非仅由多帧造成）** |
| F3 | 点云空间覆盖稀疏是不可读的唯一原因 | 单帧文字区只有少量点；增加帧数后覆盖率提高 | **REJECTED AS SOLE CAUSE（稀疏是事实；跨帧颜色/位置不一致额外存在）** |
| F4 | 旧“逐帧分片”实际是累计地图 | 每片点数随帧号累计 | **REJECTED（每片约 1.1–1.4 万点，是当帧增量；旧分片未覆盖目标区域）** |

## ROI 修正
先前摘要中的 `y=-4.15..-2.40, z=2.34..2.65` 实际对应**顶部 LED 灯带**，不是用户指出的上方三行小字。
由带米制坐标的 FL2/B 总览重新校准，目标小字为：
- `x=3.5..6.5 m`
- `y=-4.25..-3.35 m`
- `z=1.80..2.20 m`
- 核心两行汉字统计子区：`z=1.96..2.105 m`

证据：`overview_FL2_yz.png`、`overview_B_full_yz.png`、`sharp_FL2_roi.png`。

## Evidence
1. **单帧覆盖**：第 242 帧目标 ROI 仅 214 点，核心区亮文字判定点 11 个；单帧/5 帧不能稳定读字。
2. **多帧变化**：20 帧约 4,592 个 ROI 点，文字结构开始出现；60 帧约 13,474 点，白色笔画连接、内部孔洞明显减少；B 全图进一步填成亮块。FL2 全图仍保留部分字形与内部孔洞。
3. **相邻帧世界点一致性**：第 520–550 帧的核心文字白色点，在 y-z 墙面的最近邻距离中位数约 **0.039 m**，p90 约 **0.065 m**。该尺度与小字笔画/字间距相当，不能简单解释为雷达点间距。
4. **同体素颜色翻转**：1 cm 体素、至少 3 帧观测的 4,302 个有效文字体素中，1,374 个（**31.9%**）同时出现亮文字色与蓝色底；旁边纯蓝对照组 933 个此类体素中为 **0%**。2 cm 体素分别为 **52.1%** 与 **0%**。文字边缘自身可造成部分翻转，因此该项只作支持证据，不单独作为位姿根因证明。
5. **跨帧原图重投影（最强证据）**：使用同批 `bright_crossframe03` 的逐帧世界点、完整 `T_wc` 和 rectified 原图，将第 N 帧 ROI 点投影到第 N+1 帧图像，并与第 N 帧保存颜色比较：
   - 220→221：文字亮区绿色通道误差中位数 **33.94 → 5.52**，最佳整体小位移 `(-2,-1) px`。
   - 221→222：**18.16 → 4.87**，最佳 `(0,+2) px`。
   - 222→223：**32.34 → 12.39**，最佳 `(-12,-4) px`，说明并非所有帧都能用同一个 1–2 px 固定偏移解释。
   - 223→224：**23.71 → 11.31**，最佳 `(+1,+3) px`。
   - 同帧回投误差约 0.45–0.49（颜色量化/双线性采样），证明投影公式、内参和颜色通道读取自洽；跨帧误差不是保存/解析错误。

## Interpretation
- 可否定“只是单帧点少，多帧天然就会清楚”的单一解释。
- 可确认最终 PCD 同时受**采样稀疏**和**跨帧投影/世界坐标不一致**影响。
- 现有证据尚不能把小幅偏差唯一归因于 LIO 轨迹、图像时刻、相机外参或逐点去畸变中的某一项；也不支持直接改成某一个固定像素偏移。
- 本轮按用户要求只做判定，未修改取色/位姿/累积算法。临时 F1 图像与 `T_wc` 插桩已删除；`run_b_isolated.sh` 输出根目录迁移及既有功能改动保留。

## Evidence Files
- `contact_sheet_single_to_full.png`：B 1/5/20/60 帧、B 全图、FL2 同 ROI 对比。
- `sharp_B_1frames_242.png`、`sharp_B_5frames_242.png`、`sharp_B_20frames_242.png`、`sharp_B_60frames_242.png`。
- `sharp_B_full_roi.png`、`sharp_FL2_roi.png`。
- `projection_frames/frame_218..224_{image,projected,overlay}.png` 与 `frame_*_T_wc.txt`。
- `cross_frame_reprojection.json`、`cross_frame_shift_search.json`。
- `voxel_color_consistency.json`、`sharpness_report.json`、`frame_roi_counts_corrected.csv`。
- `bright_crossframe03`：同批逐帧 PCD 与节点日志。

## Final Evidence Gate
- **Evidence Sources**: 实际落盘 PCD、同批 rectified 图像、完整相机位姿、节点日志、离线统计 JSON。
- **progress_status**: complete
- **Conclusions**: F1 CONFIRMED（小幅、随帧变化的投影/位姿不一致）；F2 CONFIRMED（多帧扩散填孔）；F3 REJECTED AS SOLE CAUSE；F4 REJECTED。
