# FAST-LIVO2 离线 LIVO 建图与 VIO 重上色 - 实施计划

## 执行证据（2026-12-16）

- 完整第一遍：`/mnt/dataset/slam_data/output/livo_20261210_165159_full_livo_map_1216`，
  3559 tasks、22,355,811 点，header/顺序 ID/payload/文件长度校验通过，在线彩色 PCD 6,944,367 点。
- 完整第二遍：`/mnt/dataset/slam_data/output/livo_20261210_165159_full_recolor_photo_1216`，
  3559 tasks 全部处理，missing=30，colored=6,312,451、uncolored=16,043,360，守恒到 22,355,811。
  主 PCD 6,312,451 点、100,999,402 字节，有限 XYZ、alpha=255、文件长度和逐任务 saved 累加均通过。
  日志无 LIO 特征迭代、体素更新、VIO processFrame 或 IMU propagation。
- 曝光：reference=0.910350315；已解析的 3308 条逐任务 gain 均符合 frame/reference（日志精度容差），
  观测范围 0.8176–1.1481；增益仅在 BGR 插值后应用，不参与 z-buffer/遮挡。
- 旧 map raw=-1 兼容恢复：19 个任务中 9 个此前 saved=0 的任务恢复并追加 21,456 点；
  合并 PCD `all_raw_points_recovered.pcd` 共 6,333,907 点，原 PCD 前缀不变。
  438 位于 bag 录制空档仍无图；2477 投影/遮挡后 saved=0。
- 最终短窗 map：`fl2_short_final_map2_1216`，18 秒主动停止后正常 finalize，336 tasks、
  2,066,369 点、complete=1，所有有 image_time 的任务均有 raw；脚本 status=success(duration_test)。
- 脚本故障注入：截断 map 在相机参数就绪后以退出码 1 和 `[FATAL] truncated color task header` 中止；
  已有 run.status 拒绝覆盖返回 2；`full --duration` 参数歧义返回 2。
- 最终短窗曝光 A/B：`fl2_short_recolor_nophoto_1216` 与 `fl2_short_recolor_photo_1216` 均完成
  336 tasks、662,801 点；XYZ/alpha 逐点一致，逐任务 colored/occluded/saved 一致，RGB 符合 gain，
  最大量化误差 1 DN。默认 online 15 秒回归无 FATAL、无离线写入并正常保存。
- offset=-1 专项：`fl2_short_offset_map_1216` / `fl2_short_offset_recolor_1216` 完成 372 tasks；
  所有有效 raw 的历史选图均命中，11 个缺图均为第一遍本就未选图（raw/image_time=-1）。
- 整图跨帧选色实验：新增 `offline.recolor_mode=global`，5 cm 体素统一地图、同 raw 去重、
  每帧全地图候选投影、跨帧 best/mean。完整 map（20 m 颜色半径）得到 3,318,775 体素，
  1,512,184 个至少一次着色，304,363,090 次颜色观测，跳过 1,766 个重复图像任务；
  输出 best/mean 体素 PCD。另有全原始 XYZ 继承体素颜色的 best/mean 各 18,601,609 点。
  与原逐帧结果的 1,004,826 个着色体素相比，交集 728,350，global-only 783,834，
  task-only 276,476；共同体素旧-vs-best 通道差中位数 12、均值 26.2。
  局部放大发现 global best 在车侧/地面有红褐色错色，mean 会柔化纹理；
  因此该实验尚不能宣称优于 tasks，后续需法向/多视角颜色一致性评分。
- 像素方块问题：`VIOManager::getInterpolatedPixel()` 经源码和构造图像验证已是四邻域双线性，
  `world2cam()` 不取整，去畸变也使用 `INTER_LINEAR`。真正新增的问题是 global raw 导出为保留
  原始 XYZ，让同一 5 cm 体素的所有原始点继承同一 RGB，造成规则色块。
  已改为保存每体素最佳 task 指针和 gain，并在 `global_color_raw_best.pcd` 导出时对每个原始点
  使用该 task 的 Rcw/Pcw 重新浮点投影、逐点双线性采样。短窗 591,980 点中 589,019 个成功逐点
  重采样、2,961 个回退；含 >=3 点的 26,036 个体素中 99.46% 内部有多个 RGB，中位 6 种。
  raw_mean 暂不导出，避免再次用体素平均色产生方块。
  完整重跑 `livo_20261210_165159_full_global_bilinear_1216`：18,600,326 个 raw-best 点，
  18,566,620 个逐点双线性、33,706 个回退；PCD 长度/XYZ/alpha 校验通过。
  车辆区域抽样 10,000 个含 >=3 点的 voxel，86.53% 内部有多个 RGB，中位 25 种。
  对比图 `bilinear_detail_comparison.jpg`。双线性不恢复原图纹理，也不解决外参/位姿导致的错色。
- 5 mm mean：新增 `offline.mean_voxel_size=0.005`。5 cm 候选通过可见性后，其内部 5 mm 单元各自
  浮点投影、双线性采样并加权平均；XYZ 取单元首个原始点，不平均坐标。完整输出
  `livo_20261210_165159_full_mean5mm_1216/global_color_mean.pcd`：15,902,262 个有色单元、243 MB，
  文件长度/XYZ/alpha 通过。运行 RSS 峰值约 6 GB；missing=189，集中在 0–400 与 3400 附近。
  局部对比 `best_vs_mean5mm.jpg`：mean 更连续、减轻跳色，但边缘仍有错色且多视角平均会模糊。
  车辆起步段固定点的相邻 VIO 投影变化 p50=0.14 px、p95=0.54 px，未见明显位姿跳变；
  尚不能据此区分外参残差、时间偏移和遮挡/选帧误差。
- 尚未完成：补偿前后同场景主观质量评分。完整预览显示主体结构正常，但整体偏亮，
  不能宣称颜色质量 threshold>=4。

## Task 1: 记录 VIO 帧位姿、曝光和分段关联
- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 增加离线参数与 map bundle 输出目录；仅在 `livo_map/full` 开启详细记录。
  - 在 `handleVIO()` 成功 `processFrame()` 后记录图像时间、`new_frame_->T_f_w_`、VIO 后 `_state`、`inv_expo_time`、LIO 段时间和唯一帧序号。
  - 为每个 LIO 分段记录点批 ID、扫描头/结束时间、点序、世界 XYZ/intensity、LIO 位姿以及后续关联的 VIO 帧；确保 VIO-only 不重复记录点批。
  - 位姿/曝光先写可增量恢复的文本/二进制表，最终生成带版本和计数的 manifest。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-4, AC-7
- **Test Requirements**:
  - `rule` TR-1.1: 短窗口内每条成功 VIO 日志均对应一条帧记录，时间、四元数和曝光字段有限且可解析。
  - `rule` TR-1.2: 每批点只分配一个稳定 batch ID，VIO-only 发布不新增点批；点数总和等于 LIO 原始点缓存。
  - `rule` TR-1.3: 缺失 `new_frame_` 或 VIO 提前返回时不写伪位姿，并计入未关联图像。
- **Notes**: `T_f_w_` 是相机到 world 的变换；同时保存 VIO 后 IMU 状态用于审计，避免第二遍混淆两套位姿。

## Task 2: 固化可重复读取的几何与 map manifest
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 为点批/扫描实现带 magic、版本、记录长度、点数和 CRC 或等价长度校验的二进制缓存。
  - 保存外参 `Rcl/Pcl/extR/extT`、相机内参/畸变、时间偏移/scale、图像尺寸、配置标识、总点数和总帧数。
  - 保留现有 `all_raw_points.pcd`、`lidar_poses.txt` 行为；新增 bundle 不替代原始输出。
  - 结束时关闭文件并写 `manifest.json` 或等效文本；提供独立加载/校验函数供第二遍使用。
- **Acceptance Criteria Addressed**: AC-1, AC-4, AC-7
- **Test Requirements**:
  - `rule` TR-2.1: 独立脚本读取短/完整 map，所有 batch 点数、frame 关联和 manifest 一致。
  - `rule` TR-2.2: 错误版本、截断点记录、缺失 manifest 被拒绝；旧 map 目录不会被原地覆盖。
  - `rule` TR-2.3: 世界坐标转换只应用一次 `extT`，通过首段相机投影/已有 RGB 回读抽查验证。
- **Notes**: 若完整点缓存内存压力大，可在每批结束时追加写盘，而不是结束时再复制整个地图。

## Task 3: 第二遍按 VIO 记录重投影与遮挡
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 新增 `recolor` 阶段：加载 map、bag 图像和 VIO 帧表，不调用 `processImu/handleLIO/handleVIO`，不更新 EKF、VIO 地图或体素地图。
  - 将现有图像去畸变和取色核心抽成可复用函数；输入为点批、图像、`Rcw/Pcw`、曝光和时间，输出 RGB/alpha 与统计。
  - 按第一遍 batch-frame 关联选图/位姿；对无 VIO 关联但允许 LIO 着色的段，明确回退到记录的 LIO 位姿和时间窗图像，并标记 `source=lio_fallback`。
  - 复用 z-buffer、深度边缘、局部表面、ROI 和强度门控；相同 batch 不重复保存。
- **Acceptance Criteria Addressed**: AC-2, AC-4, AC-5, AC-6
- **Test Requirements**:
  - `rule` TR-3.1: 第二遍日志无 LIO 迭代/VIO `processFrame`，仅订阅/读取图像即可完成；相同输入的位姿来源计数与第一遍一致。
  - `rule` TR-3.2: 两次遮挡 A/B 的 batch ID、坐标、点序和帧关联完全一致，仅颜色/遮挡统计变化。
  - `rule` TR-3.3: 无图/超时/被遮挡/VIO-only 的计数守恒：输入点数=成功染色+未染色（保留全部模式），或输出点数=成功染色（仅彩色模式）。
  - `rubric` TR-3.4: 投影与遮挡质量；scale 1-5；1=明显错配/成片错色，3=主体可用但局部异常，5=边缘、地面、植被和车身自然一致；threshold >=4；证据为叠加图与 PCD 预览。
- **Notes**: 为减少对在线路径的风险，可让在线 `publish_frame_world` 继续做调度，只把纯计算部分抽函数；离线直接调用该核心。

## Task 4: 曝光/光度颜色补偿
- **Status**: `completed`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 从 VIO 帧表读取 `inv_expo_time`，确定序列参考值（默认中位数）并写入 manifest。
  - 实现可关闭的 `none/normalize` 颜色增益：默认 `gain=ref_inv_expo/frame_inv_expo`，对插值后的 BGR 同时缩放，限制在可配置范围并饱和裁剪。
  - 记录每帧原始/参考/增益和截断像素比例；无效/非有限/非正曝光时不应用增益并计入异常，不静默使用 0。
  - 保持 alpha 和遮挡判定不变；补偿发生在 RGB 插值之后、写入点云之前。
- **Acceptance Criteria Addressed**: AC-3, AC-5
- **Test Requirements**:
  - `rule` TR-4.1: 用固定像素和构造曝光值验证 `gain=1`、普通缩放、上下限、零/负曝光和 8-bit 裁剪；`gain=1` 与关闭输出逐位一致。
  - `rule` TR-4.2: 实际完整 bag 的曝光表全部可追溯到 VIO 帧；补偿开启/关闭只改变 RGB，不改变 xyz、alpha 状态和遮挡拒绝数。
  - `rubric` TR-4.3: 帧间曝光一致性；scale 1-5；1=闪烁/过曝更严重，3=有改善但局部异常，5=同材质相邻帧亮度更稳定且无明显异常偏色；threshold >=4；证据为同场景序列和增益统计。
- **Notes**: 不把无量纲 `inv_expo_time` 当真实曝光秒数，也不声称恢复饱和细节；若画面本身光照变化，不能全部归因于曝光。

## Task 5: 完整地图遮挡先验与分块索引
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 3
- **Description**:
  - 从第一遍 LIVO/LIO 世界点构建空间块索引，按相机位置、朝向和距离选择当前帧可能可见的块。
  - 将全局地图深度与当前 batch、近期 batch 合并，供 z-buffer/深度边缘/Delaunay 使用；全局点只参与遮挡，不取色或重复输出。
  - 提供 `offline.global_occlusion`、块大小、最大投影距离/点数等参数；关闭时回退现有近期窗口。
- **Acceptance Criteria Addressed**: AC-5, NFR-2
- **Test Requirements**:
  - `rule` TR-5.1: 每帧日志记录候选块/点数和投影耗时；完整序列无因每帧全量遍历导致的停滞，关闭/开启均可完成。
  - `rubric` TR-5.2: 远点误染与误杀控制；scale 1-5；1=大面积误杀或无改善，3=有误染/误杀但不影响主体，5=远处车身/背景错色减少且地面、树冠无成片误杀；threshold >=4；证据为 ROI 统计和叠加图。
- **Notes**: 第一遍地图可能有 VIO 修正后的坐标与历史 LIO 点坐标不一致；必须统一保存时的世界坐标，不能把不同位姿版本的点直接混用。

## Task 6: 运行入口、配置和文档
- **Status**: `completed`
- **Priority**: medium
- **Depends On**: Task 3, Task 4
- **Description**:
  - 新增 `run_fl2_offline.sh full|livo_map|recolor`，参数包括 bag、config、camera、out、map-dir、start/end（可选）和额外 override。
  - 使用独立输出目录和 `Log` 软链接；保存配置/相机副本、run.status、app/play 日志和最终 manifest。
  - 新增离线示例配置或 YAML 参数片段，保持现有 `expcorr` 默认不做光度补偿，除非用户明确启用。
  - 在现有回放文档补充两阶段命令、产物字段和曝光模型限制。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-7
- **Test Requirements**:
  - `rule` TR-6.1: `full` 完成第一遍和第二遍；`recolor --map-dir` 可独立运行且不修改 map 目录。
  - `rule` TR-6.2: 参数缺失返回用法/非零；输出目录已存在时不删除旧 PCD。
- **Notes**: 第一版可继续使用 `ros2 bag play`，但脚本必须等播放器正常结束和日志稳定，不能因 354 秒空档提前 kill。

## Task 7: 完整 bag 验证、在线回归与独立审查
- **Status**: `in_progress`（功能/数据完整性验证已完成；主观颜色质量评分未关闭）
- **Priority**: high
- **Depends On**: Task 4, Task 5, Task 6
- **Description**:
  - Release 编译后先跑短窗口，再跑完整 `20261210_165159`；保留每阶段独立输出。
  - 核对第一遍 VIO 帧数、曝光范围、点批/点数、最终 PCD；第二遍核对关联率、回退率、遮挡计数、光度增益和输出完整性。
  - 对比补偿前后、全局遮挡开关、在线版本的 ROI 远点白染、亮度稳定性和全图预览。
  - 完成独立只读代码审查； actionable findings 回流为修复任务后再验收。
- **Acceptance Criteria Addressed**: AC-1, AC-2, AC-3, AC-4, AC-5, AC-6, AC-7
- **Test Requirements**:
  - `rule` TR-7.1: 完整 bag 到末帧并正常保存，所有 manifest/PCD/位姿/曝光表校验通过。
  - `rule` TR-7.2: online 默认短回放与当前行为一致；故障注入均非零退出且无完成标记。
  - `rule` TR-7.3: 第二遍不重跑 VIO，重复 A/B 的位姿/曝光/坐标一致。
  - `rubric` TR-7.4: 最终颜色和曝光质量；scale 1-5；threshold >=4；证据为预览、ROI 和亮度对比。
