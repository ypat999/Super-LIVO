# 独立审查记录

## Review Cycle 1

- **审查方式**: 独立 general-purpose 只读审查，未修改代码；随后由实现者核对源码。
- **范围**: `git diff`、新增 `offline_color_map.*`、在线记录/第二遍分支、PCD 保存路径。
- **结果**: `fail`（存在 2 个高优先级正确性问题及若干边界问题）。

### Findings

1. **High / 已修复**: 末尾点批补录依赖 `pcd_save_en && pcd_save_interval<0`，关闭 PCD 时会漏录。
   - 修复: 只要 `color_map_writer_` 存在且 `pcl_wait_pub` 非空，结束时即记录。
2. **High / 已修复**: 光度增益 initially 使用 `reference/frame`，与 VIO `inv_expo * I` 方向相反。
   - 证据: `src/vio.cpp` 光度残差为 `state->inv_expo_time * cur_value - ...`。
   - 修复: 改为 `frame_expo/reference_expo`，并更新 README 和测试公式预期。
3. **Medium / 已修复**: `pub_scan_num>1` 时第二遍可能跳过投影但仍推进任务。
   - 修复: recolor 下投影抽帧门强制为 1。
4. **Medium / 已修复**: 非零 `color_image_frame_offset` 时记录的 raw stamp 可能对应原图而非实际选中图；`color_pose_at_image_time` 的位姿来源未标记。
   - 修复: 偏移模式按最终 `selected_image_time` 反查 raw；插值位姿任务标记 `source=2`，回放按 VIO 分支使用已记录位姿。
5. **Medium / 暂不扩大范围**: 周期 PCD 与 intensity sidecar 的既有分片/尾部处理不完整。
   - 当前验收配置为 `pcd_save_interval=-1`、`save_color_intensity=false`，本功能不改变该路径；记录为后续独立问题，避免混入本次重构。

### 已核实无问题项

- 二进制任务头实际偏移、顺序 ID、payload 长度和文件边界检查未发现可证实溢出。
- `Rcw/Pcw` 按行保存，读回使用 `Eigen::RowMajor`；相机中心公式正确。
- 默认 `pub_scan_num=1`、`color_image_frame_offset=0`、`pcd_save_interval=-1` 下，审查未发现在线行为变化或点云重复。
- 单线程 spin 模型下未证实新的数据竞争。

### 验证证据

- Release 编译通过。
- 15 秒 map: 243 tasks / 1,525,638 points，顺序 ID 与文件长度一致。
- 第二遍: 243 tasks 完成，仅首段 1 个无时间戳任务缺图；无 LIO/VIO 处理日志。
- 全点 A/B: 两次均为 1,525,638 点，XYZ 与 alpha 完全一致；仅 RGB 改变。
- 完整第一遍: 3559 tasks / 22,355,811 points；在线 PCD 6,944,367 点；曝光范围有效。

## Review Cycle 2

- **结果**: 初查无 P0，但发现 offset raw、短窗脚本等待、缺图状态和异常 finalize 问题。
- **修复与复核**:
  1. `ColorImageSample` 直接保存 raw；VIO、队列候选和上一张回退图在选择处传播 raw，不再事后依赖已消费队列。
  2. `livo_map --duration` 不再误入 recolor done 等待分支；播放进程被回收。
  3. summary 增加状态；脚本区分 success / completed_with_missing_images / failed，并传播 app/play 异常。
  4. writer 异常析构在未显式成功关闭时写 complete=0；重复 close 不重复 finalize。
  5. 增加 play.done 标记，避免播放结束后为不可能到达的图像逐任务等待固定超时。
  6. 离线 PCD、降采样 PCD、强度 PCD 和 intensity sidecar 写失败均显式报错。
- **复核结论**: 无 P0；确认筛选后 cursor 完整条件、原始 ID 和单次运行无重复任务。
  对定向恢复的“全部 19 任务直接并入”提出重复风险，随后改为按主日志逐任务 saved 区段，
  只合并主运行 saved=0 且恢复 saved>0 的 9 段。

## Review Cycle 3 / 最终验证

- Release 构建和 `git diff --check`、`bash -n` 通过。
- 截断 map 返回 1；已有目录拒绝覆盖返回 2；`full --duration` 拒绝执行返回 2。
- 18 秒短窗 LIVO map 在 SIGINT 后曾因 ROS context 失效中断；随后离线模式跳过非必要 ROS 发布，
  重测 336 tasks / 2,066,369 points 正常 finalize，app_rc=0。
- online 默认 15 秒回归：LIO/VIO 执行、无 offline map 写入、无 FATAL、PCD 保存、app_rc=0。
- 曝光 A/B：336 tasks 全部完成，662,801 点 XYZ/alpha 逐点一致，逐任务 colored/occluded/saved 一致；
  RGB 按 gain 改变，最大误差 1 DN。
- offset=-1：第一遍发生实际 100 ms 历史选图，372 tasks 中所有有效 image_time 均有 raw；
  第二遍完成后所有 raw>0 任务均命中，11 个缺图均为第一遍本就未选图的任务。
- **未关闭的质量项**: 全图预览偏亮，未完成补偿前后同场景主观评分；因此不声称 TR-4.3/TR-7.4 达到 threshold>=4。
