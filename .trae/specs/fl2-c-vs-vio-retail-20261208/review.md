# FL2 LIO × C 与 FL2 VIO 差距归因及参数验证 - Independent Review

- [x] CP-R1: 实验可复现性与运行有效性
  - **Type**: `rule`
  - **Covers**: AC-1, TR-1.1, TR-1.2, TR-2.1, TR-2.2, TR-4.1
  - **Evidence**: R1 抽查 manifest/summary/TUM/PCD；无效 domain、IMU 回退和
    零 processed 的 VIO 均保留并排除出效果比较。R1 后增加
    `host_trajectory_implausible` 与 `vio_blocked` 标记，cyc2 已为 invalid。

- [x] CP-R2: 分层差距证据与参数矩阵完整性
  - **Type**: `rule`
  - **Covers**: AC-2, AC-3, TR-3.1, TR-4.2
  - **Evidence**: base2 全链路对账；base 外 7 个健康单变量组；长复核与 VIO
    cyc4 完成；CTest 3/3 与 B 测试失败均如实记录。

- [x] CP-U1: 归因和改进路线的证据完整性
  - **Type**: `rubric`
  - **Covers**: AC-4, TR-3.2, TR-5.1, TR-5.2
  - **Scale**: 1–5
  - **Anchors**: 1 = 只比较 applied/PCD 数量并猜测；3 = 有分层计数和单变量对照但缺后段/架构边界；5 = 时间/深度/残差/信息/轨迹可对账，含独立后段、失败组、PCD 限制和按证据排序的路线。
  - **Pass Threshold**: >= 4
  - **Evidence**: 独立评审给 4/5；R1 指出的 trace/debug 行数、B 断言描述和
    funnel 中位数口径已修正，未改变实验结论。

## Review History

### Review R1
- **Result**: `pass`
- **Evidence**: 独立只读 reviewer 核对 spec/tasks/README 与五组原始产物，
  结论 `pass`，CP-R1/CP-R2/CP-U1 均 4/5。四项审计意见已处理：
  README 区分 factor_trace 20 行与 debug 19 行；B 失败只描述复合断言；
  funnel 改用 numpy 线性插值中位数；VIO 零处理/异常轨迹单独标 blocked。
- **Findings**: 无剩余 actionable finding。advisory：当前工作树源码晚于实际
  二进制，后续若继续实现改进，必须重新构建并记录新 hash。
