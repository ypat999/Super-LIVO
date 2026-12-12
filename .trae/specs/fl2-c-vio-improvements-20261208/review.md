# FL2 C 导出、VIO 匹配与 C 深度初始化改进 - 独立审查

- [ ] CP-R1: 版本、隔离构建与回归证据可审计；已知无关失败未被隐藏或改写。
  - **Type**: `rule`
  - **Covers**: AC-1；TR-1.1、TR-1.2、TR-1.3；TR-7.2 的测试/进程/输出隔离部分
  - **Evidence**: R1 pass；manifest 版本链、C 5/5、split 3/3、retry 干净环境通过及已知 B/C 失败均已核对。

- [ ] CP-R2: C 快照重试有界、去重、可过期、随 reset 失效，且锁与发布生命周期安全。
  - **Type**: `rule`
  - **Covers**: AC-2；TR-2.1、TR-2.2、TR-2.3
  - **Evidence**: R1 **fail**：F1 排队/重复/reset 可绕过终态去重；F2 过期/淘汰后 payload map 不释放；F3 发布和 trace I/O 仍在 history 锁内。见 Issue I-1/I-2/I-3。

- [ ] CP-R3: VIO 匹配根因证据充分，插值/scan 复用边界、sequence 所有权和并发安全符合规格；负结果未被包装成精度改善。
  - **Type**: `rule`
  - **Covers**: AC-3；TR-3.1、TR-3.2、TR-3.3
  - **Evidence**: R1 pass；边界、sequence 所有权、锁内 FrameData 复制和负结果声明通过独立审查。

- [ ] CP-R4: 外部 LIO 深度仅在 kVio 后参与普通 ref0 初始化；坐标、像素尺度、外参链、时效、回退和原光度门控正确。
  - **Type**: `rule`
  - **Evidence**: R1 **fail**：坐标、外参、kVio/ref0 和光度门控正确；F4 图像宽高由 `2*cx/2*cy` 推断，实际 640×512 被推成约 627×523，边缘合法投影被误拒（depth90b 中 114 次）。见 Issue I-4。

- [ ] CP-U1: 跨 KF landmark 审计能按 host 年龄、scale/depth、obs、rho 和失败原因解释瓶颈，并诚实标注 rebuild 证据缺口。
  - **Type**: `rubric`
  - **Covers**: AC-5；TR-5.1、TR-5.2、TR-5.3
  - **Scale**: 1–5
  - **Anchors**: 1 = 只有失败总数或猜测；3 = 有 host/rho/obs 分层但未关联深度来源或 rebuild；5 = 完整覆盖 host 年龄、深度来源、obs 寿命、失败原因、rebuild 前后，并区分已修复/未证实/未解决。
  - **Pass Threshold**: >= 4
  - **Evidence**: R1 pass，独立评分 **4/5**；分层、调用链和 rebuild 证据缺口真实。

- [ ] CP-R5: 同窗口实验的配置/hash/覆盖可核对，comparison 可重算；三组机制运行、无效组、受限 depth 对照和无 ATE 结论均如实记录。
  - **Type**: `rule`
  - **Evidence**: R1 **fail**：关键计数、版本和限制基本真实；F5 分析器读取不存在的 `visual_post.tum`/`vio_odom.tum`，漏掉实际 `post_visual.tum`/`vio_post.tum` 健康字段，且 Task 4 有 33,266 总数笔误。见 Issue I-5。VIO 两组各有 3 个 >1 m 相邻位移，必须如实保留，不作精度推断。

- [ ] CP-U2: 交付具备可执行命令、参数、默认值、回退、正负结果、版本限制和剩余瓶颈。
  - **Type**: `rubric`
  - **Covers**: TR-7.3；AC-6 的交付完整性部分
  - **Scale**: 1–5
  - **Anchors**: 1 = 只有代码或泛化建议；3 = 有测试和结果但回退/限制不全；5 = 代码、测试、命令、参数、正负结果、回退、剩余瓶颈和审查证据完整。
  - **Pass Threshold**: >= 4
  - **Evidence**: R1 pass，独立评分 **4/5**；命令、参数、回退和限制完整，但 F5 的健康汇总/总数需更正后才能最终通过。

## Review History

### Review R1

- **Result**: `fail`
- **Evidence**: 全新只读审查者独立读取代码、原始 CSV/TUM、manifest 和测试日志。CP-R1/R3 pass；CP-U1 4/5、CP-U2 4/5；CP-R2/R4/R5 fail。无 blocked 检查。
- **Findings**:
  - F1 `actionable/high`：排队 key 重复回调可绕过 seen 直接首发；reset 与重新入队存在 generation 竞态。→ Issue I-1。
  - F2 `actionable/medium`：expire/eviction 不删除 `retry_snapshots_`，容量 8 不约束载荷内存。→ Issue I-2。
  - F3 `actionable/medium`：ROS publish 与 export trace I/O 仍在 history 锁内。→ Issue I-3。
  - F4 `actionable/medium`：以 `2cx/2cy` 推断 scaled 图像尺寸，640×512 被错误缩窄；depth90b 识别 114 次相关边缘 miss。→ Issue I-4。
  - F5 `actionable/low`：分析器 TUM 文件名错误，漏 post/VIO 健康字段；Task 4 总数 33,266 笔误。→ Issue I-5。
- **Verified positives**: 坐标 `rho=bearing.z/z`、外参链、kVio/ref0 门控、原光度检查、VIO scan 所有权、版本 hash 和主要机制计数通过审查。VIO 两组各有 3 个 >1 m 相邻位移，已要求最终 comparison 如实保留，不能据此作精度结论。
