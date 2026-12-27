# FL2 C（VIO→host-ray 因子）+ LIO 深度 / VIO 匹配：遗留问题与待测点（交 D 方案 agent 统一处理）

> 范围：C 快照有界重试、校验后的 LIO 米制深度接入、VIO 图像/LIO 匹配、跨 KF landmark 审计与同窗口单变量实验。
> 本文只列**已证实事实 + 当前半成品状态 + 未决问题 + 必须补的测试**，不含未验证结论。
> 规格目录：`/home/ywj/git/Super-LIVO/.trae/specs/fl2-c-vio-improvements-20261208/`（`spec.md` / `tasks.md` / `review.md`）
> 运行输出根：`/home/ywj/slam_data/output/fl2_c_vio_improvements_20261208/`
> 复现脚本：`tools/build_fl2.sh`、`tools/build_vfa.sh`、`tools/run_retry_clean_env.sh`、`tools/run_group.sh`、`tools/analyze_improvements.py`

---

## 0. 一句话现状

Review R1 判定 **fail**，5 项 actionable 发现已转为 `tasks.md` 的 **Issue I-1~I-5（全部 pending）**。
为闭环 I-1/I-2/I-3，`visual_factor_adapters` 源码已被**部分改写但当前不可编译**，
且 I-4、I-5 尚未开始。**D agent 首要任务：先把源码树恢复成可编译的一致状态，再按 I-1~I-5 完整修复 + 回归，最后重算七组 comparison 并发起全新只读 Review R2。**

---

## 1. ⚠️ 当前代码半成品状态（必须优先处理，否则编译失败）

下列状态为本次交接前的**实际磁盘内容**（已逐行核对），并非设计意图。

### `snapshot_retry.hpp`（已改完，自洽）
- 新增 `enum FinishResult { kScheduled, kCompleted, kExpired, kDuplicate, kReset }`。
- `Terminal` 增加 `bool scheduled{false};`；`Counters` 增加 `uint64_t first_attempts{0};`。
- `Claimed` struct 上移到方法声明前；新增 `beginFirstAttempt()`、`isCurrentGeneration()`、`generation()`。
- 头文件本身可编译。

### `snapshot_retry.cpp`（改完但有 1 处未落地）
- ✅ `beginFirstAttempt()` 已实现（L79–100）：登记首发、写 `seen_`+`in_flight_`、`attempts=0`、`++first_attempts`。
- ✅ `completeProcessing()` kNotReady 重入队路径已改为重排后 `++scheduled` 并追加 `FinishResult::kScheduled` 事件（`scheduled=true`，L184–187）。
- ❌ **未落地（上次 Edit 因缩进不匹配失败）**：`terminal()` 仍返回 `generation_` 而非 `entry.generation`。
  位置 L21–22，实际文本为 2 空格缩进：
  ```
    return Terminal{entry.key, result, entry.attempts, pending_.size(),
                    generation_};
  ```
  应把尾行改为 `entry.generation};`，否则过期/淘汰事件会带上“当前”而非“入队时”的 generation，与 I-1 的代际隔离相违。
- 注：`schedule()` 仍把 `entry.attempts = 1`（L71，注释“onSnapshot 首发已发生”）。若改用 `beginFirstAttempt` 首发协议，需重新核对首发与重入队的 attempts 语义，避免 +1 偏移。

### `c_factor_exporter.cpp`（不可编译，多处未完成）
- ❌ **L787 使用 `std::unique_lock<std::mutex> publish_lock(publish_mutex_);`，但成员未声明**（成员区 L922–940 只有 `history_mutex_`，无 `publish_mutex_`）→ 直接编译失败。必须在类内加 `std::mutex publish_mutex_;`。
- ✅ `processSnapshot(snapshot, const SnapshotClaimed* claim=nullptr)`：`is_retry = claim && claim->attempts>0`；开头 history 锁内做 `claim->generation` 代际校验（不匹配 `return kStaleGeneration`）；发布段改为 `publish_mutex_` 下 publish、`unlock()` 后再 `traceExport(...)`（L785–813）。**逻辑方向正确但依赖上面缺失的 `publish_mutex_`。**
- ❌ **`onSnapshot()`（L816–879）仍是旧“预检 schedule + 事后 schedule”逻辑，未改用 `beginFirstAttempt` + 统一 `completeProcessing`**：历史 ready 时直接调 `processSnapshot(snapshot)`（claim=nullptr），not-ready 再二次 `schedule()`。→ **I-1（F1）在 exporter 端尚未闭环**，重复回调仍可在首发与排队之间绕过 in-flight/seen 协议。
- ❌ **`recordRetryEvents()` 的 switch（L514–519）缺 `kScheduled` 分支**：当 `completeProcessing` 产生的 kScheduled 终态流入时 `name` 保持 nullptr → `traceRetry(event, nullptr,...)` 错误/崩溃。必须补 `case kScheduled: name="scheduled"; break;`。
- ❌ **frame_sub reset 路径（L342–373）只在 `history_mutex_` 内 `retry_queue_->reset()` + `retry_snapshots_.clear()`，未先取 `publish_mutex_`**：与发布段约定的“publish_mutex_ → history_mutex_”锁序不一致，reset 仍可能与“校验后、发布前”窗口交错。→ **I-3 未完成**（注释 L785–786 声称的“同一锁序”尚未在 reset 处落实）。
- ❌ **`retry_snapshots_` 载荷不随 expire/evict 释放**：`expire()`（L827、L887）、`schedule()` 内容量淘汰、`completeProcessing()` 重排淘汰都只更新队列，**没有从 `retry_snapshots_` map 擦除对应 payload**。仅 `processRetryBatch` 处理完 claim 后才 `erase(claim.key)`（L913）。→ **I-2 完全未实现**，capacity=8 不能约束真实缓存内存。
- ❌ **`queryExternalMetricDepth()` L621 仍用 `options.image_width = llround(cx_*2.0)`**（image_height 同理用 `cy_*2.0`）→ **I-4 未修**。

### 已完成并验证（保留，勿回退）
- `depth_service.hpp::selectInitHostPose`：新增“精确端点接受”（`upper->first == target_stamp` → valid、`used_latest=false`），避免把恰好命中最新位姿误判为需 latest-host。已编译 + split 3/3 通过（最终 hash `074a92ca…`）。
- `fast_livo_split/tests/test_depth_service.cpp`：新增 exact-first / exact-latest / 单条历史精确端点断言，3/3 通过（hash `9239c17f…`）。
- trace 侧 `host_stamp` 修正与 rho 口径（见 §4）已落地。
- 版本证据：`logs/final_postreview_source_binary.sha256`（post-experiment hash 索引）、`logs/final_source_binary_pre_logfix.sha256`。

---

## 2. 未决问题（按 Review R1 发现映射，逐项须带证据修复）

### I-1（high，源自 F1）首发 / 排队 / claim / reset 竞态
- 现象：`onSnapshot()` 在历史已 ready 时绕过队列 seen/in-flight；已排队 key 的重复回调可能直接首发，旧 claim 随后再次发布；not-ready 后 generation 校验与重新 schedule 之间若发生 reset，旧 key 可能进入新 generation。
- 修法方向：把**首发**改为先 `beginFirstAttempt()` 领取 claim（拿到 nullopt 即视为 duplicate/invalid），随后**统一**用 `completeProcessing(claim, result, now)` 收敛到同一 key/generation 协议；reset 推进 generation 后旧 claim 必须走 `kStaleGeneration`。
- TR-I-1.1（rule）：回归覆盖 queued→history ready→重复 callback、published/failed/expired 后重复 callback、claimed 时重复 callback，以及 reset 与重新入队交错；同一 generation 的同一 key **最多进入一次发布**。
- TR-I-1.2（rule）：新 generation 不接受旧 claim/旧快照；reset 后同一物理 key 若确为新快照，必须经明确的新 generation 路径处理，不复用旧 claim。

### I-2（medium，源自 F2）所有重试终态同步释放快照载荷
- 现象：`retry_snapshots_` 在 expire / 容量 eviction / terminal 后未擦除，capacity=8 不能约束实际缓存内存。
- TR-I-2.1（rule）：expired、evicted、published、metric/failed、stale、reset 所有路径均删除对应 payload；连续超过容量的过期/重复输入后，payload 数量与 queue/in-flight/terminal 状态保持有界且可核对。
- TR-I-2.2（rule）：missing claimed payload 必须终止并释放 claim，不得滞留；相应计数与 trace 不重复。
- 修法方向：让 `recordRetryEvents`（或终态处理）在收到 `kCompleted/kExpired/kReset` 时同步 `retry_snapshots_.erase(key)`；淘汰事件（schedule/expire 内）需带回被淘汰 key 以便擦除 payload。

### I-3（medium，源自 F3）把 ROS publish 与 trace I/O 移出 history 锁
- 现象：原 `processSnapshot()` 在 `history_mutex_` 内 `publish()` 并做 export trace I/O，阻塞 LIO history/reset（违 NFR-3 / TR-2.2）。
- 修法方向：确立**两锁顺序 `publish_mutex_ → history_mutex_`**；发布段锁内只做代际校验与不可变发布准备，锁外 publish + trace；reset 必须**同样先取 `publish_mutex_` 再取 `history_mutex_`**（当前 reset 只持 history_mutex_，需补）。
- TR-I-3.1（rule）：锁内不再调用 ROS publish、ofstream 写入/flush 或点云深度搜索；代码审查 + 并发测试证明 reset 不会与“校验后、发布前”交错产生旧 generation 发布。
- TR-I-3.2（rule）：慢发布/阻塞 trace 不阻止 history 更新；同 key 仍最多发布一次，published 计数与 retry trace 对账正确。

### I-4（medium，源自 F4）从真实标定传递 scaled 图像宽高
- 现象：用 `llround(cx*2)`、`llround(cy*2)` 推断边界 ≈ **627×523**，实际 scaled 图像为 **640×512**；u≥627 的合法像素在点云搜索前被误拒。depth90b 中审查者识别 **114 次**此类 `no_projection_hit`。
- 修法方向：从 C 实际图像/标定（`super_livo_visual.scale=0.5` 后的 width/height）或现有 D 相机参数取得真实 scaled 宽高；未知时**不得用主点猜测并悄悄缩小合法范围**，应安全回退并记原因。
- TR-I-4.1（rule）：用 **640×512、cx≈313.5、cy≈261.5** 夹具验证 u=639、v=511 等边缘合法查询不被错误宽度拒绝；越界像素仍拒绝，K/scale 不重复缩放。
- TR-I-4.2（rule）：参数/manifest 记录实际 scaled width/height 来源；缺失 dimension 时安全回退且明确原因，不能伪造图像边界。

### I-5（low，源自 F5）健康汇总文件名、VIO 跳变与总数笔误
- 现象：`tools/analyze_improvements.py`（约 L310–313）读取不存在的 `visual_post.tum`、`vio_odom.tum`；实际文件名为 **`post_visual.tum`、`vio_post.tum`** → comparison 漏掉 post/VIO 健康数据。Task 4 的“D 侧 33,266 条完成记录”应为 **33,306**。
- TR-I-5.1（rule）：重算七组 comparison，确保 pre_visual、post_visual、VIO TUM（文件存在时）均有行数、覆盖、速度和 >1 m 跳变；缺失文件保留 null，不能默认为健康 0。
- TR-I-5.2（rule）：更正 tasks/README 中受影响数字，独立核对 D 成功 **1,637** 与 C valid **1,636** 的 **1 次 stereo-range（metric_rejected=1）**差异；保留 VIO 两组各 **3 个 >1 m 相邻位移**，不作精度推断。

---

## 3. 必须补的测试 / 验证清单

代码层（`visual_factor_adapters` + `fast_livo_split`）：
- [ ] `test_snapshot_retry.cpp` 现仅 5 组（catch-up/expiry/capacity/reset/invalid），**未覆盖 I-1 新回归**：
      补 `beginFirstAttempt`→重复 callback→`completeProcessing` 的代际/去重矩阵；补 reset 与重入队交错；补 kScheduled 终态事件断言。
- [ ] I-2：连续 >capacity 的过期/重复输入后，断言 `retry_snapshots_.size()` 有界且与 queue/in-flight/terminal 对账。
- [ ] I-3：构造并发（发布持 publish_mutex_ 慢、reset 抢锁）验证不产生旧 generation 发布、history 不被阻塞。
- [ ] I-4：新增 640×512 边缘像素（u=639、v=511）夹具，断言合法深度查询不被错误 width 拒绝；越界仍拒；无重复缩放。
- [ ] 编译前置：先声明 `publish_mutex_`、补 `recordRetryEvents` 的 kScheduled case、落地 `terminal()` 的 `entry.generation`，否则整个包无法构建。

实验层（串行、独立 domain，**有效域 216；218 已耗尽 participant index**；新 run 目录，每次只改一个变量）：
- [ ] I-1~I-4 修好后，重跑 C 重试端到端组，核对 published/retry_published/scheduled/expired/duplicate 计数与 trace 对账。
- [ ] 重算七组 comparison（见 §5 路径），补上 post_visual/vio_post 健康列。
- [ ] 保持 base90c 不作为配对基线的既有结论；depth90b 全局收益不宣称。

复跑命令：
- 只构建相关 target（**全量 colcon 会被他人半成品阻断**）：`bash tools/build_vfa.sh`、`bash tools/build_fl2.sh`。
- retry 单测在干净环境跑：`bash tools/run_retry_clean_env.sh`
  （此前共享环境 CTest 报 `undefined symbol: ...completeProcessing...` 是旧 `libvisual_factor_adapters.so` 抢占 `LD_LIBRARY_PATH` 所致，非实现缺失；干净环境独立程序 + CTest 均 rc=0）。
- 汇总：`python3 tools/analyze_improvements.py`（路径需覆盖 §5 七组）。

---

## 4. 关键数据 / 接口备忘

- 有效 DDS 域：**216**（218 已耗尽 participant index）。CPU 绑定 4–7，低并行编译。
- rho 口径：C 端为 `rho = bearing.z() / z`（**不是 1/z**）；landmark trace 同时导出 `1/rho` 便于核对。
- C 外部深度接入约束：**仅在 `stage_ == kVio`、尺度对齐后**使用 LIO 米制深度；C 世界系与 LIO 世界系**不得混用**。
- `selectInitHostPose`：历史内 bracket 或“略新于最新已收位姿且 ≤ max_age_”的 latest-host（**不外推**）；已支持精确端点接受。
- 深度查询默认：scale=0.5、像素半径 2、scan 新鲜度 0.20 s；失败回退原 `searchDepth()`。
- VIO 匹配阈值：5 ms exact；完整严格递增 bracket；`max_gap_ = 0.25`；scan reuse（age≤0.10 s、dp≤0.10 m、dr≤0.02 rad、每 scan sequence 最多捐赠一次、makePoints>10 才标 used）。
- SnapshotRetryQueue 默认：capacity 8 / max_wait 1.0 s / max_attempts 12 / terminal 去重窗口 256 / 50 ms timer 每批 2 个 / generation 随 reset 推进。
- 相机内参（scaled 前）：`fx=646.78472 fy=646.65775 cx=313.456795 cy=261.399612`；scale=0.5 → 期望 scaled 图像 **640×512**（I-4 的关键夹具值）。
- 版本混淆警告（README 已记录）：exporter `57c775c9…`、LIO `7e0fbd99…` **未用于保存回放**；最终重建拾取了并发 LIO 改动（`63391a… → 7e0fbd99…`）。修复后须重算并更新 `logs/final_postreview_source_binary.sha256`。

---

## 5. 七组终算 comparison 输入（用于重算）

- 结果文件：`/home/ywj/slam_data/output/fl2_c_vio_improvements_20261208/comparison_improvements.json` / `.csv`（当前为旧文件名口径，缺 post/VIO 列，须按 I-5 重算）。
- 分项合计校验基准：**33,306**（勿再用 33,266）。
- D 成功 1,637 vs C valid 1,636 的 1 次差异 = stereo-range `metric_rejected=1`，**属正常、非 bug**。

---

## 6. 禁止项（硬约束）

- 不 `git commit / stage / revert`；**不回退、不覆盖其他 agent 的改动**；不删他人半成品源码。
- 不覆盖旧 run 目录，实验一律写新 run。
- 禁止全局 `pkill`；保留 PID **1981717** 与其他 agent 进程，只清理本轮进程组。
- 无 ground truth **不做 ATE / 精度排名**；不把 published/applied、轨迹长度当精度。
- **不得放宽**深度/光度/重投影/新鲜度/协方差门限。
- C 外部深度只在 `stage_ == kVio` 尺度对齐后使用；C 与 LIO 世界系不混用；rho = `bearing.z()/z`。
- 修复完成后须由**全新只读审查者**跑 Review R2（`spec.md`/`tasks.md`/`review.md` + 本文件 + 复跑命令 + 实现证据），Review 为最终关口；不得以实现者自检替代。

---

## 7. 关于本会话未完成的中间编辑

本会话在 `snapshot_retry.hpp` / `snapshot_retry.cpp` / `c_factor_exporter.cpp` 留下了 §1 所列的**半成品、不可编译**改动（I-1/I-2/I-3 只推进了一半）。
这些改动**未被回退**（遵守“不 revert”约束）。请 D agent 自行决定：
- 要么在此基础上**补齐**（声明 `publish_mutex_`、重写 `onSnapshot` 用 `beginFirstAttempt`、reset 换锁序、终态释放 payload、补 kScheduled case、落地 `terminal()` generation、修 I-4/I-5）；
- 要么把这三个文件**回退到可编译基线**后再按 I-1~I-5 重做。
无论哪种，最终都应使 `build_vfa.sh` / `build_fl2.sh` 通过且 `run_retry_clean_env.sh` rc=0。
