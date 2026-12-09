# FL2 拆分版与原版严格处理等价 - 实施计划

> 执行原则：先冻结参考实现和输入序列，再逐层对账；先纯 LIO，后 VIO 输入、更新、视觉地图与回写。任何一层未通过，不用下一层或轨迹 ATE 掩盖。每个任务完成后记录命令、ELF/源码哈希、首个失配序号和证据路径。一次只推进一个 ready 项，不并行修改同一共享文件。

## 已确认的初步机制矩阵

| 机制 | 当前事实 | parity 要求 |
|---|---|---|
| 构建基线 | D 指向旧 install 头文件；`FAST_LIVO_HAS_IMAGE_STATE_HOOK` 未定义；native_ws 与 third_party 有 hook | 同一冻结源码、匹配头/库/ELF 和数值编译选项 |
| 图像输入 | 原生 LIO-only 与 D 均收时间戳；完整原生 VIO 收真实图像，D 的 LIO/VIO 分属两条订阅链路 | 按模式复用相同过滤/入队逻辑；完整 VIO 使用同一同步包中的图像并锁步 |
| 调度 | 共用 `sync_packages`，但 ROS 回调到达和处理耗时会改变队列状态；D VIO 异步查历史帧 | 确定性输入、禁止丢帧/重排、VIO 完成前不推进下一相关包 |
| IMU/Guard/LIO | 主体共享，但缺少逐包对账，现有 725/901 行差未定位 | 对每个 sequence 的窗口、Guard、传播、迭代、状态、协方差和地图更新取证 |
| VIO 输入 | D 重建位姿/点云，缺少完整 `_pv_list`、体素八叉树查询上下文及共享视觉地图 | 无损传递或按需证明等价的查询；禁止历史插值和代理替代 |
| VIO 后状态 | D 在自己的 mapper/VIOManager 中更新，结果不回写 LIO；原版本地更新共享 `_state` 和协方差 | 完整结果回写，并恢复 TD/latest-EKF/视觉地图等全部后续依赖 |
| 输出 | pre/post/vio 的 stamp、origin 和语义曾混用；异步缺失通过匹配掩盖 | 同 sequence/stamp/坐标系/字段直接比较，不做最近邻补齐 |

## Task 1: 冻结 FL2 参考源码、构建与配置契约

- **Status**: `completed`
- **Priority**: high
- **Depends On**: None
- **Description**:
  - 重新读取并记录 `third_party/FAST-LIVO2-ROS2`、D split、实验脚本和 launch 的当前哈希/差异；不回滚其他 Agent 修改。若目标文件在实施期间变化，暂停并重新核对所有权。
  - 在 `/home/ywj/slam_data/output/d_unified_abc_20261208/parity/` 下建立新的独立 native/split 构建目录，禁止继续混用 `solution_d_fastlivo2/ws/install/fast_livo` 旧头/库。
  - 从同一 FL2 源码构建 `fastlivo_mapping`、`fl2_lio_node`、`fl2_vio_node` 和诊断/测试目标；核对 `-O3 -march=native -mtune=native -funroll-loops`、`X86_ARCH`、`MP_EN/MP_PROC_NUM`、Eigen 分配宏及依赖。
  - 固定 Retail 参数、camera blackboard、外参、`img_time_offset`、Guard、QoS、bag 和 ROS 环境；区分 `vio_update_en=false` 的 LIVO 切包与 `ONLY_LIO`。
  - 保存实际 compile commands、链接库、ELF SHA-256 和解析后的参数；修复 hook 检测的包含路径，但不把“hook 出现”误当作完整 VIO parity。
- **Acceptance Criteria Addressed**: AC-1, AC-8
- **Test Requirements**:
  - `rule` TR-1.1: native、LIO、VIO 的 FL2 核心源码哈希和编译定义一致，实际 linked library 路径与 manifest 相符；无旧 install 头/库混用，无 `SOURCE_BINARY_MISMATCH`。
  - `rule` TR-1.2: 对同一配置生成逐键差异表，所有差异仅限节点名、话题 remap、锁步/诊断开关及已批准的拓扑项；任何算法、时间、Guard、外参或噪声差异均为零或有明确修复记录。
  - `rule` TR-1.3: 三个目标在 source ROS + 对应 install 环境后启动无链接错误，ELF 哈希写入 manifest。
- **Notes**: 当前 FL2 HEAD 为 `248c35c4…`，但工作树并非 clean，不能只记录 Git HEAD。2026-12-09 的 ABI 探针证明本主机不能使用原 `-march=native` 构建链接系统 PCL：Eigen 32 字节对齐与 PCL 16 字节 ABI 不兼容。后续 parity 统一使用 `parity/ws_generic`、`FL2_ENABLE_NATIVE_ARCH=OFF`、`FAST_LIVO_SPLIT_FL2_NATIVE_FLAGS=OFF`；开关默认 ON 以保留非 parity 原行为。所有旧 `parity/ws` 数值证据来自有崩溃风险的 native 构建，不与 generic ELF 混用。

## Task 2: 定义统一 sequence、状态摘要和逐包比较器

- **Status**: `completed`（初版；体素/视觉地图摘要与 odom 关联仍需在 Task 4/5 补齐）
- **Priority**: high
- **Depends On**: Task 1
- **Description**:
  - 在 `LIVMapper` 适配边界增加可关闭的 parity trace，覆盖 `recv`、图像过滤、`sync`、`guard`、`processImu`、`handleLIO`、`handleVIO`、`processFrame` 输入/返回、odom 和 recorder。
  - 为每个包记录 run-local sequence、原始输入时间戳、`lio_vio_flg`、`last_lio_update_time`、`lio_time/vio_time`、IMU 区间与数量、点数量、Guard 输入/结果和跳过原因。
  - 对 `StatesGroup` 全字段及 19×19 covariance 使用无损 double 快照；为 `_pv_list`、体素节点和视觉地图定义确定性摘要（数量、键、结构/层、关键字段及遍历顺序），同时保留必要的原始字段 diff。
  - 实现独立 Python 比较器：先按 sequence 和有效时间对齐，再比较集合与字段；首个失配即定位阶段，不做最近邻插值、不忽略多余/缺失包。
  - 统一 pre/post/vio 输出元数据中的 IMU/LiDAR origin、header stamp 和算法状态时刻。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4, AC-5, AC-8
- **Test Requirements**:
  - `rule` TR-2.1: 对同一状态序列化两次可无损往返，19×19 协方差和全部状态字段逐 double 相等；摘要对字段变化、节点增删和顺序变化至少能报告具体差异。
  - `rule` TR-2.2: 比较器在人工删除一条 sequence、修改一个时间戳和修改一个协方差元素时分别报告 `MISSING_SEQUENCE`、`TIME_MISMATCH`、`STATE_FIELD_MISMATCH`，且不会用相邻记录补齐。
  - `rule` TR-2.3: 关闭 trace 时除少量分支判断外不改变算法调用；trace 不修改状态、地图、随机源或图像数据。
- **Notes**: 摘要用于定位，不能替代关键字段的无损比较；浮点遍历顺序必须固定，不能用无序 map 的直接 hash 作为唯一证据。

## Task 3: 实现确定性逐包输入与背压控制

- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 2
- **Description**:
  - 在现有 runner 外增加 parity 专用投递模式，按 bag 原始顺序投递 LiDAR/IMU/图像，并支持低速、单扫描、单同步包和等待处理完成后继续。
  - 为输入消息记录原始序号、时间戳和内容哈希；保留原版 callback 的重复、回退、最小间隔和首帧过滤，不预先“清洗”这些消息。
  - 通过处理完成/等待更多输入的状态形成背压，避免 rosbag 队列因 CPU 或大图传输溢出；不得通过丢帧、跳包或改写时间戳追赶播放进度。
  - 每次回放重新选择空闲 domain，保存 QoS、播放速率、门闸超时和进程组；只清理本任务 PID/PGID。
- **Acceptance Criteria Addressed**: AC-2, AC-7
- **Test Requirements**:
  - `rule` TR-3.1: 短窗原始输入清单与 bag 顺序一致；同配置两次运行的输入哈希序列完全相同。
  - `rule` TR-3.2: 人为延迟处理时，门闸只等待而不丢弃输入；若超过显式超时，run 标记 `PARITY_BLOCKED` 并保留正在等待的 sequence，不继续产生“成功”结果。
  - `rule` TR-3.3: 向受控输入注入重复/回退图像时，原版与拆分版在同一 sequence 给出相同接受/拒绝原因。
- **Notes**: 已新增共享 `parity.direct_bag` 原始 CDR 有序直驱、topic 过滤、逐消息 SHA-256、区间 manifest 和 EOF 队列排空；`--input-mode direct` 不启动 rosbag。2026-12-09 8 秒窗（bag 录制时间 `[origin,origin+8s)`）1802 条消息在 native/split 均通过独立清单校验；“缺包才喂一条”和“全窗口预载”两种调度的 native 536 事件完全相同，故此前关于 newest-time 可见性导致 0.14 m 的怀疑已被实验否定。全窗口预载仍只用于有限窗口；Retail 全量需改成分段/水位背压，不能无界累积图像。TR-3.2/3.3 故障注入尚未完成，因此 Task 3 暂留 `in_progress`。

## Task 4: 闭环纯 LIO 逐包等价

- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 3
- **Description**:
  - 用 `split.vio_update_en=false` 的原生节点作为 LIO 参考，与 `fl2_lio_node` 在同一 LIVO 图像时间切包模式下运行；禁止用 `ONLY_LIO` 或异步 pose 匹配替代。
  - 先跑包含初始化和若干 LIO/VIO 交替切包的短窗，逐层比较 sync、Guard、IMU 传播、去畸变、LIO residual/迭代、状态、协方差、`_pv_list`、体素地图和 odom。
  - 对 725/901 的既有差异逐包归因到未投递、callback 过滤、等待 IMU/LiDAR、Guard、处理超时或记录缺失；只修复被证据确认的拆分边界差异。
  - 每修复一层就重跑同一短窗，直到所有已执行 sequence 通过，再扩大窗口；不得同步调整 Guard 或 LIO 参数。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-7
- **Test Requirements**:
  - `rule` TR-4.1: 验证窗口内输入、sync、Guard、IMU 区间和接受/跳过 sequence 完全一致，无缺失或额外 LIO 包。
  - `rule` TR-4.2: 状态与协方差满足 spec AC-3 的逐字段容差；`_pv_list` 和体素地图结构/更新一致，odom 与 trace sequence 一一对应。
  - `rule` TR-4.3: 连续两次同输入运行通过同一检查，报告最大绝对差、首个分歧和覆盖计数；ATE 仅作附加信息。
- **Notes**: 若发现差异来自共享 FL2 本身的非确定性（例如 OpenMP 归约），先固定线程/调度并记录，不能仅在 D 侧打补丁。2026-12-09 已定位并修复阻塞性的构建/生命周期问题：`-march=native` 使本工程 `EIGEN_MAX_ALIGN_BYTES=32`，而系统 PCL 按 16 字节 ABI 构建；独立 `pcl_alloc_probe` 默认 flags 通过、native 第一轮析构即 SIGSEGV。新增默认 ON 的 `FL2_ENABLE_NATIVE_ARCH` 与 split `FAST_LIVO_SPLIT_FL2_NATIVE_FLAGS` 开关，parity 使用全新 `parity/ws_generic` 并两侧同时 OFF；`VIOManager::visual_submap` 类内初始化为 `nullptr`，修复 `vio_update_en=false` 跳过 `initializeVIO()` 后的未初始化 delete。8 秒窗最终证据 `n_gen004`/`d_gen005`：两者 `status=VALID`、`reasons=[]`、launch exit 0；1802/1802 输入，536/536 唯一事件，state/19×19 covariance/PV/去畸变/真实体素 octree+plane+temp points/odom-sequence 哈希均无失配，pre/post TUM 各 59/59，post 最大差 0、pre 最大差 `5.995204332975845e-15`。`d_gen002`/`d_gen003` 在新增地图摘要前逐字段完全一致；`d_gen005` 与 `n_gen004` 的 domain 分别为 201/202。地图摘要初次假差异来自非平面节点未赋值的 `x/y_normal_`，已仅在 `is_plane_` 时纳入哈希；真实 `voxelmap_manager->voxel_map_` 末帧为 2941 个顶层 key，此前误用的 `LIVMapper::voxel_map` 始终为空。比较器 7 项合成测试和 split 4 项单元测试通过。仍未完成：更长/全量窗口、TR-3.3 故障注入、全字段 odom covariance/输出图像与 PCD parity，以及 VIO，因此 Task 4 保持 `in_progress`，不能把该 8 秒结果扩大称为完整 LIVO/Retail PASS。

## Task 5: 设计并实现无损 VIO 上下文协议

- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 4
- **Description**:
  - 在 `fast_livo_split_msgs` 或明确的 parity 专用消息/共享传输中定义带 schema、sequence 和校验的上下文；不复用信息不足的普通 `LioFrame` 冒充完整等价。
  - 传递当前 VIO 包图像及预处理结果、时间、完整状态/协方差、`state_propagat`、`_pv_list`、所需相机/外参/TD/exposure 配置和体素平面查询上下文。
  - 体素地图先实现“完整结构快照”正确性基线：包括 key、octree 层级/子节点、平面参数、点方差及 `find_correspond` 所需字段；保持节点身份/遍历语义。若改为按需查询，必须有与完整快照的对照证明。
  - 定义 VIO 结果协议：完整 `_state`、covariance、TD pending、exposure、latest-EKF 相关值、视觉地图变更/快照、输出所需图像与帧上下文，以及成功/失败状态。
  - 所有浮点字段无损编码；明确所有权、生命周期、版本和大小限制。大图/地图传输允许慢，但不允许截断或降精。
- **Acceptance Criteria Addressed**: AC-1, AC-4, AC-5, AC-8
- **Test Requirements**:
  - `rule` TR-5.1: 合成覆盖空节点、非平面节点、多层叶子、非有限守卫之外的合法值和全部 `pointWithVar` 字段的序列化往返测试通过；double 位模式保持，树形和 key 一致。
  - `rule` TR-5.2: 对同一真实 LIO 快照，原生 `find_correspond` 与拆分重建上下文在所有被查询 key/坐标上返回同层、同平面字段和同 `pointWithVar`；记录查询集合和结果哈希。
  - `rule` TR-5.3: schema 不匹配、消息截断、非有限字段或校验失败会拒绝本次 VIO 并报告 sequence，绝不静默使用默认协方差/空地图。
- **Notes**: 视觉地图包含图像金字塔、patch 和观测对象，不能只传点坐标；Task 7 单独处理其连续性。2026-12-09 已新增 `ProcessVioFrame.srv`、`VioParityVoxel.msg` 和 `vio_parity_codec.hpp`：传输 25 维状态、361 维 covariance、全部 `pointWithVar` 字段、RS 量及 LIO octree 的 key/层/子节点/center/normal/d/radius/6×6 plane variance；服务端递归重建查询树。真实 8 秒窗口中每帧 `pv_sha256`、`voxel_sha256` 与原生一致，且最终 state/cov 逐位一致。尚未完成 TR-5.1 合成往返、TR-5.2 查询集合级证明、TR-5.3 畸形消息负例；schema/sequence 校验已有基础实现，但不能视为故障验收。

## Task 6: 将异步 VIO 改为单次同步锁步调用并回写共享状态

- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 5
- **Description**:
  - 在 LIO 的 VIO 包处理点构造与原版 `handleVIO()` 相同的前置上下文，按 sequence 发送给 VIO，并阻塞等待对应结果；在结果返回前不调用下一次 `sync_packages`。
  - VIO 节点移除 parity 路径中的历史位姿查找、插值、scan 复用、协方差默认重置和代理点云生成，直接使用该 sequence 的上下文调用同一个 `VIOManager::processFrame()`。
  - LIO 收到结果后恢复完整 `_state`/`state_propagat`/covariance 及其他已识别可变字段，再执行原版 TD、`latest_ekf_*`、odom、publish、fout 和清理顺序。
  - 图像只来自当前 VIO 包；保持原版首帧图像过滤、去畸变、resize、时间偏移和 `_first_lidar_time`。现有异步模式保留为显式 `async`，不得与 `native-parity` 混用。
  - 对 ack 超时、节点退出、重复/乱序 response 实现 fail-closed。
- **Acceptance Criteria Addressed**: AC-2, AC-4, AC-5, AC-7
- **Test Requirements**:
  - `rule` TR-6.1: 时间线证明第 n 个 LIO → 第 n 个 VIO 输入 → processFrame → 结果回写 → 第 n+1 个相关同步包严格有序，无插值/复用/额外图像。
  - `rule` TR-6.2: 在首个 VIO、连续 VIO/LIO 交替和 TD 更新后，输入状态、图像、`_pv_list` 和平面查询结果与原生一致；返回后的状态/协方差及 latest-EKF 字段满足 AC-5。
  - `rule` TR-6.3: 延迟/丢失 ack、重复 response 和 VIO 提前退出均使当前 run 在对应 sequence 失败或阻塞，不发生 LIO 独自继续并被记为等价。
- **Notes**: 若完整视觉地图尚在 Task 7 实现，可先在首个 VIO 前的空地图窗口验证 Task 6，但不得据此宣称完整 LIVO parity。2026-12-09 `d_native_parity` 已打通同步 RPC：LIO 在原版 `processFrame()` 位置阻塞等待，aux spin 保证 response 完成，回写 state/state_propagat/covariance/TD；默认异步路径保持不变。修复了三个正常流程问题：VIO server 误判为 LIO client 而未加载相机；launch 在 direct 图像模式下未启动 VIO；跳过 `publish_frame_world()` 时漏掉 `pcl_w_wait_pub` 清空门闸，导致同一图像序列被额外处理一次。最终 8 秒证据：native `vpn004` vs split `vp010` 均 `VALID`、1802/1802 输入、694/694 trace 事件配对，state/19×19 covariance 全部逐位相等（max abs diff 0），pre/post TUM 59/59，post 差 0、pre 最大差 `4.3298697960381105e-15`；同版本 split `vp010`/`vp011` 694/694 逐位复现。LIO-only 回归 `n_gen004` vs `d_gen007` 536/536 PASS、post TUM 差 0。TR-6.3 的超时/重复 response/节点退出故障测试仍未做，图像/彩色点云发布也未 parity。

## Task 7: 保持视觉地图与 VIO 内部跨帧状态等价

- **Status**: `in_progress`
- **Priority**: high
- **Depends On**: Task 6
- **Description**:
  - 逐字段盘点 `VIOManager` 中跨帧读取/修改的 `feat_map`、`sub_feat_map`、`retrieve_voxel_points`、`visual_submap`、当前/参考 Frame、`grid_num/map_dist`、exposure、TD、frame_count 及其他相关缓存。
  - 首选让 VIO 进程持续持有同一份视觉地图，只在每包接收 LIO 平面上下文并返回 LIO 必需的标量/状态；若需回传视觉快照，则完整恢复下一包所需对象和观测/patch 所有权。
  - 对新增 VisualPoint/Feature、观测追加、删除 key、normal/ref_patch/is_converged、patch mean 和 exposure 更新做 sequence 级摘要与必要字段比较。
  - 保证发布用 `img_rgb/img_cp/new_frame_` 在原版相同位置可访问；若着色仍在 LIO 进程，则回传其只读发布上下文或明确将 parity 输出范围限制为轨迹/状态并单独记录。
- **Current evidence (2026-12-09)**: parity VIO 进程持续持有自己的 `VIOManager`、持久 `feat_map` 视觉点地图和当前/参考 Frame；每包只替换 LIO 的临时平面查询树，不删除视觉点地图。8 秒、59 个 LIO odom 的窗口内，连续 VIO/LIO 交替后的状态与 covariance 仍与原生逐位一致，说明该窗口内的视觉地图更新顺序和标量上下文已对齐。LIO client 没有本地 `new_frame_`/彩色图像，因此显式跳过 `publish_frame_world()` 与 `publish_img_rgb()`，但保留原发布函数对 `pcl_w_wait_pub` 的消费门闸；当前 parity 输出范围仅限状态、covariance、odom/trace，不包括原生彩色图、视觉点云、PCD 和完整视觉发布上下文。尚未做视觉地图对象/patch 级摘要、TD 专门长窗、全量 Retail 和输出 parity，Task 7 不能标记 completed。
- **Acceptance Criteria Addressed**: AC-4, AC-5, AC-8
- **Test Requirements**:
  - `rule` TR-7.1: 连续多个 VIO 包的视觉地图 key、点数、观测数、关键位置/法向/ref-patch 状态和确定性摘要一致，无重复创建、丢失观测或错误对象身份导致的差异。
  - `rule` TR-7.2: 从第二个 VIO 包起，所有跨帧字段满足与原版相同的前置条件；TD/exposure/frame_count 和图像时刻偏移一致。
  - `rule` TR-7.3: 发布/记录的 VIO odom 与 `new_frame_` 状态、stamp 和坐标系一致；不需要的 PCD/图像传输不得反过来改变算法状态。
- **Notes**: 不允许只比较最终位姿而忽略视觉地图；地图分叉会在后续帧放大。

## Task 8: 短窗端到端 parity 与故障注入负例

- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 7
- **Description**:
  - 选择覆盖初始化、连续 LIO/VIO、Guard 跳过、视觉建点/观测更新和至少一次 TD 候选更新的短窗；若 TD 在 Retail 上未触发，使用现有单元/合成路径单独验证，不伪造真实触发。
  - 运行原生与拆分完整 LIVO，按 Task 2 比较全部 sequence、状态、协方差、点/平面、视觉地图和输出；迭代修复首个分歧。
  - 完成 AC-7 的丢图像、改协方差和延迟 ack 三类故障注入。
  - 保存每次失败的最小复现、源码/ELF 哈希、比较器版本和修复前后证据；失败 run 不删除。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4, AC-5, AC-7, AC-8
- **Test Requirements**:
  - `rule` TR-8.1: 短窗所有已执行 sequence 通过 AC-2 至 AC-5，不存在未解释的缺失/额外包；报告最大差值和 bit-identical 统计。
  - `rule` TR-8.2: 三类故障注入均被比较器或门闸在正确阶段检出，无一被标记 PASS。
  - `rubric` TR-8.3: 首个分歧定位质量；scale 1-5；1 = 只有最终 ATE；3 = 有包序号和日志但缺少字段/地图证据；5 = 能给出 sequence、阶段、输入、字段和首次传播路径；threshold >= 4；证据为 parity 报告。

## Task 9: Retail 全量慢放与可复现交付

- **Status**: `pending`
- **Priority**: medium
- **Depends On**: Task 8
- **Description**:
  - 冻结通过短窗的源码和 ELF，以足够慢速率/逐包门闸运行完整 Retail；如资源不足，先保留失败证据并申请分段检查点方案，不擅自重置状态。
  - 对全量输入、sync、Guard、LIO/VIO 状态、地图摘要和轨迹输出执行同一比较；记录资源、heartbeat、播放 rc、节点退出和 recorder 行数。
  - 生成机器可读 summary 与简洁复现入口；明确哪些模式已 parity、哪些外部 LIO/A/B/C 仍是适配路径。
  - 最终逐文件/hunk 审查改动，确保没有算法调参、A/B/C 行为变化、构建产物或他人文件被意外纳入。
- **Acceptance Criteria Addressed**: AC-2, AC-3, AC-4, AC-5, AC-6, AC-8
- **Test Requirements**:
  - `rule` TR-9.1: 全量所有应处理 sequence 和输出一一对应并满足既定容差；若因资源阻塞，状态为 `blocked` 且有明确位置/资源证据，不能写成 PASS。
  - `rule` TR-9.2: 新 run manifest 包含完整输入/配置/ELF/源码差异、domain、速率、超时和复现命令；输出仅位于批准的 parity 目录。
  - `rule` TR-9.3: `git diff` 与文件所有权清单一致，无未声明的算法参数修改、commit/stage/revert 或他人产物删除。
- **Notes**: 全量 ATE/官方轨迹结果只能作为附加回归信息，不能覆盖任何 sequence 级失败。

## Task 10: 独立只读复核与交付结论

- **Status**: `pending`
- **Priority**: high
- **Depends On**: Task 9
- **Description**:
  - 由未参与实现的独立上下文审查实际调用链、协议、序列化、回写、比较器和原始 run 证据，而不是只阅读实现者总结。
  - 核对每个 AC 的独立证据、失败负例和残余限制；将 actionable finding 转回修复队列并增加回归。
  - 明确当前 parity 是否覆盖完整 LIVO、仅 LIO、输出记录和外部 A/B/C；未覆盖项不得笼统宣称“所有拆分均等价”。
- **Acceptance Criteria Addressed**: AC-1 至 AC-8
- **Test Requirements**:
  - `rule` TR-10.1: 每项 AC 至少有一份可重开的原始证据，所有检查点通过且无未处理 actionable finding；否则结论为 fail/blocked。
  - `rubric` TR-10.2: 对照结论可信度；scale 1-5；1 = 仅 ATE 接近；3 = 逐包状态对账但回写/地图证据不全；5 = 输入、调度、状态、协方差、地图、输出和负例均闭环且边界声明准确；threshold >= 4。
