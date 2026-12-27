# 论文方法移植与可复现性实验记录：哪些方法真正有效

- 日期：2026-12-13
- 范围：FL2 paper port 的 LIO/VIO 等价性、IMU 初始化与 guard、VIO 采样边界、19D 降级路径、RS row/augmented 在线链路；附 Super-LIO 短段地图一致性结果。
- 数据集：以 `Retail_Street` 真实 bag 为主，另有确定性 LIO fixture、IMU fixture 和 `home3` 短段。
- 当前总状态：**若干定位与修复方法已被证明有效；original/port 全流程等价、RS 精度收益、完整扫描级 LIO 耦合仍未证明。**
- 本记录只整理已有实验证据，不新增 ATE、精度或真值结论。

## 1. 结论先行

### 1.1 已有明确效果的方法

| 方法 | 实际效果 | 有效范围与限制 |
| --- | --- | --- |
| 同 bag、同顺序 CDR 输入核验 + 二进制 provenance | 发现 runner 参数错误导致多个所谓 `original` 目录实际运行 port，避免继续引用假的 original/port 零差异 | 证明“输入相同”和“运行的是谁”；不证明算法等价 |
| `frame_input`、视觉选点、z/H、解向量、接受/结束标志等分阶段哈希 | 将修复前 port/port 的首次明显 VIO 分叉定位到约 `seq=730`，并区分输入、选点、残差、更新和分支差异 | 哈希用于定位，不代替数值误差或精度评价 |
| 按实际 pyramid level 计算 patch 完整访问范围，并在 forward/inverse 读取前拒绝越界点 | 拦截已确认的越界访问路径；修复后 port 全袋两次运行的关键状态、z/H/解/分支、1,351 行位姿及原始/降采样 PCD 均一致 | 是**已有真实 bag 与重复运行支持的稳定性/可复现性修复**；不是精度提升证据，也不等于 original/port 等价；ASan/UBSan 尚未完成 |
| 独立 LIO 确定性 fixture，分别链接 original/port 静态库、单线程、固定输入与初始地图 | 6 帧、2,747 输入点、808 个体素下，状态/协方差在 `1e-12`～`1e-9` 容差内通过，地图结构一致、数值最大差 `3.638e-12` | 只覆盖该 LIO 核心与预定流程，不覆盖完整 IMU 初始化、多 patch VIO、ROS 调度和全袋地图演化 |
| 修正相邻 LiDAR 输入头间隔统计、限制初始化前/无真实传播原点时的 IMU coverage guard | 消除已知约 200 ms 假 gap 和首帧未初始化 origin 跳过；后续全袋 guard skip 降为 0，运行间位置差较旧观测减小 | 有正面效果，但不是唯一根因证明；仍存在额外 IMU callback、时间跳变和运行间差异，不能宣称全流程确定等价 |
| 19D reduced-row 在线路径 | `augmented=false`、row/query/residual 开启时实际运行 107 个诊断行，clone 数、联合更新和 knot 行均为 0，节点正常退出 | 证明该降级分支可执行且未分配 clone 联合更新；**不是全关时 original 路径逐位等价证明** |
| 生命周期与退出修复 | PCL/Eigen 点缓冲显式实例化、TF broadcaster 改为成员并在 ROS 失效后停止发布，在多次 port 运行中消除了已知 139/abort | 只覆盖已测退出路径；真正 original 的 8 秒对照仍在 SIGINT/保存阶段出现 139，ASan 结论仍缺 |
| Super-LIO original/port 短段 PCD 对照 | `home3` 前 48.6 s、487 个 debug 帧中，两份完整地图点数、XYZ 数组和 SHA-256 完全相同 | 只覆盖该短段、配置和默认地图路径，不能外推到完整 940.5 s 或未启用的 batch/multimap/suppression 等能力 |

### 1.2 只证明“实现已运行”，尚未证明“方法更好”的部分

RS 增广与 row-time 联合更新已经有单元测试、Jacobian 差分测试和真实 bag 在线计数，说明代码链路不是空开关。但以下结论仍不成立：

- **没有精度提升证据**：没有对应真值 ATE，也没有同覆盖、同轨迹口径下的受控对照。
- **没有地图质量改善证据**：PCD 最近邻距离、轨迹相对差和目视重影都不能替代真值精度。
- **没有完成全扫描逐点 LIO 耦合**：当前是显式 mixed row-time 模型；早期在线统计中只有末尾曝光窗口被 clone 覆盖，约 92% 的点仍属于窗口外/base 模型。扩展到完整 100 ms scan 需要把 knot 创建提前到 LIO 之前，不是简单放宽时间 clamp。
- **没有解决晚期低约束大修正**：曾观察到 clone 修正范数最高约 88.006、协方差变化约 0.854382；当时有效 LIO 特征数降到几十甚至几个，原因尚未定位。不能通过调阈值、屏蔽观测或事后调参把它“压下去”后宣称有效。
- **没有证明增广模式实用**：有效 aug 曾在 55 s 墙钟内只推进约 9.5 s 图像，而 original/off 推进约 53.9 s；全袋 aug 也能以极低回放速率完成，但这些不是严格 benchmark，且足以阻止“性能可接受”的结论。
- **inverse-composition 增广 Jacobian 未完整实现**：augmented 激活时目前明确改走 forward joint updater；不能把该模式描述成已完成的 augmented inverse-composition。

因此，对 RS row/augmented 的准确评价是：**数学接线和在线可运行性得到部分验证，收益、完整扫描覆盖、长时间数值稳定性和实时性均未闭环。**

### 1.3 已被证伪、作废或不能用于决策的方法

| 方法/说法 | 判决 |
| --- | --- |
| 只凭运行目录名区分 original 与 port | **无效且曾造成错误结论**。runner 在 `shift` 后误读 `$2`，多个 `*_original` 目录实际运行 port；这些运行只能保留为 port/port 证据 |
| 把空的 `recv` SHA 列表当作“接收消息逐位相同” | **无效**。后来只对真实存在的 CDR SHA 列表标记已比较；直接 bag 输入一致性与节点接收一致性必须分开 |
| 无控制的实时 bag A/B、单次轨迹差或单次 ATE | **不能判定 RS 回归或精度收益**。帧集合、初始化时机、调度、OpenMP 和轮次差异都会改变结果 |
| 仅设置 `OMP_NUM_THREADS=1` 作为单线程对照 | **无效**。代码会执行 `omp_set_num_threads(MP_PROC_NUM)` 覆盖环境变量；需要构建期 `FL2_PARITY_MP_PROC_NUM=1` 等真正固定方式 |
| 在 Release 测试中只使用 `assert` | **无效**，`NDEBUG` 会移除断言；边界测试已改为显式运行时检查 |
| 第一次“aug PCD 未激活”对照 | **作废**。脚本误改 `rolling_shutter.enable`，实际 `rs_trajectory.enable=false`；旧 aug 点数、最近邻均值和改善结论已隔离，不得引用 |
| 未验证 IMU 时间序列的 warm-up fixture | **无效/不确定**。它产生更大的状态和协方差差异，但时间链语义未验证，既不能证明产品缺陷，也不能作为 parity 失败或通过证据 |
| 用 PCD 双向最近邻距离给绝对精度排序 | **不成立**。未配准的最近邻距离包含体素采样、代表点选择、覆盖范围与地图厚度，不是 ATE，也不能判断谁更接近真值 |
| 历史上的“VIO 更新位移护栏” | **已被实验证伪**：整 bag 0 次触发，幽灵层不变；临时代码已移除。该历史结论属于 move bag 相机断流问题，不应与本次采样边界修复混为一谈 |
| B2/B3 曾报告的单次 ATE 数字 | **不可作为当前有效性证据**：缺少同轮次对照，已在总账中判为不可引用 |

## 2. 关键实验与数字

### 2.1 VIO 采样边界：本轮最明确的根因定位与修复

**问题机制**

原实现的粗粒度 `border` 按最大金字塔层计算，不能保证每个点实际的 `search_level + level` 都满足访问范围。对具体 patch：

- 起点：`u0 = u_ref_i - patch_size_half * scale`；
- 最后一个样本：`u_last = u0 + (patch_size - 1) * scale`；
- 双线性插值还需要正方向 `+scale`；
- forward 图像梯度还访问负方向 `-scale` 和正方向 `+2*scale`；
- inverse 只做残差采样，不按 forward 梯度范围检查。

新增 helper：

`third_party/paper_ports/fl2/include/vio_sampling.hpp`

forward/inverse 均在读取像素前拒绝越界 patch，且不增加 `n_meas`；没有修改残差阈值、NCC、outlier、协方差、IEKF 或地图更新规则。每轮迭代开始时既有的 `H_sub.setZero()`、`z.setZero()` 也避免被拒绝点留下旧行。

**定位证据**

- 修复前 port/port 全袋约在 `seq=730` 后出现首次明显 VIO z/H 分叉；全袋与 40 秒重跑、1 worker 与 4 worker 也在相近区域分叉。
- `seq=730` level 3 发现一个 patch 边界余量为 `-1 px`；`seq=742` 附近达到约 `-33 px`。
- 越界位置与最早 z/H 非确定差异吻合。它是上游继承缺陷，不是本次 RS 阈值或调参引入的问题。
- 修复后全袋共有 **49 个“迭代 × 点”** 被边界检查拒绝，最早在 `seq=596`。该计数不是唯一空间点数；`guard_rows>0` 表示已经拒绝，不表示仍发生越界读取。

**修复后的真实 bag 重复性**

同一 port binary SHA-256：

`1eee04687a476ee4ab0d2491093d29d9ba432c967002a5b27e5d01c5f58853ea`

全袋两次运行均处理 30,157 条输入消息：

- 27,447 条 IMU、1,355 条 LiDAR、1,355 条图像；
- 10,827 个 stage key，共同键 10,827；
- 1,350 条帧输入哈希、1,349 条视觉选点哈希；
- 每次 21,732 次 VIO 迭代、18,574 次 accepted；
- 关键状态、传播、点云、z/H、曝光列、解向量、接受/结束标志差异均为 0；
- `error` 有 5,094 条、`last_error` 有 5,102 条浮点末位差异，最大约 `1.2207e-4`，没有改变接受/结束分支。因此准确说法是“关键状态、决策与产物一致”，不是所有日志字段逐字节相同；
- `lidar_poses.txt` 每次 1,351 行，1,351 行完全相同，位置差为 0；
- 原始 PCD 18,893,899 点，SHA-256：
  `8d720a36098f35b0c4937692a3ccb9adcf9cc228443a81b69ddd3399db49ece4`；
- 单独保存的降采样 PCD 100,514 点，SHA-256：
  `3f4e0617c3706f72807cd73cb5fb235f3271bcb262c7d21dcb92e50e476d1dec`。

PCD 交付目录：

`/home/ywj/slam_data/output/paper_pcd_comparison_20261212/fl2/tr54_vio_bounds_fix/`

与修复前 port 全袋相比，1,351 个共同时间戳位姿的位置变化为：均值 3.219 mm、中位 2.256 mm、P95 9.242 mm、最大 25.647 mm；原始点数增加 868。**这些只是修复前后相对差，不是 ATE，也不证明修复后的轨迹更接近真值。**

### 2.2 真正的 original/port 8 秒对照：仍不是干净的单变量实验

在修正 runner 后，`verified_orig8_a` 的 provenance 和二进制 SHA 首次确认两端确实不同：

- original：`414bf61ee04c021310ee02ae52dfcd500ba762eedff271fad1325b4f70c55a3f`；
- port：上述 `1eee0468...`；
- 输入均为 1,802 条消息，`done.json=COMPLETE`，sequence 159；
- original 在算法完成后的 SIGINT/保存退出阶段段错误，`node_rc=139`；port 正常退出。

主要差异：

- original 有 19 次 guard skip，port 为 0；
- 共同 635 个 state key 中 608 个不同；
- VIO 迭代为 original 985 次、port 1,218 次；
- 视觉选点记录为 57 对 75；
- 首次明显 VIO z/H 差异在 `seq=10`，早于多数 guard 跳帧。

original 临时诊断副本已同步采样 guard 和 trace，但**没有**同步 port 的相邻输入头 guard、IMU 显式初始化/懒回退及其他修复。因此该混合差异不能用于：

- 证明 RS row/augmented 导致回归；
- 证明 original 与 port_off 全流程等价；
- 把差异全部归因于某一个 IMU 修复；
- 声称采样修复已让 original/port 全袋一致。

### 2.3 LIO 确定性 fixture：核心等价有效，但不能外推全流程

预声明容差为：旋转矩阵元素 `1e-12`，位置/速度/零偏/重力 `1e-10`，协方差 `1e-9`，地图数值 `1e-10`。

结果：

- 6 帧输入均为 2,747 点，有效特征 2,630，体素 808；
- 最终旋转最大差 `2.168e-19`；
- 位置最大差 `1.084e-19 m`；
- 协方差最大差 `3.309e-24`；
- 速度、零偏、重力和曝光状态差为 0；
- 808 个 root voxel key 和结构字段全部匹配，平面中心/法线/协方差最大数值差 `3.638e-12`。

这是目前最干净的 original/port 核心 LIO 证据。它的有效性来自**固定输入、固定初始地图、单线程和分别链接真实 original/port 库**；局限也同样明确：绕过了 ROS、真实初始化、IMU 边界样本、调度、完整 VIO 和长期地图演化。

### 2.4 IMU fixture：只定位到首帧边界，不能宣称 IMU 全链等价

未 warm-up 的 6 帧实验中：

- 状态与协方差完全一致；
- 首帧有 48 个点不同，最大点坐标差约 `4.7541e-4 m`；
- 后 5 帧一致；
- 将 curvature 强制为 0 后，所有点、状态和协方差逐位一致。

这把差异隔离到首帧去畸变/初始化边界。original 的 `last_prop_end_time` 未初始化，而 port 显式初始化和重置，因此该差异可由已知的有意修复解释，但尚未用经过验证的真实有序 IMU 序列完成全链 parity。

warm-up 变体的 IMU 时间链或 fixture 语义未验证，其 `FAIL` 不应被引用为产品结论。

### 2.5 Guard 与初始化修复：有效减少跳帧和离散性，但不是“全部根治”

已验证两项最小修复：

1. 在 group 内实际相邻输入头以及 group 前一边界上计算最大 gap，而不是用“上一组最后到当前组最后”的约 200 ms 间隔；
2. 仅在初始化完成且存在真实传播原点时应用 IMU coverage guard，并在 `Process2` 前记录真实传播终点。

效果：

- 短重复中 108 个共同位姿的平均/最大位置差为 `0.000339/0.001385 m`，两次均无 guard skip；
- 全袋 C/D 均有 1,352 个 LIO 位姿和地图更新、0 次 guard skip；
- C/D 的 1,352 个共同时间戳位姿：均值 8.374 mm、中位 8.160 mm、P95 16.818 mm、最大 36.281 mm；
- 修复前观测到的 A/B 共同 1,339 个位姿：均值 66.448 mm、P95 157.539 mm、最大 175.340 mm。

这些数字说明 guard/初始化修复**确实消除了错误跳过并减小了运行间分歧**，但 C/D 并非逐位一致；C 还多一个初始化前 IMU callback，并有 3 次 IMU loop-back，D 没有。另有一次约 0.509 s 的独立 IMU 时间跳变与较大轨迹差异重合。因此不能把“guard 修复有效”扩大成“所有 IMU timeline 问题已解决”。

### 2.6 RS 增广：数学测试有效，在线收益与全扫描覆盖未证实

已有正面证据：

- 已知小规模 P/F/Q/H/R、clone 索引、传播、Joseph/MAP 更新、边缘化、非法索引、非有限/奇异输入等单元测试通过；
- 零 clone 的 19D 四联测量与独立稠密 Kalman 增益/协方差参考在 `1e-9` 内一致；
- 行时刻端点旋转/位置 Jacobian 对中心差分的最大误差约 `7.65e-11`；
- 合成平滑图像的光度链对两个端点、全部 6 个姿态列通过中心差分；
- Retail 在线运行出现真实 clone、VIO/LIO joint updates、nonzero-knot rows 和光度残差；
- 全袋增广曾两次正常退出，其中一次为 740 个 CSV 帧、725 个四 clone 活跃帧、9,169 次 VIO joint updates，无 solve/non-finite/shutdown 错误；
- 故障注入已实际触发 LIO/VIO solve-failure 回退，节点随后继续运行。

但这些证据回答的是“实现是否按当前模型执行”，不是“模型是否提高精度”。尤其是：

- 完整多 patch 优化循环、曝光时间列和 inverse-composition 专用 Jacobian 尚无完整 FD 覆盖；
- 故障注入覆盖了 solve failure，其他稀有回退分支仍需更多测试；
- 全扫描 knot、晚期低约束大修正、性能和真值精度仍开放；
- 用户对全袋 aug 点云的目视评价为明显变差，这可以作为停止“默认开启/宣称更好”的依据，但不能单独转换为 ATE 数字。

当前 augmented 默认关闭，off 保持 19D 路径且不分配 clone 大矩阵。

### 2.7 Super-LIO 短段 original/port 一致：方法有效但范围有限

`home3` 前 48.6 s、487 个 debug 帧：

- `map.pcd`：双方均 7,327,679 点，SHA-256 相同；
- `map_ori.pcd`：双方均 7,514,789 点，SHA-256 相同；
- XYZ 数组逐点完全相同。

这证明该短段和配置下默认输出一致，是有效的窄范围回归证据；不代表完整 home3、所有可选地图/回环能力或任意数据集均等价。

## 3. 怎样评价这些实验方法本身

### 3.1 最值得保留的做法

1. **先固定身份，再比较算法**：保存 `kind`、`kind_arg`、binary 路径和 SHA、源码 root、参数及实际输出目录；比较器拒绝把同 binary 的两端标成 original/port。
2. **先验证输入，再讨论状态**：直接 bag CDR 的 topic、时间戳、字节数和完整 SHA 是必要条件；若比较节点实际接收，还需独立的 recv SHA，不能用空列表代替。
3. **按流水线阶段做哈希/数值对照**：图像与标定输入 → 视觉选点 → 点云/IMU 数量 → z/H → 曝光列 → 解向量 → 接受/结束标志 → 状态与轨迹。这样比只看最终 PCD 更容易定位首个分叉。
4. **用隔离 fixture 验证核心数学**：LIO fixture 的可信度来自独立链接 original/port 库、相同编译选项、单线程和预声明容差；驱动缺少 `-march=native` 导致 Eigen/PCL 分配不一致的失败运行不得计入结果。
5. **为负结果保留“无效”标签**：未激活的 aug、未验证的 IMU warm-up、错误二进制身份和不同覆盖时段的 PCD 都必须明确作废或降级，而不是挑其中较好看的数字。
6. **把可重复性、相对几何差和绝对精度分开**：
   - 逐位/容差一致：回答实现或运行是否可重复；
   - 同时间戳、无对齐轨迹差：回答两次运行相差多少；
   - PCD 最近邻：回答当前地图几何差异；
   - ATE/RPE：只有与外部真值按既定时间和坐标协议比较后才能回答精度。

### 3.2 不应继续使用的判断捷径

- 不能因为“参数打印了”就认定功能激活；必须检查 active frame、clone 数、joint update 或等价计数。
- 不能因为两次 PCD 很像就认定全流程等价；体素化会掩盖状态差异。
- 不能因为轨迹更短、闭环更小或最近邻均值更低就宣称精度更高。
- 不能把运行超时后的 `play_rc=124` 与节点算法失败混为一谈；应同时记录 `node_rc`、完成状态、剩余消息和是否完成保存。
- 不能把 original 的 139 简单归因于 RS 或某一个新容器；已验证的崩溃链涉及 PCL/Eigen 缓冲和退出时 TF 发布，且不同 original 副本/路径的修复并不完全相同。
- 不能为了得到“一致”而关闭正常观测、放宽阈值或挑一个运行作为真值。

## 4. 测试与证据索引

最近一次已归档的测试结果：

- FL2 CTest：**7/7 passed**
  - `rs_trajectory_math`
  - `rs_diagnostics_csv`
  - `rs_augmented_runtime`
  - `rs_lidar_row_jacobian`
  - `vio_sampling_bounds`
  - `rs_config_presets`
  - `rs_imu_propagation`
- Super-LIO CTest：**4/4 passed**
  - `test_dalio_info`
  - `test_adaptive_voxel`
  - `test_octvox_fallback`
  - `test_batch_map_write`
- `rs_config_test.py`：通过。

以上是记录所引用的最近一次归档状态；本文档编写本身没有重新执行构建或测试。

原始结构化证据：

- [全袋重复性比较](../.trae/specs/paper-method-completion-20261209/artifacts/tr54_parity/realbag_v2/boundsfix2_full_repeat_comparison.json)
- [轨迹与 PCD 哈希](../.trae/specs/paper-method-completion-20261209/artifacts/tr54_parity/realbag_v2/boundsfix2_full_repeat_poses_pcd.json)
- [真正 original/port 8 秒比较](../.trae/specs/paper-method-completion-20261209/artifacts/tr54_parity/realbag_v2/verified_orig_vs_port_8.json)
- [运行身份审计](../.trae/specs/paper-method-completion-20261209/artifacts/tr54_parity/realbag_v2/identity_audit.json)
- [realbag 证据说明与撤回声明](../.trae/specs/paper-method-completion-20261209/artifacts/tr54_parity/realbag_v2/README.md)
- [LIO fixture 状态](../.trae/specs/paper-method-completion-20261209/artifacts/tr54_parity/fixture_report.json)
- [LIO 地图比较](../.trae/specs/paper-method-completion-20261209/artifacts/tr54_parity/map_report.json)
- [IMU 首帧 fixture](../.trae/specs/paper-method-completion-20261209/artifacts/tr54_parity/imu_report.json)
- [无效/不确定 warm-up](../.trae/specs/paper-method-completion-20261209/artifacts/tr54_parity/imu_warmup_report.json)
- [19D reduced-row 在线记录](../.trae/specs/paper-method-completion-20261209/artifacts/tr54_parity/row19_report.json)
- [PCD 对比结论与无效 aug 说明](../.trae/specs/paper-method-completion-20261209/artifacts/pcd_comparison/PCD_RESULTS.md)
- [任务证据与开放项](../.trae/specs/paper-method-completion-20261209/tasks.md)
- [验证索引](../.trae/specs/paper-method-completion-20261209/verification_index.json)

当前机器上的临时运行目录和脚本主要位于：

- `/tmp/paper_ports/tr54_realbag_v2/`
- `/tmp/paper_ports/tr54_20261212/`
- `/tmp/paper_ports/debug_evidence_paper-lio-repeatability/`

`/tmp` 可能随 WSL 重启清理，因此长期引用应优先使用上述已归档 JSON 和交付到 `/home/ywj/slam_data/output/` 的 PCD。

## 5. 下一步要得到“有效”结论仍缺什么

1. **受控 original 基线**：优先在 `/tmp` 诊断副本中只同步经过确认的非 RS guard/IMU 初始化修复，再与 port 比较；不得修改原始 `third_party/FAST-LIVO2-ROS2`。若要同步更多修复，应先明确变量清单并获得确认。
2. **定位 `seq=10` 的早期差异**：补齐 original/port 的 `lio_after`、地图/`_pv_list`、视觉选点和首帧 H/z 对照，区分 IMU 初始化、LIO 地图/点云与 VIO 自身差异，而不是直接重跑全袋 original。
3. **完成 ASan/UBSan**：使用包含最终 `+2*scale` 边界修复的当前构建；旧的单线程 binary 不能代表最终代码。
4. **补齐 TR-5.4 与 Task 8**：完成全流程确定性或预定容差回归、最终全量构建/CTest、二进制 SHA、失败项和开放项汇总。
5. **RS 若要继续主张收益**：需要先完成扫描级 knot 覆盖和低约束大修正归因，再用带真值数据或预先声明的独立几何指标做同覆盖、多重复对照；在此之前保持 experimental、default-off。

**最终判断：本轮最有效的不是“调参提升”，而是可追溯输入/二进制、逐阶段哈希、隔离 fixture 和精确越界防护。它们显著提高了定位质量并恢复了 port 全袋可重复性；但论文方法本身的精度收益和 original/port 全流程等价仍未被证明。**
