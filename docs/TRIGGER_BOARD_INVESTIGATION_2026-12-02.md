# 硬件同步触发板排查记录 · 2026-12-02

## 背景

怀疑硬件同步触发板有问题，在 RK3566 开发板（ztl@10.0.4.136）上对相机（Hik MV-CB013-A0UC-S，Line2 外部上升沿触发，10Hz）与 Mid-360 雷达进行多轮测试。

## 测试方法

| 阶段 | 条件 | 测量方式 |
|---|---|---|
| ① 基线 | 旧口 6-1、旧供电 | 相机 dev_ts + host_ts 双路记录 |
| ② 换口 | 8-1 口 | 同上 |
| ③ 换线+改善供电 | 旧口 6-1 + 新线 | 同上 |
| ④ 换旧线+改善供电 | 旧口 6-1 + 旧线 | 同上 |
| ⑤ 触发板换电源 | 旧线+旧口 | 相机独立采集 + 雷达 UDP 原始包并行 300s |

相机侧脚本 `~/usb_drop_monitor.py` 记录每帧 `(dev_ts, host_ts)`；雷达侧脚本 `~/lidar_udp_log.py` 直接绑 UDP 56301 端口收 Mid-360 原始点云包，绕过 ROS 驱动。

## 关键发现

### 1. dev_ts 时标换算错误（代码 bug）

`hik_camera_common.py` 的 `grab_frame` 把相机 dev_ts 直接当作 ns，但该计数器实际是 **100MHz**（例如相邻帧 dev 差 9,999,096 ticks ÷ 1e8 = 99.99ms，与 10Hz 触发一致）。不换算会得到"10ms 周期"的假象。

### 2. USB 链路问题（非触发板）

- 旧线+旧供电：丢帧 87–90%，内核频繁 `error -71` / `reset SuperSpeed`
- 换口 8-1：丢帧 90%，`Cannot enable. Maybe the USB cable is bad?`
- 换旧线+改善供电后：**丢帧率降至 5.72%，内核 0 disconnect**，free-run 实测 66fps 稳定
- 新线有数据对问题（连续 7 分钟 config error 无法枚举），弃用

### 3. 触发板换电源后的最终测试（300s 联合）

| 指标 | 结果 |
|---|---|
| 相机 | 2775/3000 帧，丢 7.5% |
| 相机缺口 | 36 次 = **32×700ms + 3×1200ms + 1×200ms** |
| 相机触发网格 | 99.990929ms，**std 19ns** |
| 雷达 UDP | 62.5 万包，最大缺口 51ms，**零丢** |
| 内核 USB | 窗口内 **0 错误** |
| 相机/雷达缺口重叠 | **0ms** |

## 第⑥轮：3566 侧根因排查（usbmon + LineStatusAll，2026-12-02 晚间）

之前的结论④（"触发板相机输出通道丢脉冲"）是**推断**，本轮用直接观测推翻了它。

### 测试设计

| 试验 | 做法 | 目的 |
|---|---|---|
| A 触发波形 | 相机 `TriggerMode=Off`，以 3.5kHz 轮询 `LineStatusAll` 185s | 直接看触发板送到相机 Line2 的电平 |
| B 缺口对照 | 10Hz 触发取流 180s，同时抓 `/sys/kernel/debug/usb/usbmon/6t` | 缺口期间 USB 总线上到底有没有帧数据 |
| C 自由运行 | 关闭触发、关闭内部限速，连续取流 60–120s + usbmon | 满速连续出流是否正常 |
| D 软件触发 | `TriggerSource=Software`，~4Hz 定时触发 | 完全不接 Line2 信号，是否仍复现 |
| E 长曝光 | 10Hz 触发 + 95ms 曝光（相机几乎无空闲） | 排除占空比因素 |
| F 主机侧 | performance governor + 4 核满载；USB 运行时电源管理 control=on | 排除 CPU 深睡眠/USB 挂起 |

### 结果

1. **触发板输出完全正常**：185s 内 3700 个边沿，严格 **50.000ms 方波**（10Hz、50% 占空比），**零缺失**，间隔波动仅 ±3ms（轮询分辨率所限）。触发板、线缆、共地到此全部排除。
2. **缺口期间 USB 无完整帧**：32 个缺口窗口内，EP03 只有 1–2 帧的数据，其余时间总线静默。
3. **每次缺口都伴随端点 halt/clear 序列**：usbmon 显示缺口内固定出现
   - `Co:014:00 SET_FEATURE(ENDPOINT_HALT, ep=0x83)`，该控制传输**阻塞 493ms 或 998ms** 才返回
   - 紧接着 `CLEAR_FEATURE(ENDPOINT_HALT, ep=0x83)`（0.4ms 完成），随后恢复出流
   即 700ms / 1200ms 缺口 ≈ 这条挂起的控制传输耗时 + 1 个触发周期。
4. **中止点随机**：bulk-IN URB 在 **533504、349184、970752 等随机字节处**返回 `EPIPE(-32)`，其后排队的 10 个 URB 全部 `EPROTO(-71)`。URB 早在帧开始前 86ms 就已全部提交，主机不缺位 → 是**设备端主动中止**。
5. **与触发源无关**：软件触发（不接 Line2）、限速自由运行同样复现 EPIPE/EPROTO。
6. **满速连续出流基本正常**：关闭 `AcquisitionFrameRateEnable` 后 free-run 54.6fps、60s 仅 1 次错误；而同为 free-run 但内部限速开启时，60s 有 65 次错误。
7. **主机侧无异常**：内核无 xHCI 报错/重连；USB 运行时电源管理本来就已关闭（control=on、runtime_status=active、LPM 被内核禁用）；performance + 4 核满载下缺口照旧（29 次/180s）。

### 结论（修订）

1. **触发板无问题**——输出是被直接测到的完美 10Hz 方波，缺口与它无关。（原结论③作废）
2. **3566 主机侧无明显问题**——电源管理、LPM、CPU 调度/深睡眠、xhci 内核态均已排除；缺口时长的构成也由相机的控制通道阻塞 + SDK 的 halt/clear 恢复动作解释。
3. **异常出在 3566 与相机之间的 USB3 链路（第⑦轮交叉验证后确认在 3566 主机侧，见下节）**：按触发节奏（低频）出帧时，3566 上的 bulk-IN 在 payload 随机位置失败（`EPIPE/-32` 后接 `EPROTO/-71`），随后 SDK 的 halt+clear 控制传输阻塞约 0.5–1s → 每次丢 4–7 个触发周期。
4. 满速连续出流时几乎不复现，说明 USB3 链路本身、带宽、线材、供电在当前状态下是够用的。

## 第⑦轮：本机（x86_64 PC）交叉验证（2026-12-02 18:20）

把同一台相机连同 Line2 触发线（仍接同一块触发板）挪到本机 Ubuntu x86_64 PC（经 USB3 Hub，5000M，MVS 5.1.1），跑同样的用例：

| 试验 | 本机结果 | 3566 结果 |
|---|---|---|
| LineStatusAll 20s | 400 边沿，50.001ms 方波 | 同（3700 边沿/185s） |
| 10Hz 外部触发 120s | **1200 帧，10.0fps，缺口 0，丢帧 0%** | 1540 帧/180s，缺口 29 次，丢 12.9% |
| usbmon EP03 统计 | 4800 次完成 = 1200 帧×4，错误仅 32×`ENOENT`（停流时 URB 出队，正常），**零 EPIPE/EPROTO** | 每次缺口都在随机字节处 `EPIPE(-32)` + 一串 `EPROTO(-71)` |

同一台相机、同一块触发板、同样的 10Hz 触发：本机 2 分钟零丢帧、零 USB 错误；3566 每 ~6 秒丢 0.7–1.2s。

### 结论更新

**故障在 RK3566 主机侧的 USB3 主机控制器/驱动，而不是相机固件、不是触发板、不是线材。** 之前在 3566 上看到的"相机端点在随机位置中止"，本质是 3566 侧 xHCI/DWC3 链路异常导致 URB 失败，SDK 随后 SET_FEATURE(CLEAR_HALT) 恢复（该控制传输在 3566 上要阻塞 0.5–1s，正是缺口时长）。

### 3566 侧下一步建议

1. 提高内核日志级别（`echo 8 > /proc/sys/kernel/printk`）后复跑，抓缺口时刻 dwc3/xhci 是否有 link training / port reset / U1U2 相关打印。
2. 换 USB3 口（bus 8）与 USB2 口各复测 120s：口无关 → 驱动/内核；仅在 SS 口复现 → SS PHY/链路。
3. 检查 Rockchip DWC3 已知问题与内核版本（5.10.226 定制内核），必要时升级/回退内核或加 xhci quirk。
4. **不要**用 USB2 口规避：10Hz × 1.25MB 对 480Mbps 的带宽余量不足，实测无法稳定 10Hz。

## 第⑧轮：满级内核日志 + 双 USB3 控制器 + 传输块大小（2026-12-02 晚）

### 试验

| 试验 | 条件 | 时长 |
|---|---|---|
| G 满级日志 | `dmesg -n 8`、清空 ring buffer，Bus 06 口取流 + usbmon/6t | 180s |
| H 换控制器 | 相机移到 **Bus 08（fcc00000.dwc3，usbdrd/OTG）**，同样 10Hz + usbmon/8t | 180s |
| I 传输块 128KB | `MV_USB_SetTransferSize(131072)`，Bus 08 | 120s |
| J 传输块 2MB | `MV_USB_SetTransferSize(2097152)`，Bus 08 | 120s |

### 结果

| 试验 | 帧数 | 丢帧率 | 缺口 | EP03 错误 |
|---|---|---|---|---|
| G Bus 06，默认 1MB | 1637/1800 | 9.1% | 29 | -32×33、-71×337、-2×12 |
| H Bus 08，默认 1MB | 1675/1800 | 6.9% | 21 | -32×41、-71×190、-2×12 |
| I Bus 08，128KB | 1094/1200 | 8.8% | 15 | 同上模式 |
| J Bus 08，2MB | 1106/1200 | 7.8% | 15 | 同上模式 |

补充观测：

1. **内核日志全程只有 3 行，且都是打开相机瞬间**的 `reset SuperSpeed`（x86 上同样存在），取流期间 **0 条 dwc3/xhci 报错、0 次断连**。说明故障不经过内核错误路径，是 bulk-IN 被设备/链路中止后由 SDK 自行恢复。
2. **两个口是不同 DWC3 控制器实例**：Bus 06 = `usbhost/fd000000.dwc3`，Bus 08 = `usbdrd/fcc00000.dwc3`。两者现象、丢帧率、错误码分布**完全一致** → 不是某个端口/PHY 个体，而是 RK3566 的 USB3 公共栈（内核 5.10.226 + Rockchip DWC3/xHCI 粘合层）。
3. **缺口与 halt/clear 一一对应**：Bus 06 是 29 缺口 / 29 次 `SET_FEATURE(ENDPOINT_HALT, 0x83)`；Bus 08 是 21 缺口 / 21 次，与缺口起点对齐偏差 <10ms。x86 侧抓包里只有 `CLEAR_FEATURE`、**没有 SET_FEATURE(HALT)**，进一步确认 SET_FEATURE(HALT) 是 3566 出错后的恢复动作。
4. **传输块大小无关**：128KB 与 2MB 丢帧率与默认 1MB 持平（8%–9%），排除“单个 1MB URB 过大”这一假设。
5. **`usbfs: did not claim interface 2` 告警是 SDK 通病**：本机 x86 上完全相同，与故障无关。

### 结论（第⑧轮）

同一台相机、同一触发板、同 10Hz 触发：
- RK3566 的两个 USB3 控制器（usbhost 与 OTG）都以相同概率在 bulk-IN 随机位置失败；
- 内核完全不报错，SDK 用 SET_FEATURE(HALT)+CLEAR_FEATURE 恢复，每次阻塞约 0.5–1s，造成 0.7–1.2s 断流；
- 调整传输块大小无效。

**根因收敛到 RK3566 的 USB3 主机栈（Rockchip 5.10.226 内核的 DWC3/xHCI 实现）与海康相机 bulk 传输的交互，而非相机、触发板、线材、端口或 USB 供电。**

### 补充：经 USB3 Hub 复测（同一 Bus 08 口）

在 Bus 08 与相机之间插入 VIA Labs USB3.0 Hub（相机枚举为 8-1.3，5000M）后：

| 条件 | 帧数 | 丢帧率 | 缺口 |
|---|---|---|---|
| 直连 Bus 08 | 1675/1800 | 6.9% | 21 |
| 经 USB3 Hub | 1526/1800 | **15.2%** | 42 |

- 同样是 `SET_FEATURE(ENDPOINT_HALT, 0x83)` 44 次 / `CLEAR_FEATURE` 45 次，失败模式完全相同；
- 加 Hub **没有改善，反而更差**（多了 `usb 8-1.3` 一跳，丢帧率翻倍）。

→ 排除“Hub 重新定时链路”的规避思路，也再次说明问题跟随 3566 主机栈而非链路形态。

## 第⑨轮：xHCI Tracepoint 捕获（2026-12-03）

### 背景

之前 usbmon 只能看到 URB 完成状态（EPIPE/EPROTO），无法看到 xHCI 控制器内部的 Completion Code。本轮启用 `xhci-hcd` tracepoint，直接观察 Event Ring 中的完成事件。

### 方法

1. 确认内核支持：`CONFIG_TRACING=y`、`CONFIG_USB_XHCI_HCD=y`、`CONFIG_DEBUG_FS=y`。
2. 启用 tracepoint：`xhci_handle_event`、`xhci_urb_giveback`、`xhci_handle_cmd_reset_ep`、`xhci_handle_cmd_set_deq_ep` 等。
3. 在生产服务 `hik_camera_publisher.py` 运行期间（CPU 95%、同时有 `colcon build` 84%）抓取约 10s 的 trace（trace buffer 8MB）。
4. 分析 Event Ring 中的 Completion Code 分布与故障序列。

### 结果

**Event Ring 完成事件分布**（1988 个事件）：

| Completion Code | 含义 | 数量 |
|---|---|---|
| Success | 成功 | 515 |
| Short Packet | 短包（正常，帧边界） | 483 |
| **USB Transaction Error** | **链路事务失败（Code 4 → EPROTO）** | **14** |
| **Stall Error** | **端点 STALL（Code 6 → EPIPE）** | **1** |

**单次故障链完整解码**（ts=71925.879，对应一次 700ms 断流）：

1. `71925.879343` — **首个真实错误 = `USB Transaction Error`**，发生在 1MB URB 中途的一个 16KB TD 上（`len 12288`）。端点上下文 `CErr 3` = 控制器已硬件重试 3 次仍失败。
2. `71925.879452` — 同一 TRB 报 **`Stall Error`**，端点进入 halt。
3. `71925.8796→.8812`（1.8ms 内）— 驱动对每个排队 URB 反复执行 **`Reset Endpoint` + `Set TR Dequeue Pointer`** 恢复命令（reset_ep×15、set_deq×11），把后续 URB 全部以错误 giveback（`actual=0`）。
4. `71925.8858` — 控制端点 ep0 开始活动 = SDK 的 SET_FEATURE/CLEAR_FEATURE。

### 结论（第⑨轮）

1. **usbmon 里看到的几百个 EPROTO 不是一百次独立链路错误**，而是 xHCI 驱动在首个 Transaction Error + Stall 后，对环上每个已排队 URB 做 reset/set_deq 恢复时的连锁 giveback。**真正的物理层错误只有开头那 1 个 Transaction Error（+1 Stall）**。
2. 按 Completion Code 判定表，这落在 **情况 B：USB Transaction Error（Code 4）**——既不是 Code 2（DMA/Buffer，会报 ENOSR，没出现），也不是 Code 5（TRB/Ring 损坏，会报 EILSEQ，没出现）。**xHCI Ring/DMA 路径可以排除**，方向收敛到 **USB3 链路层事务失败**（主机在 3 次重试内没收到有效包/ACK）。
3. **混杂因素**：这次 trace 是在重负载下抓的（`hik_camera_publisher.py` 占 95% CPU，同时有 `colcon build` 84%）。Transaction Error 可能是 DDR/AXI 争抢导致控制器没能及时取放数据。需要一次**空载复现**来区分"链路本身的问题" vs "负载导致的 QoS 饥饿"。
4. **DWC3 DebugFS 完全可用**（之前判断错了）：两个控制器都有 `regdump`、`lsp_dump`、`link_state`。可以在空载复现时同步抓 `GDBGLTSSM` 链路状态机快照，看链路是否掉出 U0。

### 剩余待验证

- 空载复现（停 `hik_camera_publisher` + `colcon build`），确认 Transaction Error 是否在空载下同样出现。
- 若空载仍复现，则指向 USB3 链路本身（PHY/信号质量/相机固件）；若空载不复现，则指向 DDR/QoS 争抢。
- 若指向链路本身，下一步需要 USB3 协议分析仪或 PHY 眼图调优。
- 若指向 QoS，下一步需要调整 Rockchip DDR/USB QoS 配置（参考 Rockchip USB 开发指南）。

## 第⑩轮：空载复现 + DWC3 LTSSM 连续采样（2026-12-03）

停掉 `hik_camera_publisher`、两个 `livox_ros_driver2_node` 与 `colcon build` 后，空载跑 `cam_mon4.py` 180s，同时抓 xHCI tracepoint 并以 50ms 周期轮询 `fd000000.dwc3/regdump` 的 `GDBGLTSSM`。

### 结果

- 帧数 1484/1800，**丢帧 17.6%**（空载照样复现，甚至更高）。
- dmesg 全程仅 3 行（开相机的 reset、`LPM exit latency is zeroed, disabling LPM`、usbfs claim 告警），无链路/控制器报错。
- **xHCI Completion Code 分布**（**已按 `analyze_xhci_trace.py` 对保存的原始 trace `/tmp/xhci_trace_idle.txt` 重新解码修正**，见第⑯轮；此处为修正后数字）：

| Completion Code（字符串） | 数量 | 数值 | 含义 |
|---|---|---|---|
| Success | 4481 | 1 | 正常 |
| Short Packet | 3474 | 13 | 帧边界短包（正常） |
| **USB Transaction Error** | **412** | **4** | 链路事务失败 → EPROTO |
| **Stall Error** | **41** | **6** | 端点 STALL → EPIPE |
| **Stopped** | **12** | **26** | Stop Endpoint 命令结果（恢复期） |
| **Context State Error** | **9** | **19** | 端点上下文状态异常（恢复竞态） |
| Data Buffer Error | 0 | 2 | — |
| TRB Error | 0 | 5 | — |

> **勘误（第⑯轮）**：本表早期版本曾写作 Success 4828 / Short Packet 3266 / Transaction Error 715 / Stall 52 / **Context State Error (13) 27** / Stopped 12。该版本有两个问题：① 数字无法由现存原始 trace 复现（来自另一次未保存的抓取或手工汇总）；② **Completion Code 数字标错**——Linux `xhci.h` 中 `COMP_SHORT_PACKET=13`、`COMP_CONTEXT_STATE_ERROR=19`、`COMP_STOPPED=26`，把 Context State Error 标成 13 会与"Short Packet 3266/3474"自相矛盾。以本表（原始 trace 重算）为准。

- 恢复命令：reset_ep×767、set_deq×563、stop_ep×39。
- **LTSSM 2442 个采样全程恒为 `0x40000042`（U0）**，断流瞬间链路状态机无任何变化。

### 结论（第⑩轮）

三个假设被同时排除，方向收敛：

1. **排除负载/QoS**：空载仍复现 715 次 Transaction Error、丢帧 17.6%，第⑨轮的 colcon build 混杂因素不成立。
2. **排除 DMA/Buffer 与 Ring 损坏**：`Data Buffer Error=0`、`TRB Error=0`，失败全是 Code 4/6/13。
3. **排除链路电源状态/重训练**：LTSSM 全程 U0 恒定，无 retraining、无 U1/U2、无掉链。

**根因收敛到 USB3 PHY 信号完整性（位级）**：链路保持 U0，但主机 bulk-IN 收到的数据包存在 CRC/协议错误，控制器重试 3 次（CErr 3）仍失败 → Transaction Error。这正是"眼图余量不足但不掉链"的典型特征，与瑞芯微 356x 量产专题中"USB3.0 TX 幅度/眼高达标边缘"一致。

### 下一步（按优先级）

1. **USB3 协议分析仪**：确认 Transaction Error 是主机侧 CRC 还是设备侧未响应/NAK 异常，区分"信号质量"与"相机固件时序"。
2. **PHY 眼图 + Rockchip USB SQ Tool 调优**：按官方指南测 TX 幅度/眼高，调 `phy-rockchip-naneng-combphy.c` 的 `rk3568_combphy_cfg()` USB3 分支（RX 自适应/TX pre-emphasis）。
3. **对照实验（低成本）**：换更短/带屏蔽更好的 USB3 线、加磁环、相机端改供电（已部分做过）——若眼图余量是临界问题，线材/接地改善应能降低 Transaction Error 计数（可用本 tracepoint 方法量化）。
4. **内核侧**：试 Rockchip 6.1 BSP 的 combphy 初始化参数差异。

## 第⑪轮：WiFi/蓝牙干扰假设的受控 A/B（2026-12-03）

板子改接有线（eth0=192.168.144.100），通过有线 SSH 操作避免关 WiFi 断连。假设：USB3 SuperSpeed 与 2.4GHz WiFi/BT 存在射频耦合，可能是 Transaction Error 来源。

方法：`rfkill block/unblock wifi` + 开 WiFi 时后台 `ping` 制造 2.4G 射频流量；`cam_ab.py` 跑 90s 触发采集 + xHCI tracepoint，统计 Transaction Error。off/on/off/on 交替 4 组。

| 运行 | WiFi | 帧数(满900) | Transaction Error | Stall | 丢帧 |
|---|---|---|---|---|---|
| off1 | 关 | 853 | 112 | 8 | 5.2% |
| on1 | 开 | 853 | 110 | 8 | 5.2% |
| off2 | 关 | 871 | 68 | 5 | 3.2% |
| on2 | 开 | 847 | 123 | 9 | 5.9% |

### 结论（第⑪轮）

**WiFi/蓝牙不是显著因素。** 受控交替对照下，开/关 WiFi 的 Transaction Error 速率与丢帧率无系统性差异（off1 112 ≈ on1 110；组内方差 68↔123 大于开关差异）。第⑩→⑪轮单样本看到的"715→412"是 run-to-run 噪声，非 WiFi 所致。

USB3↔2.4G 耦合物理上确实存在，但在本板本链路不是主因。主因仍是空载、关 WiFi 下都稳定复现的 USB3 PHY 位级 Transaction Error（LTSSM 全程 U0、无 Data Buffer/TRB 错误）。下一步仍按第⑩轮：协议分析仪 / PHY 眼图调优 / 线材屏蔽对照。

## 第⑫轮：换线对照（2026-12-03）

用户更换一条 USB3 线后，用 `cap_ab.sh` 跑 2×90s（关 WiFi）采集，对照旧线基线：

| 运行 | 线材 | 帧数(满900) | 丢帧 | Transaction Error |
|---|---|---|---|---|
| 旧线基线 | 原线 | 853–871 | 3–5% | ~110 |
| newc1 | 新线 | 48 | 94.7% | 130 |
| newc2 | 新线 | 245 | 72.8% | 851 |

### 结论（第⑫轮）

新线**显著更差**（丢帧从 ~5% 恶化到 70–95%），应换回原线或试更短、屏蔽更好的线。

但这是有价值的反向证据：**系统对线材质量高度敏感**——劣质线让 Transaction Error 暴增，正符合"USB3 PHY 信号完整性临界"的根因。原线已是较好的线（~5% 本底丢帧），那 5% 是板级 PHY/链路余量问题，不是线材。

### 换回原线复核（2026-12-03）

换回原线后再跑 2×90s（关 WiFi）：

| 运行 | 帧数(满900) | 丢帧 | Transaction Error |
|---|---|---|---|
| cur1 | 853 | 5.2% | 98 |
| cur2 | 847 | 5.9% | 126 |

恢复到原线基线（~850 帧 / ~5% / TE ~110），确认第⑫轮的高丢帧是那条劣质新线所致、可复现可逆。**~5% 本底丢帧为板级 USB3 PHY 余量，换线已无法进一步压低**，后续需走板端（更短优质线 / PHY 眼图调优 / 协议分析仪）。

## 第⑬轮：0.7s 空洞的精确拆解与"只掉 1 帧"方案（2026-12-03）

目标：错误若不可避，能否把每次 0.7s 空洞压到只丢 1 帧。用 usbmon + tracepoint 抓单次空洞的精确时间线（µs）：

```
1518710714–711157  一串 bulk-IN 失败 (-71 EPROTO)
1518711685  SET_FEATURE(ENDPOINT_HALT, ep=0x83) 提交
1519211998  SET_FEATURE 完成        ← 阻塞 500.3ms ★（空洞主体）
1519212352  CLEAR_FEATURE 提交
1519212915  CLEAR_FEATURE 完成      (0.56ms)
1519213286+ SDK 重新下发命令、重排队 URB  (~9ms)
1519222024+ bulk-IN 恢复出流
```

### 关键发现

1. **700ms 空洞里 500ms 全是 `SET_FEATURE(ENDPOINT_HALT)` 一条控制传输**——相机对"被要求 halt 端点"的命令响应耗时 500ms。SET_FEATURE 之后的真正恢复（CLEAR_FEATURE + 重排队 + 续流）只需约 10ms。
2. **与在途数据量无关**：传输块从 1MB 缩到 128KB，空洞时长几乎不变（gap_mean 0.75s→0.70s，gap_max 都 1.20s），证明这 500ms 不是"排空在途 URB"，而是相机对 SET_FEATURE(HALT) 的固有慢响应。
3. **相机在事务错误时已自行 STALL 端点**（trace 的 Stall Error / Code 6）。SDK 却又先 `SET_FEATURE(HALT)`（对已 halt 端点再 halt）——这步相机要 500ms 才回。标准 USB 恢复只需 `CLEAR_FEATURE`（`usb_clear_halt()`），不需要 SET_FEATURE(HALT)。

> **本结论已被第⑮轮修正**：第⑮轮用 `RAWCLEAR` 直接发原始 `CLEAR_FEATURE` 仍实测 ~495ms，跳过 clear 又无法恢复；因此 500ms **不能**归因于"SDK 多发的 SET_FEATURE(HALT)"。详见第⑮/⑯轮。

### 结论与方案

空洞是**主机侧恢复路径**问题（SDK 多做的 SET_FEATURE(HALT) 触发相机 500ms 慢响应），不是相机不出帧（空洞期间相机仍按 10Hz 触发、总线上有 1–2 帧数据）。因此**可压到 ~1 帧**：

1. **首选（最省事）**：向海康提单，附本时间线，问 SDK 能否配置为 clear-only 恢复 / 缩短该 500ms。
2. **真正修复**：用 libusb 自实现抓取与恢复——预排一批 EP03 URB；bulk-IN 返回 -EPIPE/-71 时**只发 `CLEAR_FEATURE(ENDPOINT_HALT)`（≈0.5ms）并立即重排，跳过 SET_FEATURE**。需自行解析 U3V 帧格式（52B leader + payload + 256KB + 32B trailer，已摸清）。预计空洞从 700ms → 10–20ms，只丢 1 帧。
3. **风险**：跳过 SET_FEATURE(HALT) 可能影响 bulk 数据翻转(toggle)同步，需实测连续错误下是否稳定；若 toggle 失步，改用一次轻量端点 reset 替代 SET_FEATURE。

## 外部案例调研（2026-12-02）
没有搜到与“RK3566 + 海康 MVS + 外部触发”完全相同的公开案例，但找到几类高度相似的证据：

1. **Arducam B0495（AR0234，USB3）在 RK3588（Orange Pi 5 Max）上流传输 10–276s 后必死**：dmesg 报 `-71 EPROTO`，需要重新插拔/USB reset 才能恢复；同一相机接普通笔记本 USB3 口可无限稳定运行。Arducam 官方回复：已知 Rockchip 平台 USB3 稳定性问题，**无固件修复计划**，建议改用 Jetson / Raspberry Pi 5；其折中方案是用 USB2 线强制降到 480Mbps（走 EHCI，绕过 xHCI），代价是分辨率/帧率受限。该案例是 UVC 等时传输，与本例 bulk 传输不同，但“Rockchip xHCI 与 USB3 工业相机不兼容、换 x86 就好”的结论一致。
2. **瑞芯微 356x 量产接口专题**：USB3.0 眼图 TX 幅度/眼高不达标是 RK356x 的常见量产问题，根因多为板级差分阻抗偏离 90Ω、走线不连续、连接器/线材；软件侧可调 `drivers/phy/rockchip/phy-rockchip-naneng-combphy.c` 的 `rk3568_combphy_cfg()` USB3 分支（SSC 展频 `0x1f<<2`、自适应 CTLE `0x0e<<2`、PLL KVCO `0x20<<2`、loop divider `0x32`、KVCO min + charge pump max `0xf0`），可配合寄存器在线读写 `0xfcc00424 / 0xfcc00430 / 0xfd000430` 做小幅校准。
3. **Rockchip USB SQ Tool（官方 PHY 调优工具）**：RK3566/RK3568 使用同一套 “RK3528 USB3.1 Tuning interface”，可调 TX driver voltage / swing / pre-emphasis，需要配合眼图逐步调整；官方强调参数并非越大越好。
4. **内核 quirk `XHCI_SG_TRB_CACHE_SIZE_QUIRK`**（Linux 6.6.17 起可由 xhci-plat 设备属性开启）：用于修复 Synopsys DWC3 xHCI 在 **SG 缓冲区**下的 XHC timeout。本例走 usbfs 非 SG，未必适用，但若升级内核可一并验证。
5. **TI 公开的 DWC3 bulk-IN 停滞报告**：已成功武装并被硬件确认的 bulk-IN 传输不产生完成事件，链路保持 U0、SOF 正常、GEVNTCOUNT 为 0 —— 属于控制器/硅片级事件环缺陷，与本例“出现 SET_FEATURE(HALT) 需要 ~490ms 才响应”的现象同类。

### 可尝试的解决方案（按可行性排序）

1. **向海康机器人技术支持提单**：附上本记录（usbmon 的 `SET_FEATURE(HALT) 0x83` 阻塞 ~490ms、EPIPE/EPROTO 分布、x86 对照零丢帧），询问是否有 MVS/SDK 参数（传输方式、URB 数量）或相机固件可规避。
2. **换主机平台**：已在 x86_64 上验证 120s 零丢帧；若项目允许，采集端改用 x86 或 Jetson 是最确定的方案。
3. **内核升级/回退**：当前 5.10.226 定制内核；可试 Rockchip 6.1 BSP（内含 xHCI/DWC3 修复），并验证 `XHCI_SG_TRB_CACHE_SIZE_QUIRK`。
4. **板级 USB3 信号质量整改 / PHY 调优**：用眼图确认 TX 幅度与眼高，必要时按官方 SQ Tool 调 `combphy` 参数（属硬件+驱动层，风险较高，需谨慎）。
5. **降低单帧带宽**：缩小 ROI/分辨率或换更省带宽的像素格式，减少每次 bulk 传输时长，可降低触发错误概率，但只是缓解。
6. 已排除：USB3 Hub（实测更差）、USB2 口（带宽不够 10Hz）、传输块大小调整（128KB/1MB/2MB 无差别）。

### 控制器归属与 PM 状态核实（对照 Radxa RK3588 海康案例）

外部调研建议确认相机连接的控制器并复测 LPM/Runtime PM，已在板上核实：

1. **两个 USB3 口的控制器映射**（`lsusb -t` + `/sys/bus/platform/drivers/xhci-hcd/`）：
   - Bus 06 = `usbhost/fd000000.dwc3` → `xhci-hcd.4.auto`（独立 USB3 Host）
   - Bus 08 = `usbdrd/fcc00000.dwc3` → `xhci-hcd.7.auto`（DRD/OTG 控制器）
   - 两节点 compatible 均为 `rockchip,rk3568-dwc3`；**Bus 08（OTG）实测协商 5000M**，“RK3566 的 DWC3 OTG 仅支持 USB2.0”在这块板/这棵设备树上不成立。
2. **两个 DWC3 实例（host + drd）故障模式完全一致**（第⑧轮 9.1% vs 6.9%，同为 EPIPE+EPROTO+SET_FEATURE(HALT)）→ 缺陷在**共享软件栈**（dwc3 core、xhci core、usbfs、naneng combphy 驱动）或共享硬件资源（DDR/QoS），而非某个控制器实例。
3. **实验 A（关 LPM/Runtime PM）已天然成立**：`6-1/power/control=on`、`runtime_status=active`；`power/` 目录**无 `usb3_hardware_lpm*` 文件**（内核未暴露该接口）。当前环境本来就满足“关闭 Runtime PM + 无 LPM”，无法再作为对照变量。
4. **实验 B（xHCI 内部错误）已完成**（第⑧轮 `dmesg -n 8` 全程 180s）：取流期间 **0 条内核日志**——无 TRB error、无 Event Ring 报错、无 port reset、无 controller halted；错误只在 usbfs URB 层返回 EPIPE/EPROTO。`CONFIG_USB_DWC3_DEBUG` 未编译，dwc3 debugfs 不可用。
5. **内核配置**：`CONFIG_USB_XHCI_PLATFORM=y`、`CONFIG_USB_DWC3_DUAL_ROLE=y`、`CONFIG_PHY_ROCKCHIP_NANENG_COMBO_PHY=y`。
6. Radxa 案例（RK3588+MV-CS050-10UC）与本案差异：其故障最终损坏设备状态机（异常 VID/PID、描述符异常、需物理拔插），本案每次 halt/clear 后即恢复、设备不脱机——本案故障更轻，仅低频触发下 bulk-IN 随机中止。其“关 LPM/Runtime PM”建议在板上无法实验，剩余可行方向为**实验 C：换 6.1 BSP 内核对比**。

## 建议下一步（原）

1. **交叉验证（最关键）**：把同一台相机 + 同一触发板接到**另一台主机/开发板**上跑 3 分钟 10Hz 触发；再换一台同型号相机接 3566。两次交叉即可判定是"相机个体固件问题"还是"3566 xHCI 与相机交互问题"。
2. **相机固件**：向海康确认 MV-CB013-A0UC-S 在低频触发下 bulk 被设备中止是否为已知问题，尝试升级/回退固件。
3. **临时规避**：`AcquisitionFrameRateEnable=False`（关闭相机内部限速）能显著改善，但对 10Hz 触发仍会复现，只能算缓解。
4. **代码修复**：`hik_camera_common.py` 里 dev_ts 应按 100MHz 解析（或直接统一用 host_ts），现在的时间戳结论都是按"数值×10 当 ns"换算的。

## 数据文件

- 板端 `~/cam_log.csv`：相机 300s 逐帧 `(dev_ts, host_ts)`
- 板端 `~/lidar_pkts.csv`：雷达 300s 逐包 `(host_ns, pkt_len)`
- 板端 `~/cam_log4.csv`、`~/line_edges.csv`、`~/cam_log_free.csv`、`~/cam_log_trig_norate.csv`：第⑥轮各试验原始数据
- 板端 `/tmp/usb6t.txt`、`/tmp/usb_duty.txt`、`/tmp/usb_free.txt`、`/tmp/usb_trig_norate.txt`：usbmon 文本抓到（`/sys/kernel/debug/usb/usbmon/6t`）
- 第⑧轮：`/tmp/usb_verbose.txt`（Bus 06）、`/tmp/usb8t_verbose.txt`（Bus 08）、`/tmp/dmesg_verbose.txt`、`/tmp/dmesg_verbose8.txt`；`~/cam_log_ts128k.csv`、`~/cam_log_ts2m.csv`；脚本 `~/cam_mon5.py`（可调传输块）、`/tmp/gap_halt2.py`、`/tmp/gap_halt8.py`
- 板端脚本：`~/usb_drop_monitor.py`、`~/lidar_udp_log.py`、`~/correlate.py`、`~/cam_mon4.py`、`~/probe_line2.py`、`~/line_analyze.py`、`~/usb_errstat.py`、`~/analyze_aligned.py`、`~/gap_ctrl.py`、`~/cam_ctrl.py`、`~/cam_duty.py`
- 注：板端没有 tcpdump/tshark，usbmon 一律用 debugfs 文本接口采集（`6t` 只打印每包前 32B，够用于判断有无流量）
- 第⑨/⑩轮 xHCI tracepoint：`/tmp/xhci_trace.txt`（重负载）、`/tmp/xhci_trace_idle.txt`（空载）、`/tmp/ltssm_idle.txt`（LTSSM 连续采样）、`/tmp/dmesg_idle.txt`；脚本 `/tmp/cap_xhci.sh`、`/tmp/cap_idle.sh`、`/tmp/analyze_xhci_trace.py`、`/tmp/trace_seq.py`
- 第⑪轮 WiFi A/B：`/home/ztl/cam_ab.py`、`/home/ztl/cap_ab.sh`、`/tmp/trace_{off1,on1,off2,on2}.txt`
- 第⑬轮空洞拆解：`/tmp/cap_hole.sh`、`/tmp/hole_trace.txt`、`/tmp/hole_usbmon.txt`、`/home/ztl/cam_hole.csv`、`/home/ztl/gap_ts1048576.csv`、`/home/ztl/gap_ts131072.csv`、`/tmp/gapdur.py`

## 第⑭轮：libusb 自实现抓取 + clear-only 快速恢复原型（2026-12-03）

### 目标

验证第⑬轮的方案：绕开 MVS SDK，用 libusb 自己抓 EP0x83、自己恢复，把每次 ~700ms 空洞压到 ~1 帧（100ms）。

### 原型设计（`tools/u3v_proto.py` + 板端 `/home/ztl/u3v_proto.py`）

1. **启动流重放**：从 `/tmp/bringup_usbmon.txt` 提取 SDK open→首帧的 **198 条 U3V WriteMem 控制写**（`55335643`="U3VC" magic，24B，EP0x01 OUT + EP0x81 IN 应答成对），存成 `/home/ztl/u3v_startup.py` 的 `WRITES` 列表。原型用 pyusb 逐条重放（每条写后读 EP81 应答），**不用 SDK** 即可把相机拉进触发出流状态。其中**第 195 条 = AcquisitionStart（地址 `0x00062004`，值 1）**，单独留作"重启取流"的杠杆。
2. **收流**：在 EP0x83 上阻塞式 `read(buf=1.25MB)`，一帧分 4 次读到（52B leader + 72472B payload + 4B + 32B trailer）。
3. **快速恢复**：读失败时先 `clear_halt(0x83)` 再重发 AcquisitionStart；若连续失败 4 次则重放全量 198 条启动流兜底，避免死循环。

### 结果（10Hz 外部触发，Bus 006 直连）

| 试验 | 帧数 | 错误事件 | 空洞 >150ms | 最大空口 |
|---|---|---|---|---|
| SDK 基线（第⑧轮 180s） | 1637/1800 | 每次缺口一次 halt/clear | 29 次 | 700–1200ms |
| 原型 60s | 600/600 | 0 | 0 | 91ms |
| 原型 90s | 900/900 | 0 | 0 | 90ms |
| 原型 120s（含 1× EIO） | ~1200/1200 | 1 | **0** | 93ms |
| 原型 300s（首轮，含 2×EPIPE） | ~2990/3000 | 2 | 2（802/402ms） | 802ms |
| 原型 300s（终版，含 1× EIO） | **~2995/3000** | **1** | **1（600ms）** | 600ms |

### 关键结论

> **重要条件差异（第⑯轮补充）**：第⑭轮 CSV（`/tmp/u3v_final.csv`）每次 read 的长度只有 `52 / 72472 / 4 / 32`，即该轮**每帧 payload 仅 72,472 B**（10Hz 下约 0.72 MB/s），而生产配置（1280×1024 BayerGB8）每帧 payload 为 **1,310,720 B**（约 13 MB/s），相差约 18 倍。因此**不能把第⑭轮的"几乎无错误"直接外推到生产配置**——它的低错误率可能来自更小的传输负载/不同分辨率，而非单纯"单块阻塞读取"这一形态。补充核查：现在重放同一 `u3v_startup.py` 后读一帧 52B leader，解码为 `offset0x20=1280(H) / 0x24=1024 / 0x1c=0x0108000a(BayerGB8)`，即当前相机已是 1280×1024；说明第⑭轮的 72,472B 运行处于另一次（更小分辨率/不同相机状态）条件下，必须在 1280×1024 下重跑才能与生产对比。

1. **错误率骤降 ~50 倍**：SDK 深队列（预排 10 个 1MB URB）下丢帧 5–17%（每 ~6s 一次空洞）；原型"单块阻塞收流"300s 仅 1–2 次错误（≈0.05%），接近 x86 水平。说明 SDK 的在途队列深度会显著放大 RK3566 链路的事务错误概率。
2. **EPIPE（端点真 stall）恢复成功压到 ~1 帧**：`clear_halt` 约 10ms、随后重发 AcquisitionStart，实测空洞 ≈100ms（只丢 1 帧），**完全达成"只掉一帧"的目标**。
3. **EIO（-5）恢复仍偶发 600ms**：EIO 路径下 `clear_halt` 控制传输会**阻塞 ~500ms**（与第⑬轮 SDK 的 SET_FEATURE 阻塞同源——相机对端点复位类控制请求慢响应）。这属于相机固件行为，软件侧无法再压缩，但 EIO 极罕见（300s 内 0–1 次）。
4. **toggle 同步稳定**：连续多次 `clear_halt` 后 bulk 数据翻转未失步，恢复后立即有正确帧头（52B leader）到达，不需要整端点 reset。

### 结论与建议

- **方案可行**：libusb 自抓 + clear-only 恢复，能把"每 ~6 秒 0.7s 空洞"降到"每几分钟一次 ~0.6s、且绝大多数错误只丢 1 帧"，是对 SDK 抓取路径的实质性改进。
- **剩余天花板在相机固件**：不论 SDK 还是自实现，只要端点进入错误态、需要 clear/复位控制传输，相机就要 ~500ms 才回。要从根上消除，仍需：①向海康提单询问该 500ms 是否可配；②或彻底消除链路上的事务错误（第⑩轮已定位为 RK3566 USB3 PHY 信号余量，需硬件/PHY 调优）。
- **集成建议**：若用于生产，可在 `hik_camera_common.py` 旁挂一个"仅出错时接管"的恢复器；但更简单的做法是直接把抓取循环换成原型形态（单块阻塞收流 + clear_halt + 重发 AcquisitionStart），错误恢复路径完全由自己掌控。

### 数据文件（第⑭轮）

- 原型脚本：`tools/u3v_proto.py`（本机源）、`/home/ztl/u3v_proto.py`（板端运行）
- 启动流数据：`/home/ztl/u3v_startup.py`（198 条 WriteMem 十六进制）
- 采集结果：`/tmp/u3v_60.csv`、`/tmp/u3v_90.csv`、`/tmp/u3v_120d.csv`、`/tmp/u3v_300.csv`、`/tmp/u3v_300b.csv`、`/tmp/u3v_final.csv`（列：`ts_ns,nbytes,status`）
- 分析脚本：`/tmp/gap.py`（空洞统计）、`/tmp/tl2.py`（错误邻域时间线）、`/tmp/win.py`（干净窗口）

## 第⑮轮：C 语言 libusb 探针复刻 SDK 序列 + 恢复延迟逐项拆解（2026-12-03）

### 目标

第⑭轮的 pyusb 原型用"单块阻塞收流"，无法与 SDK 的"多 URB 流水线"直接对比。本轮用 C + libusb 写一个**完全复刻 SDK URB 布局**的探针 `/tmp/u3v_sdkseq.c`，在同一布局下逐项拆解出错后的恢复耗时，判断能否把空洞压到 1 帧。

### 探针能力（`/tmp/u3v_sdkseq.c`，板端编译）

- 复刻 SDK 开场：厂商请求 `0x31/0x0028` → `SET_CONFIGURATION(1)` → 逐条 U3V WriteMem（0x30800/0x30610 pixel format/0x30360 W/0x303a0 H/0x30b04 exposure/0x308d8 0x30918 0x30840 触发/0x62018 leader/0x6202c trailer/0x6201c xfer/0x62020 count/0x62024 final1/0x62028 finalN/0x62004 arm/0x30804 start）。
- 数据 EP0x83，多块流水线：每帧 = leader + N 个 payload 块 + final + trailer，`nper` 个 URB × `NS` 个 slot。
- 环境变量：`AW/AH` 分辨率、`TRIG` 触发模式、`CH` 单块大小、`LS/TS` leader/trailer 请求长度、`NS` 流水线 slot 数、`RECOV`(0/2/3/4/5) 恢复变体、`RAWCLEAR`、`STOPVAL`、`NO30800`、`ARVMODE`。
- 编译：`gcc -O2 -o /tmp/u3v_sdkseq /tmp/u3v_sdkseq.c -lusb-1.0`。

### 基线（1280×1024 BayerGB8，10Hz 外触发，payload=1310720B）

- 6s/60s 均稳定出流，每帧 payload 恒 1310720，`max_gap` 正常时 100.3ms（=1 帧）。
- 60s 基线约 3~7 个空洞，每个 ~600ms。

### 恢复耗时逐项拆解（每次空洞）

单次 60s 内典型一条：

```
RECOVERY total=595ms  drain=2ms  stop=0  clear=495ms  wm=8ms  sub=2ms  dev_resync=85ms
```

| 阶段 | 耗时 | 说明 |
|---|---|---|
| drain | ~2ms | 取消/回收在途 URB |
| **clear_halt（EP0x83）** | **~495ms（偶发 ~1s）** | 出错后第一笔控制传输成功返回（rc=0），但设备延迟 0.5~1s 才应答 |
| wm（arm + AcquisitionStart） | ~8ms | 两条 WriteMem |
| submit | ~2ms | 重新提交流水线 URB |
| dev_resync | ~85ms | 等下一个 10Hz 触发边沿 + 首帧传输 |

### 恢复旁路验证（均无法压缩总时长）

| 变体 | 做法 | 结果 |
|---|---|---|
| RECOV=3 | 跳过 clear，只 arm+start | 失败：ep 保持 halted，30s 内 13743 次错误、仅 33 帧 |
| RECOV=4 | 用厂商请求 `0x31/0x0028` 替代 clear | 失败：30s 17457 错误、0 帧 |
| RECOV=5 | 先 AcquisitionStop 再 clear | stop 自身卡 ~500ms，随后 clear 仅 448µs → 总时长不变 |
| RAWCLEAR | 原始 `control_transfer(0x02,0x01,0,EP)` 替代 `libusb_clear_halt` | 耗时相同 ~495ms，排除 libusb 内部开销 |
| 先提交 URB 再 start | 调整恢复顺序 | dev_resync 仍 ~85ms（本质是等触发相位），总时长不变 |

**结论**：clear 控制传输返回 rc=0（成功），但设备在 stall 后 0.5~1s 才应答；该延迟与 clear 的具体实现、请求类型、先后顺序无关，Host 侧无法压缩（见第⑯轮）。

### 实验 B：改小单次 Payload 传输长度（TRIG=1，60s/组）

| CH（单块） | 布局 nper | frames/60s | holes/60s | 恢复 |
|---|---|---|---|---|
| 65536 | 22 | 558 | 7 | ~595ms |
| 131072 | 12 | 582 | 3 | ~595ms |
| 262144 | 7 | 546 | 9 | ~595ms |
| 1048576 | 4 | 571~594 | 3~4 | ~595ms |

- payload 在所有 CH 下均恒为 1310720，布局正确。
- **小分块不减少 stall**；128K 与 1MB 相当，64K/256K 更差。分块大小不是杠杆。

### 流水线深度 / URB 精确长度（60s/组）

| 变量 | 设置 | holes/60s |
|---|---|---|
| NS | 1 / 2 / 3 | 6 / 5 / 1~6（方差极大） |
| NS | 4 / 6 / 8 | 7 / 5 / 5 |
| leader/trailer 请求长度 | 52 / 32（精确等于设备声明值） | 3 |

- 加深队列（NS 到 8）不降低 stall 频率；方差主导（同配置 1~9 次/60s）。

### 决定性对照：原厂 MVS SDK 同样丢帧（`/tmp/sdkgap.py`）

同一相机、同样 10Hz 外触发，用 SDK `MV_CC_GetOneFrameTimeout` 连续取流 60s：

```
SDK frames=564 errs=0 holes=7 max_gap_ms=704.2   （每个洞 ~701~704ms）
```

- **SDK 自己也是每 ~10s 一次 ~700ms 空洞**，且比自研探针（595ms）更慢约 105ms（≈1 帧）。
- 说明 stall 是相机固件/USB 链路层面的固有行为，**不是自研实现的缺陷**。

### 本轮结论

1. **恢复下限 ~595ms 无法在 Host 侧压缩**：clear 实测 rc=0 成功、耗时 495ms（偶发 ~1000ms，见第⑯轮），是**设备应答延迟**而非主机超时；再加 85ms 等触发与 ~15ms 控制，三者都已被逐项验证到极限。
2. **实验 A（同步/异步、Aravis 路径）已排除**：Aravis 0.8.20 在相同寄存器/URB 布局下 0 帧，差异在 Aravis 自身 stream 路径。
3. **实验 B（改小 Payload 长度）无效**：不减少 stall。
4. **原厂 SDK 也以 ~700ms/次的频率丢帧** → 空洞的根因不在取流软件；要真正压到 1 帧必须消除 stall 本身（相机固件/链路层）。
5. 第⑭轮"EPIPE 可压到 ~1 帧 / clear_halt 仅 ~10ms"的结论**未能在多 URB 流水线复现**：本探针下 clear_halt 稳定 ~495ms。差异可能来自 pyusb 单块阻塞收流路径与 SDK 式流水线的错误类型不同，需以本轮数据为准。

### 数据文件（第⑮轮）

- 探针源码：`/tmp/u3v_sdkseq.c`；板端二进制：`/tmp/u3v_sdkseq`
- SDK 对照脚本：`/tmp/sdkgap.py`
- 典型抓包：`/tmp/live.txt`(SDK成功会话)、`/tmp/arvmon2-4.txt`(Aravis)、`/tmp/sdkseq1.txt`、`/tmp/sdkseq2.txt`
- 辅助：`/tmp/capmon.sh`(usbmon 6t)、`/tmp/who.py`(SDK 单帧元数据)

## 第⑯轮：勘误与关键歧义复核（2026-12-03）

针对第⑩/⑬/⑭/⑮轮遗留的四处歧义做了复核，结论如下（前文已就地标注部分修正）。

### 1. xHCI Completion Code 解码错误（已修正）

原 `analyze_xhci_trace.py` **并未做数字解码**，只统计 `xhci_handle_event` 的 `status '...'` 字符串。文档第⑩轮表中的数字曾被手工映射为 Code 12/13，与 Linux 定义不符：

| 字符串 | 正确数值（Linux `xhci.h`） | 第⑩轮原标注 |
|---|---|---|
| Short Packet | **13** | —（另列 3266，自相矛盾） |
| Endpoint Not Enabled Error | 12 | 被标为 Stopped |
| Short Packet | 13 | 被标为 Context State Error |
| Context State Error | **19** | 未列出 |
| Stopped | **26** | 写成 12 |

已重写脚本为**按字符串→数值映射**（`/tmp/analyze_xhci_trace.py`），对现存原始 trace 重算：

```
/tmp/xhci_trace.txt（第⑨轮，10s，重负载）
  Success 515 | Short Packet 483(13) | USB Transaction Error 14(4) | Stall Error 1(6)

/tmp/xhci_trace_idle.txt（第⑩轮，空载）
  Success 4481 | Short Packet 3474(13) | USB Transaction Error 412(4)
  | Stall Error 41(6) | Stopped 12(26) | Context State Error 9(19)
```

- 第⑩轮原表（4828/3266/715/52/27/12）**无法由现存 trace 复现**（来自另一次未保存的抓取或手工汇总），已在第⑩轮就地改为上表。
- 修正后定性结论不变：**Code 4（Transaction Error）是主体，Code 6（Stall）次之，Context State Error 仅 9 次（非 27）**；Code 2（Data Buffer）、Code 5（TRB）仍为 0。

### 2. 第⑭轮 72,472B 的含义（条件不一致）

- `/tmp/u3v_final.csv` 每次 read 长度仅 `52 / 72472 / 4 / 32` → 该轮**每帧 payload = 72,472 B**（10Hz ≈ 0.72 MB/s）。
- 生产 1280×1024 BayerGB8 每帧 payload = **1,310,720 B**（≈13 MB/s），**相差约 18 倍**。
- 现在重放同一 `u3v_startup.py` 后读一帧 52B leader 解码为 `0x20=1280 / 0x24=1024 / 0x1c=0x0108000a`，即当前已是 1280×1024 → 说明第⑭轮是在**另一次更小分辨率/不同相机状态**下跑的，其"几乎无错误"**不能**外推到生产。

### 3. 495ms 的性质：是设备应答延迟，不是主机超时

给探针 `recover()` 增加 clear 返回码打印后，60s 抓到 3 次失败：

```
CLEAR rc=0 raw=0 elapsed=494720us → RECOVERY total=594768us
CLEAR rc=0 raw=0 elapsed=999756us → RECOVERY total=1098584us
CLEAR rc=0 raw=0 elapsed=499456us → RECOVERY total=595375us
```

- `rc=0` 表示 `CLEAR_FEATURE` **控制传输成功完成**（不是返回 -7 超时），且 `libusb_clear_halt` 与 `RAWCLEAR` 行为一致。
- 因此 ~495ms 是**设备实际应答延迟**，不是主机侧 500ms 超时（Linux `USB_CTRL_SET_TIMEOUT` 为 5000ms）。
- 但**不是"固定 500ms"**：本次还观测到一次 **~1000ms**。所以更准确的说法是"设备在 stall 后 0.5~1s 才完成 CLEAR_FEATURE"。仍需一次 usbmon 抓 SETUP/STATUS 阶段 + EP0 完成码，确认这 0.5~1s 是设备固件延迟还是 EP0 调度延迟。

### 4. 第⑬轮"SET_FEATURE 导致 500ms"已被推翻

`RAWCLEAR` 直接发原始 `CLEAR_FEATURE` 仍为 ~495ms（见上），跳过 clear 又无法恢复 → **500ms 与 SDK 是否多发 SET_FEATURE 无关**。第⑬轮结论已在原处标注修正。

### 5. 当前仍成立的结论 / 不成立的结论

成立：
- RK3566 主机侧可重复出现 USB3 事务失败（Code 4 为主），对线材与采集传输形态敏感；空载仍复现（第⑩轮）。
- 多 URB 流水线（SDK 与自研探针）都会频繁出现 ~600–1100ms 空洞。

不成立/待定：
- ❌ "故障率是这台 RK3566+相机的固有硬件故障率"——第⑭轮虽有低错误率，但在不同（更小）分辨率下测得，**不能**据此证明"单块阻塞读取能消除错误"。
- ⏳ "队列深度/URB 提交时序/传输布局 哪一项诱发 Code 4"——第⑮轮 NS=1..8 无单调关系、60s 样本方差大，**尚未拆分**。
- ⏳ "PHY 眼图余量不足"——Code 4 是宽泛类别（超时/CRC/DPP/Bad PID 都可能），LTSSM 恒 U0 只能说明未掉链，**不能单独证明 PHY**。

### 建议下一步（按本修正后优先级）

1. **同配置（1280×1024、10Hz、同启动寄存器）做"单块阻塞 vs 多 URB 流水线"对照**，每组 ≥10 分钟、交替多轮；统计 **Transaction Error / 每万次 URB**，而非仅帧丢失率。这是唯一能验证"采集形态是否真的改变错误率"的实验。
2. 抓一次失败时 usbmon 的 CLEAR_FEATURE SETUP/STATUS + EP0 完成码，确认 0.5~1s 是设备固件还是 EP0 调度。
3. 上述两项完成前，不建议升级内核或购买协议分析仪。

## 第⑰轮：采集形态对照的关键前提——1 个在途 URB 无法发满帧（2026-12-03）

为做"单块阻塞 vs 多 URB 流水线"的同配置对照，给探针加了顺序模式（同一异步 API，但只保留 1 个在途 URB）。结果暴露一个决定性事实：

- **只保留 1 个在途 URB 时，设备每帧只发 72,476 B**（与第⑭轮 pyusb 的 72,472 B 完全一致）；**切回 NS=2 立刻发满 1,310,720 B**。payload 大小竟取决于主机预排队深度。
- 因此第⑭轮的"几乎无错误"**不是"单块阻塞更优"**，而是它实际只收到约 5.5% 的帧数据（≈0.72 MB/s），**低错误率来自低吞吐**。第⑯轮对第⑭轮的"条件不一致"判断由此闭环。
- 推论：要接收完整 1280×1024 帧，**必须 ≥2 个在途 URB 流水线**；"1 URB 在途"不是可用的对照形态。

10s 冒烟（1280×1024，均发满 1310720）：

```
NS=2: frames=100 errs=8  holes=0 payload=1310720/1310720 urbs=408 err_per_10k=196
NS=3: frames=88  errs=36 holes=2 payload=1310720/1310720 urbs=390 err_per_10k=923
```

（方差大，需长时对照。）

### 10 分钟交替对照结果（1280×1024，10Hz，payload 全部 1,310,720）

| 轮次 | 配置 | 在途 URB | frames/600s | errs | holes | err/万 URB | recoveries | 恢复均值 | 恢复最大 |
|---|---|---|---|---|---|---|---|---|---|
| R1 | NS=2 | 8 | 5747 | 323 | 42 | 138.3 | 44 | 572.9ms | 598.9ms |
| R1 | NS=3 | 12 | 5850 | 251 | 24 | 106.0 | 25 | 595.6ms | 1096.1ms |
| R2 | NS=2 | 8 | 5885 | 164 | 19 | 69.1 | 21 | 547.4ms | 599.3ms |
| R2 | NS=3 | 12 | 5851 | 223 | 24 | 94.3 | 24 | 617.0ms | 1094.6ms |
| 均值 | NS=2 | 8 | 5816 | — | 30.5 | 103.7 | — | — | — |
| 均值 | NS=3 | 12 | 5851 | — | 24.0 | 100.1 | — | — | — |

### 结论

1. **在途 URB 深度（8 vs 12）对 Transaction Error 率无显著影响**：err/万 URB 均值 103.7 vs 100.1，落在轮间方差内（NS=2 单轮 69~138）。**排队深度不是杠杆。**
2. **两种配置都稳定接收约 97% 帧**（5816~5851 / 6000），每 **14~31s** 出现一次 **~600ms 空洞**（≈6 帧），对应 holes×6 的帧损失。
3. **恢复耗时 ~550~620ms（rc=0 成功）**，NS=3 偶发 ~1.1s 长尾；与第⑮/⑯轮一致。
4. 结合第⑰轮前提：**"单块阻塞低错误率"是低吞吐假象**（1 URB 在途只收 72KB/帧）。因此 1280×1024 满帧条件下，**不存在"更优的采集形态"**——错误由设备/链路/触发条件主导，host 侧提交方式改变不了错误率。
5. 要把空洞从 ~6 帧压到 ~1 帧，**必须消除 stall 本身**（链路/固件/LPM/线材/供电层），或改由应用层容忍；host 软件路线已到边界。

> **本条已被第⑱轮推翻**：host 软件路线没有到边界，`MV_CC_SetImageNodeNum` 是此前 17 轮从未扫描过的变量。

## 第⑱轮：板上 MVS 直读 + `MV_CC_SetImageNodeNum` 决定性实验（2026-12-08）

### 前提更正

本轮重新核对了设备树：`compatible = rockchip,rk3568-evb8-lp4-v10 / rockchip,rk3568`，
`model = ztl, A568`，4 核，kernel `5.10.226 #169`。前文统称的"3566"实为 **rk3568** 平台，
不影响此前各项观测，但后续引用请以 rk3568 为准。相机仍在 `Bus 006 Device 002 (2bdf:0001)`、
`6-1 speed=5000M`。

### 方法（无示波器，全部用板上 `/opt/MVS` 读取）

1. 读 GenICam 节点值；从 SDK XML 缓存
   （`/opt/MVS/MVFG/GenICam/xml/cache/...Hikrobot#U3V#MV-CB013-A0UC-S#V2.0.21....zip`
   解出 `Hikrobot_U3V_Vision_1_V2_0_21.xml`）枚举相机支持的全部节点。
2. `MV_CC_GetAllMatchInfo(MV_MATCH_TYPE_USB_DETECT)` 读 host 侧
   `nReceivedFrameCount` / `nErrorFrameCount`。
3. `MV_CC_RegisterEventCallBackEx` 订阅 `Line2RisingEdge / FrameStart /
   FrameStartOverTrigger / OverRun / StreamTransferOverflow` 等事件。
4. 裸 MVS 取帧探针（**不接 ROS、不做颜色转换、不发布**），做参数 A/B。

### 相机侧静态读数

| 节点 | 值 |
|---|---|
| `TriggerMode` / `TriggerSource` / `TriggerActivation` | 1(On) / 13(Line2) / 0(RisingEdge) |
| `TriggerDelay` | 0 |
| `LineDebouncerTime`（Line2、Line5） | 50 µs |
| `ResultingFrameRate` / `AcquisitionFrameRate` | 61.76 / 88.5 fps |
| `Width×Height` / `PayloadSize` | 1280×1024 / 1,310,720 B |
| `TransferCurrentTransferQueueCount` / `MaxTransferQueueCount` | 20 / 20，block 1,310,720 |
| `U3VSIPayloadTransferCount` / `TransferQueueOverFlowCount` | 0 / 0 |
| `DeviceTimestampIncrement` | 10（100 MHz，1 tick = 10 ns，印证第①条 dev_ts 换算） |

### 关键观测

1. **相机→USB→SDK→应用这一段不丢帧**：`nReceivedFrameCount` 与应用 `MV_CC_GetImageBuffer`
   实际拿到的帧数逐次完全相等（534=534、569=569、401=401），`nErrorFrameCount` 仅 9–12。
2. **与触发信号无关**：`TriggerSource=Software`、主机按 100 ms 绝对周期发 600 次
   `TriggerSoftware`，仍收 569 帧（丢 5.2%）→ 再次确认第⑥轮"触发板无罪"。
3. **缺口恒为整触发周期**：间隔直方图众数为 1 个周期，缺失集中在 7（700 ms），
   偶发 12/13/19；**从未出现 2–6 个周期的小缺口**。这与第⑬/⑮轮"恢复耗时 ~600 ms"吻合。
4. **事件通道不能当计数器用**：一次 60 s 运行收到 415 帧，却只上报 351 个 Line2 上升沿
   （帧数 > 沿数，物理不可能），且 28–31 s 期间帧仍按 10/s 到达而沿计数冻结在 181。
   事件流自身会停摆数秒，放弃该方案。
5. **相机 Counter 不可用**：只有 Counter0；`CounterReset` 返回 0x80000106（GC_ACCESS）、
   `CounterEventActivation` / `CounterDuration` 返回 0x80000109（节点不存在）、
   `EventSource` 选 `Counter1/Counter2` 返回 0x80000003。无法用相机计数器做"软示波器"。
6. **排除项**（40–45 s 裸探针，10 Hz 外触发）：

| 变量 | 取值 | 丢帧 |
|---|---|---|
| 基线 exp=9900 µs / debounce=50 µs | — | 35.92% |
| `LineDebouncerTime` | 0 | 41.11%（更差） |
| `TriggerDelay` | 5000 µs | 30.67% |
| 曝光 | 3000 µs | 28.44% |
| `/dev/cpu_dma_latency=0`（禁深度 idle） | 板上仅有 WFI 1 µs 与 cpu-sleep 220 µs | 500/600，未改善 |
| USB 电源 | `6-1 power/control=on`、`runtime_status=active` | 本来就没挂起 |
| 软件 AE | 关闭 | 无改善 |

### 决定性实验：只改 SDK 图像节点数

同一紧取帧循环、同一外部 10 Hz 硬触发、9.9 ms 曝光、1280×1024 满帧 payload（1,310,720 B）：

| `MV_CC_SetImageNodeNum` | 40 s 结果 | USB 错误帧 | 取帧超时 |
|---|---|---|---|
| 默认（10） | 丢 **22.25%** | 有 | 有 |
| 32 | 丢 10.50% | 少量 | 少量 |
| **100** | **401 / 400 帧，丢 0%，0 缺口** | **0** | **0** |
| 默认节点数 + 每帧 `usleep(20ms)` | 丢 3.00% | — | — |

反向对照组说明这不是"取帧太快"造成的假象：放慢取帧反而更好，符合
"缓冲回收被拖住 → 相机在无可用缓冲时按整触发周期丢弃"的形态。

### 对前几轮结论的修正

1. **第⑰轮结论 4 作废**："1280×1024 满帧条件下不存在更优的采集形态、host 软件路线已到边界"
   —— 本轮在同一满帧 payload、同一触发条件下，仅改 SDK 图像节点数就做到 40 s 零丢失、零 USB 错误帧。
2. **第⑥轮（sdkgap）基线条件缺失变量**：`/tmp/sdkgap.py` 测到"原厂 SDK 也每 ~10 s 一次 ~700 ms 空洞"，
   用的是 SDK 默认节点数 10；该变量此前从未进入扫描空间。
3. **第⑰轮"队列深度不是杠杆"需限定范围**：NS=8 vs NS=12 确实无差异，但 10 → 100 是强杠杆，
   原结论只在 8–12 这个过窄的区间成立。
4. **仍然成立**：设备进入 stall 后 0.5–1 s 才完成 `CLEAR_FEATURE`（第⑮/⑯轮）。本轮的意义是
   **把触发该恢复路径的概率从"每 6–14 s 一次"降到"裸探针下未观测到"**，即空洞频率是 host 侧可控的，
   而不必先去动 PHY/内核/固件。

### 生产链路验证（域 93，同话题/同 QoS/eMMC 落盘，120 s bag）

| 配置 | 帧数/时长 | 丢失 | 缺口时刻 |
|---|---|---|---|
| 修复前（默认 10 节点，普通优先级） | 1086 / 115.39 s | **5.97%** | 10 次 |
| nodeNum=100 | 1141 / 118.69 s | **3.96%** | 14.8 / 73.6 / 75.0 / 92.9 / 99.3 / 108.2 s |
| nodeNum=100 + `chrt -f 50` | 1141 / 116.89 s | **2.48%** | 34.2 / 63.4 / 92.1 s |
| nodeNum=100 + RT + 关软件 AE | 1130 / 117.09 s | 3.58% | 5 次 |

- 关 AE 无改善（2.48% vs 3.58% 在轮间噪声内）→ AE 控制写不是残留原因。
- **残留丢失归因于节点自身**：每帧 `cvtColor`/LUT/SHM 写/DDS 发布挤占 SDK 缓冲回收，
  与"默认节点数 + 每帧睡 20 ms 反而更好"方向一致。
- **关键现象已消除**：修复前"越录越密"，修复后缺口在 34/63/92 s 均匀散布，无随时长累积的形态。
- 同期对照：雷达 `CustomMsg` 各次运行均 0 缺口；IMU 仍有 1.87–2.38% 的 12–35 ms 抖动（独立、量级更小的问题）。

### 已落地改动

| 位置 | 改动 |
|---|---|
| `tools/hik_camera_cpp/src/hik_camera_publisher.cpp` | `MV_CC_StartGrabbing` 前 `MV_CC_SetImageNodeNum(cam_, 100)`，失败仅告警降级 |
| `tools/visual_a_live.sh` | 相机启动改为 `nohup ${CAM_RT} "$HIK_CPP" ...`，`CAM_RT="chrt -f 50"`；无 RT 权限时自动降级并打 warn |
| `tools/fast_livo.service` | `LimitRTPRIO=50`、`LimitMEMLOCK=infinity` |
| 板端 `/etc/security/limits.d/90-hik-rt.conf` | `ztl - rtprio 50`、`ztl - memlock unlimited`（免 sudo 即可 chrt，已验证 `chrt -f 50 true` 成功） |

**前置条件（重要）**：节点数与 `usbfs_memory_mb` 强耦合。每帧 payload 1,310,720 B，
100 节点需约 131 MB USB 相干内存；内核默认 `usbfs_memory_mb=16` 时
`MV_CC_SetImageNodeNum(100)` 直接返回失败，本节点只告警不中断、会静默退回 10 节点。
本机该值由第③轮落地的 `mvs-tune.service` 置为 2000（本轮复核 `cat
/sys/module/usbcore/parameters/usbfs_memory_mb` = 2000、服务 `enabled`），
且 `/tmp/cam_prod4.log` 中无 `SetImageNodeNum 失败` 告警 ⇒ 100 节点确实生效。
SDK 默认 10 节点 ≈ 13.1 MB 与 16 MB 内核默认值吻合，可解释该默认值的来历（**推测，未向海康确认**）。
本轮全部 nodeNum A/B 与此前 17 轮均在 `usbfs_memory_mb=2000` 下取得，条件一致、组间可比。

### 剩余风险与下一步

1. **未在全栈下实测**：上表是"相机+雷达+录包"。生产 live 模式（SHM-only、不发布 DDS 大图）开销更小，
   预计丢帧低于 2.48%，但 FIFO 50 抢占 `visual_a_app`（SCHED_OTHER）的组合未验证。
   若算法吞吐受影响，把 `CAM_RT` 降到 `-f 10` 即可，只需压过普通线程。
2. 裸探针已 0 丢失，生产仍有 2.48% → 若要继续压，方向是**降低节点每帧开销**
   （把 cvtColor/LUT 移到独立线程、或干脆 SHM-only），而不是回到 PHY/内核路线。
3. 值得向海康确认：MVS aarch64 默认 `ImageNodeNum=10` 的依据、推荐值，以及节点耗尽时
   相机侧是否有可查询的丢弃计数（本轮 `OverRun` / `StreamTransferOverflow` 事件均不可靠）。

### 数据文件（第⑱轮）

- 探针源码：`/tmp/probe.cpp`（模式 `nodes | run <sec> | sw <sec>`）、`/tmp/probe2.cpp`（事件订阅）、
  `/tmp/probe3.cpp`（参数 A/B：`probe3 <sec> <exposure_us> <trigger_delay_us> <debounce_us> [nodeNum] [sleepUs]`）
- 编译：`g++ -O2 -o /tmp/probe /tmp/probe.cpp -I/opt/MVS/include -L/opt/MVS/lib/aarch64 -lMvCameraControl -Wl,-rpath,/opt/MVS/lib/aarch64 -lpthread`
- 日志：`/tmp/probe_ext.log`、`/tmp/probe2_ext.log`、`/tmp/e_*.csv`、`/tmp/cam_prod3.log`、`/tmp/cam_noae.log`、`/tmp/cam_prod4.log`
- 分析：`/home/ztl/bag_gap_check.sh <bag> [阈值ms]`（bag 缺口分析）；录制模板 `/tmp/rec120b.sh`
- bag：仅保留修复前基线 `/home/ztl/PointPanoramaTex/lidar_cam_extr_calib/FAST-Calib/calib_data/prod_120s_img`（4.5 G）；
  `prod_120s_fix` / `prod_120s_rt` / `prod_120s_noae` 三个验证 bag 已于 2026-12-08 删除（释放 12.6 G）
- 相机 GenICam XML 缓存：`/opt/MVS/MVFG/GenICam/xml/cache/SchemaVersion.1.0@Hikrobot#U3V#MV-CB013-A0UC-S#V2.0.21 250415 1521238@XMLVersion.1.0.0.zip`
