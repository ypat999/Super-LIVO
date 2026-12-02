# 方案 C：关键帧光度残差进 ESKF —— 已证伪终止（2026-11-30）

> 状态：**路线终止，代码已全部移除**。本文档保留为决策记录与复测条件。
> 最终结论：bright 序列上光度通道无法提供显著的弱方向新增信息，加大权重只有害处；
> 重影主改善路径为染色锚定（B_PHOTO_MAP，已持平 bright_a_phmap）。

## 终止判据（P2 门槛，评审设定）

评审要求的先决问题："在 bright 的长直墙场景中，光度 Hessian 投影到 LiDAR 的切向
弱特征空间后，究竟能增加多少有效信息？"——已有定量答案，**不显著**。

## 最终变体与实验证据

实现为**梯度方向残差变体**（第三版，演化路径：灰度残差 v1 → 双参考投影 v2 →
归一化梯度方向差 v3，对任意 a·I+b 仿射光照严格不变）：

- 双参考（near≈上一帧 / far≥kf_interval）冻结图像，残差 `r = ĝ1 − ĝ2 ∈ R²`，
  雅可比 `J=[−M·[p_b]×, M]` 单链推导，与点面残差 body 右扰动约定一致。
- R1 深度可见性：参考帧半分辨率 z-buffer + 深度一致性剔除。
- R3 弱方向统计：独立 H_photo 累加器，`weak_ratio = weak_info / 点面最弱特征值`
  （归一化米制，旋转列×feature_length）。

实验（bright/b，PHOTO=1，bag 66.7s，评估 /tmp/p1_eval.py + /tmp/p1_wall.py，
产物 livo_bag_runs_20261128/bright_c2_*）：

| 实验 | photo_weight | weak_ratio | dz P90 | dy P90 | 备注 |
|---|---|---|---|---|---|
| d0 depth-off | 0.3 | 3.3% | — | — | R1 关闭对照 |
| d1 depth-on | 0.3 | 3.3% | 40.2mm | 53.7mm | dfail 仅 0.3 点/帧 |
| w05 depth-on | 0.5 | 5.4% | 53.2mm | 67.5mm | dz/dy 恶化 |
| w10 depth-on | 1.0 | 10.1% | 61.4mm | 72.0mm | dz/dy 继续恶化 |

关键事实：

1. **bright 屏幕墙的点面弱方向并不真弱**：lam_plane_weak ≈ 1.0e5（归一化米制）。
   20000 点的法向束把切向钉得不弱——与前序 OctVox/退化检测"无影响"结论定量闭环。
   光度通道没有可填补的观测空洞。
2. **weak_ratio 随 photo_weight 近似线性**（0.3→3.3%、0.5→5.4%、1.0→10.1%），
   即使 w=1.0 也不到点面弱方向信息的 1/10，达不到"显著新增"。
3. **轨迹响应方向为负**：dz/dy P90 随权重单调恶化，加大权重注入的是噪声不是约束。
4. 机制本身健康（P1 通过）：gate ~350 点/帧、used ~14-15 点/帧、mean|r|≈0.16、
   墙厚 2.4-2.6cm 持平、无发散——证伪的是**信息价值**而非实现正确性。
5. 方法论警示：跨轮轨迹 P90 差异（>40mm）大于光度效应量级，跨轮轨迹对比不可靠；
   只有 weak_ratio/dfail 等进程内统计可信。

## 已移除的代码（2026-11-30）

| 位置 | 内容 |
|---|---|
| super_lio.h / super_lio.cpp | PhotoImage/PhotoRef、submitImage/setCameraParams、photoPreprocess/photoUpdate/photoAccumulate、Observe 接入点（obs_h_ 语义恢复为纯 sum_HTVH） |
| params.h / params.cpp | g_photo_en/kf_interval/stride/grad_th/weight/huber/e_max/sync_max_dt/info_min/depth_en 共 10 个 |
| ROSWrapper.cpp | lio.observe.photo_* 参数声明 |
| config/retail_lio.yaml | lio.observe.photo_* 块 |
| run_one.sh | PHOTO / PHOTO_IVAL / PHOTO_W / PHOTO_EMAX / PHOTO_DEPTH / PHOTO_INFO_MIN 旋钮 |
| visual_b_app.cpp | submitImage 转发 ×2、setCameraParams 注入块 |

两个 workspace 均已重编译验证：根 workspace（super_lio + super_livo_visual_b，
symlink-install）与 third_party/Super-LIO 子 workspace（sl 臂实际使用的 super_lio_node）。

**保留未动**（与方案 C 无关的既有机制）：
- B 臂 `PhotometricConstraint` 可选模块（photo.enable，默认关）；
- B 臂染色管线地图锚定 `B_PHOTO_MAP` / `color.photo_map_anchor`（重影主改善路径）；
- A 臂光度精修 / 地图锚定（photo_refine / photo_map_anchor）全套。

## 复测条件

仅当出现**真可观测性塌缩**场景——点面归一化 lam1 跌至 1e3 量级以下（bright 墙为
1e5）——光度通道才有信息价值上升空间。届时从本文档的实现记录（梯度方向残差 +
单链雅可比 + 深度可见性 + 弱方向门控）重启，优先在真退化序列上先跑 P2 统计模式
（photo_en + info_min=0）再决定是否接回 ESKF。

## 历史决策链（存档）

1. v1 原方案（彩色地图 KNN + point-to-point）否决：对应方向与点面残差重合、
   地图颜色自指、子体素平均抹掉梯度信号。
2. v2 修订（评审采纳）：单边雅可比、深度可见性、多关键帧、时间对齐、弱方向门控。
3. 实现演化出 v3 梯度方向残差（解决 bright 屏幕墙自动曝光 0.3s 增益 ~2 倍问题，
   灰度残差 v1 被光照主导）。
4. P1 机制验证通过 → P2 权重扫描止损 → 终止。
5. 旁路证据（更早）：B 旁路注入迟到 104ms 无净收益、灰度残差 v1 无净收益，均
   与本次弱方向信息不足的结论一致。
