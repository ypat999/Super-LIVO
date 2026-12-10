# FL2 PCD 结果

完整说明见上级目录 [PCD_RESULTS.md](../PCD_RESULTS.md)。

- `original_49541points.pcd`：原版，49,541 点，约 53.9 s 图像覆盖。
- `port_off_49496points.pcd`：改版关闭增广，49,496 点，约 53.9 s 图像覆盖。
- `port_aug_ACTIVE_85662points.pcd`：已核实增广激活，85,662 点，但仅约 9.5 s 图像覆盖；**不能与前两张图直接比较覆盖、点数或地图均值**。
- `port_off_to_original_distance.pcd` / `original_to_port_off_distance.pcd`：双向最近邻距离着色。
- `port_off_overlay_original_red_variant_cyan.pcd`：原版红、port_off 青的叠加图。

port_off → original 的平均/P95/最大最近邻距离为 **0.006616 / 0.027673 / 0.325112 m**；反向为 **0.006711 / 0.028050 / 0.350803 m**。未做配准，不是 ATE，也不代表精度提升。

第一次 aug 因回放脚本改错开关而未激活，其地图和统计已作废并移入 `invalid_inactive_aug/`。该目录内容不得作为 augmented 结果引用。
