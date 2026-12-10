# Super-LIO PCD 结果

完整说明见上级目录 [PCD_RESULTS.md](../PCD_RESULTS.md)。

home3 前 48.6 s、各 487 帧的配对运行中：

- `map.pcd`：original/port 各 **7,327,679 点**，SHA-256 均为 `0c03de7e9f195d120c56c72fda59db8b6162ff4a198b61979cc228df4954d931`。
- `map_ori.pcd`：original/port 各 **7,514,789 点**，SHA-256 均为 `4991bf9dcdd322c07ee43e40451755a7182791dde29819de3d7aedaaf50696ab`。
- 两组文件的 XYZ 均逐点相同。

本目录的 `original_and_port_identical_0p10m.pcd` 是为手动查看生成的 0.10 m、42,190 点副本，不是完整地图。完整 original/port PCD 位于 `/tmp/paper_ports/pcd_compare_20261210/superlio_ab_215654/{original,port}/`。

该结论只覆盖本次短段和默认配置，不覆盖完整 940.5 s home3，也不代表 batch、multimap、suppression 等未启用能力没有差异。
