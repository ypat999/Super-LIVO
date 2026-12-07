# 单个 LiDAR 点的可选视觉深度/法向信息。
# point_w/point_b 分别为世界系与 LiDAR 系；normal 为世界系单位法向。
# covariance 为 3x3 行优先世界系协方差；has_normal/has_covariance 防止零值被误当有效。
geometry_msgs/Point point_w
geometry_msgs/Point point_b
geometry_msgs/Vector3 normal
float64[9] covariance
bool has_normal
bool has_covariance
