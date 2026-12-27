# 单个 LiDAR 点的可选视觉深度/法向信息。
# point_w/point_b 分别为世界系与 LiDAR 系；normal 为世界系单位法向。
# covariance 为 3x3 行优先世界系总协方差（量测+位姿不确定度）；
# body_covariance 为 LiDAR 系量测协方差，供 FL2 八叉树建面。
# plane_residual_var 为来源 LIO 的局部平面拟合残差方差（m^2），未知时为负。
# has_normal/has_covariance 防止零值被误当有效。
geometry_msgs/Point point_w
geometry_msgs/Point point_b
geometry_msgs/Vector3 normal
float64[9] covariance
float64[9] body_covariance
float64 plane_residual_var
bool has_normal
bool has_covariance
bool has_body_covariance
