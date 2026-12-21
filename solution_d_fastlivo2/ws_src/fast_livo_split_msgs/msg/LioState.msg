# 统一 LIO 状态。未支持的字段必须置 has_*=false，禁止以零值冒充有效估计。
uint32 SCHEMA_VERSION = 1
uint32 schema_version

# odom.pose 为 T_wi（IMU 位姿），twist.linear 为世界系速度。
nav_msgs/Odometry odom
# T_wl = T_wi * T_il；外参由各后端配置携带并写入 manifest。
geometry_msgs/Pose lidar_pose
geometry_msgs/Pose propagated_pose
# LiDAR -> IMU row-major 4x4; empty means the source did not provide it.
float64[16] extrinsic_il
bool has_extrinsic_il

float64[3] bias_gyro
float64[3] bias_accel
float64[3] gravity_world
float64 inv_expo_time

# dim=19/18：完整状态协方差，行优先；dim=6：仅前 6x6 位姿块（Super-LIO
# 的 R,p 顺序），不表示速度/偏置/重力块有效；dim=0：不可用。
float64[] covariance
uint32 covariance_dim
bool has_full_state
bool has_propagated_state

# 误差状态顺序仅在 source/state_kind 明确时解释：
# fl2-19: R(0-2),p(3-5),expo(6),v(7-9),bg(10-12),ba(13-15),g(16-18)
# superlio-18: R(0-2),p(3-5),v(6-8),bg(9-11),ba(12-14),g(15-17)
string state_kind
