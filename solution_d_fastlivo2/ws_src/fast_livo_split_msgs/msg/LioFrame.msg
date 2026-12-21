# 一帧可用于 VIO 的 LIO 输出。header.stamp 为扫描尾时间（有效状态时刻）。
std_msgs/Header header

uint32 SCHEMA_VERSION = 4
uint32 schema_version
uint64 sequence
string source

# v3: pose_time is the exact timestamp of state.odom (T_wi) and lidar_pose.
# image_cut_time is the exposure/cut time used by LIVO scheduling; they need not
# equal scan_end_time. image_time remains as a v1/v2 alias of image_cut_time.
float64 pose_time
float64 image_cut_time
string pose_time_source
float64 wall_pub_time

float64 scan_beg_time
float64 scan_end_time
float64 image_time
float64 img_time_offset
float64 lidar_time_offset

LioState state
sensor_msgs/PointCloud2 body_cloud
sensor_msgs/PointCloud2 world_cloud
LioPoint[] points

# 地图能力：none 表示无可用深度；cloud-proxy 表示只有点云；
# point-vars 表示带法向/方差的点；full-voxel 表示另有完整平面地图。
uint8 MAP_NONE = 0
uint8 MAP_CLOUD_PROXY = 1
uint8 MAP_POINT_VARS = 2
uint8 MAP_FULL_VOXEL = 3
uint8 map_mode
bool has_world_cloud
bool has_degeneracy
float64 degeneracy_cond
float64 degeneracy_cond_t
int32 degeneracy_axes
bool degeneracy_active
geometry_msgs/Vector3 degeneracy_dir_w
