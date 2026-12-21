# 通用视觉因子。pose 因子使用 H/b；重投影因子使用 observations 由宿主重线性化。
std_msgs/Header header
uint32 SCHEMA_VERSION = 3
uint32 schema_version
uint64 sequence
string source
# Primary factor observation time (normally the current image capture/cut).
float64 stamp

# v3 audit fields. Zero/empty means "not provided by a v2 producer".
float64 image_header_stamp
float64 image_capture_time
float64 host_pose_time
float64 factor_create_wall_time
uint64 lio_sequence
string update_level
string depth_source

uint8 KIND_POSE_6D = 0
uint8 KIND_REPROJECTION_M = 1
uint8 KIND_FL2_PHOTOMETRIC_19D = 2
uint8 kind

# T_wb 为视觉快照时的 body 位姿，T_bc 为 body->camera 外参。
# body_frame: "imu" => T_wb=T_wi, T_bc=T_ic;
#             "lidar" => T_wb=T_wl, T_bc=T_lc.
# 空字符串仅用于兼容旧消息，表示发布者保证与宿主状态同口径。
string body_frame
geometry_msgs/Pose pose_wb
geometry_msgs/Pose pose_bc
float64 fx
float64 fy
float64 cx
float64 cy

float64 quality
float64 max_age_s
uint32 min_observations
VisualObservation[] observations

# 6x6 行优先 H 与 b，状态顺序 R(0-2),p(3-5)；r/b 的符号由 factor_convention 指定。
float64[36] h
float64[6] b
string factor_convention
