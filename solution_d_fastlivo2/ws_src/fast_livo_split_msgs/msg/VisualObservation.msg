# 固定三维点在当前图像中的像素观测。宿主可在每次 ESKF 迭代重投影。
uint64 point_id
float64 stamp
float64 host_stamp
geometry_msgs/Point point_w
geometry_msgs/Point point_host
float64 u
float64 v
float64 variance
float64 weight
bool valid

# v3 metric-depth evidence for C host-ray conversion.
# depth = camera optical z in metres; ray_camera is the normalized bearing.
# depth_stamp/depth_host_stamp identify the LIO scan/pose used to create it.
float64 depth
float64 depth_variance
float64 depth_stamp
float64 depth_host_stamp
string depth_source
bool depth_valid
geometry_msgs/Vector3 ray_camera
