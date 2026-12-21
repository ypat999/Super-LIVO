# Read-only LIO voxel context needed by VIOManager::processFrame.
# Tree nodes are emitted depth-first with child_mask and no child payload
# for absent leaves. All fields preserve the native double values.
int64 key_x
int64 key_y
int64 key_z
float64[3] center
float64 quater_length
int32 layer
int32 max_layer
bool init_octo
bool is_plane
bool is_root
bool[8] child_mask
float64[3] plane_center
float64[3] plane_normal
float64 plane_d
float64 plane_radius
float64[36] plane_var
