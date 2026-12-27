#pragma once

#ifdef FAST_LIVO_SPLIT_HAS_FL2

#include <cstdint>

#include "LIVMapper.h"
#include "fast_livo_split_msgs/msg/lio_frame.hpp"

namespace fast_livo_split {

// Must be called from LIVMapper::lio_update_hook, after handleLIO() has
// updated _pv_list and the voxel map. The message is a snapshot; no Eigen
// pointer or map pointer escapes the callback.
fast_livo_split_msgs::msg::LioFrame makeFl2LioFrame(LIVMapper& mapper,
                                                    uint64_t sequence);

}  // namespace fast_livo_split

#endif
