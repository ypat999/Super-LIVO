# 棋盘格相机内参标定工具（独立 CMake 工程，不依赖 ROS/ament）。
# 产物 camera_intrinsic.yaml 与 super_livo_common::loadCameraIntrinsic
# （common/super_livo_common/include/super_livo_common/calibration_source.hpp）
# 完全兼容：OpenCV FileStorage 格式、radtan 4 畸变系数 [k1,k2,p1,p2]（k3 固定 0）。
# 用法见 `checkerboard_calib --help`。
cmake_minimum_required(VERSION 3.16)
project(checkerboard_calib CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(OpenCV REQUIRED COMPONENTS core calib3d imgproc imgcodecs)

add_executable(checkerboard_calib src/checkerboard_calib.cpp)
target_link_libraries(checkerboard_calib ${OpenCV_LIBS})
