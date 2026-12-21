cmake_minimum_required(VERSION 3.16)
project(super_livo_visual_c)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
# 离线确定性馈送：直接读 bag（rosbag2）
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
# 公共代码库：标定加载（calibration_source.hpp，头文件库）
find_package(super_livo_common REQUIRED)

# ---- 方案 C 算法库 -----------------------------------------------------------
add_library(${PROJECT_NAME} SHARED
  src/camera/pinhole.cpp
  src/frontend/pyramid.cpp
  src/frontend/point_selector.cpp
  src/frontend/direct_tracker.cpp
  src/frontend/metric_tracking.cpp
  src/map/stereo_depth.cpp
  src/imu/preintegration.cpp
  src/backend/marginalization.cpp
  src/backend/sliding_window.cpp
  src/init/visual_bootstrap.cpp
  src/init/vio_aligner.cpp
  src/pipeline/visual_c_pipeline.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${super_livo_common_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen
  ${OpenCV_LIBS}
  Ceres::ceres
)

# ---- 独立可执行入口 -----------------------------------------------------------
add_executable(visual_c_app src/app/visual_c_app.cpp)
target_include_directories(visual_c_app PRIVATE
  ${super_livo_common_INCLUDE_DIRS}
)
target_link_libraries(visual_c_app ${PROJECT_NAME})
ament_target_dependencies(visual_c_app rclcpp sensor_msgs nav_msgs geometry_msgs tf2_ros cv_bridge rosbag2_cpp rosbag2_storage)

# ---- 单元测试 -----------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_se3 tests/test_se3.cpp)
  target_link_libraries(test_se3 ${PROJECT_NAME})
  ament_add_gtest(test_camera tests/test_camera.cpp src/camera/pinhole.cpp)
  target_link_libraries(test_camera ${PROJECT_NAME})
  ament_add_gtest(test_pyramid tests/test_pyramid.cpp src/frontend/pyramid.cpp)
  target_link_libraries(test_pyramid ${PROJECT_NAME})
  ament_add_gtest(test_direct_tracker tests/test_direct_tracker.cpp
                  src/frontend/direct_tracker.cpp src/frontend/pyramid.cpp
                  src/camera/pinhole.cpp)
  target_link_libraries(test_direct_tracker ${PROJECT_NAME})
  ament_add_gtest(test_preintegration tests/test_preintegration.cpp src/imu/preintegration.cpp)
  target_link_libraries(test_preintegration ${PROJECT_NAME})
  ament_add_gtest(test_jacobians tests/test_jacobians.cpp)
  target_link_libraries(test_jacobians ${PROJECT_NAME})
  ament_add_gtest(test_marginalization tests/test_marginalization.cpp src/backend/marginalization.cpp)
  target_link_libraries(test_marginalization ${PROJECT_NAME})
  ament_add_gtest(test_init_aligner tests/test_init_aligner.cpp src/init/vio_aligner.cpp src/imu/preintegration.cpp)
  target_link_libraries(test_init_aligner ${PROJECT_NAME})
  ament_add_gtest(test_reprojection_factor tests/test_reprojection_factor.cpp)
  target_link_libraries(test_reprojection_factor ${PROJECT_NAME})
  ament_add_gtest(test_lio_factor_bridge tests/test_lio_factor_bridge.cpp)
  target_link_libraries(test_lio_factor_bridge ${PROJECT_NAME})
  ament_add_gtest(test_lio_depth_history tests/test_lio_depth_history.cpp)
  target_link_libraries(test_lio_depth_history ${PROJECT_NAME})
  ament_add_gtest(test_external_depth tests/test_external_depth.cpp
                  src/map/stereo_depth.cpp src/frontend/pyramid.cpp
                  src/camera/pinhole.cpp)
  target_link_libraries(test_external_depth ${PROJECT_NAME})
  ament_add_gtest(test_metric_tracking tests/test_metric_tracking.cpp)
  target_link_libraries(test_metric_tracking ${PROJECT_NAME})
  set_tests_properties(test_metric_tracking PROPERTIES
    ENVIRONMENT "LD_LIBRARY_PATH=${CMAKE_BINARY_DIR}:$ENV{LD_LIBRARY_PATH}")
endif()

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  INCLUDES DESTINATION include
)
# Executables must not enter the exported CMake target set: downstream packages
# only need the algorithm library. Keep their runtime installation unchanged.
install(TARGETS visual_c_app
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(rclcpp Eigen3 OpenCV Ceres sensor_msgs nav_msgs geometry_msgs tf2_ros cv_bridge super_livo_common)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_package()
