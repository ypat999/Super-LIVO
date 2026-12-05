cmake_minimum_required(VERSION 3.16)
project(super_livo_visual_c_bridge)

# Super-LIO currently builds as C++20; keep derived class ABI consistent.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(super_livo_common REQUIRED)
find_package(super_livo_visual_c REQUIRED)
find_package(pointcloud_colorizer REQUIRED)
find_package(super_lio REQUIRED)
find_package(OpenMP REQUIRED)

add_executable(visual_c_lio_app src/visual_c_lio_app.cpp)
target_include_directories(visual_c_lio_app PRIVATE
  ${super_livo_common_INCLUDE_DIRS}
)
target_link_libraries(visual_c_lio_app
  super_livo_visual_c::super_livo_visual_c
  pointcloud_colorizer::pointcloud_colorizer
  super_lio::lio
  Eigen3::Eigen
  ${OpenCV_LIBS}
  OpenMP::OpenMP_CXX
)
ament_target_dependencies(visual_c_lio_app
  rclcpp sensor_msgs nav_msgs cv_bridge rosbag2_cpp rosbag2_storage
  super_livo_common super_livo_visual_c
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_eskf_update tests/test_eskf_update.cpp)
  target_link_libraries(test_eskf_update super_lio::lio Eigen3::Eigen OpenMP::OpenMP_CXX)
  target_include_directories(test_eskf_update PRIVATE
    ${super_livo_common_INCLUDE_DIRS}
    ${super_livo_visual_c_INCLUDE_DIRS}
  )
endif()

install(TARGETS visual_c_lio_app
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
