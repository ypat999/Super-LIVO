cmake_minimum_required(VERSION 3.16)
project(fast_livo_split)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(fast_livo_split_msgs REQUIRED)
find_package(fast_livo QUIET)
find_package(cv_bridge QUIET)
find_package(image_transport QUIET)
find_package(OpenCV REQUIRED)
find_package(OpenMP REQUIRED)
find_package(fmt REQUIRED)
find_package(Sophus REQUIRED)
find_package(livox_ros_driver2 QUIET)

add_library(fast_livo_split_types
  src/message_conversion.cpp
  src/diagnostic_point_recorder.cpp
  src/state_stage_recorder.cpp
)
target_include_directories(fast_livo_split_types PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(fast_livo_split_types
  Eigen3::Eigen
  ${PCL_LIBRARIES}
)
ament_target_dependencies(fast_livo_split_types
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs
  pcl_conversions fast_livo_split_msgs
)

install(TARGETS fast_livo_split_types
  EXPORT export_fast_livo_split
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME} OPTIONAL)

ament_export_targets(export_fast_livo_split HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs
  pcl_conversions fast_livo_split_msgs Eigen3 PCL
)
# Do not export fast_livo: only the optional fl2_frame_bridge target needs it.
# The generic types/factor headers intentionally have no FL2 dependency.

add_executable(ros_lio_frame_adapter src/ros_lio_frame_adapter.cpp)
target_link_libraries(ros_lio_frame_adapter fast_livo_split_types)
ament_target_dependencies(ros_lio_frame_adapter rclcpp nav_msgs sensor_msgs std_msgs fast_livo_split_msgs)
install(TARGETS ros_lio_frame_adapter DESTINATION lib/${PROJECT_NAME})

add_executable(fl2_image_time_relay src/image_time_relay.cpp)
target_link_libraries(fl2_image_time_relay fast_livo_split_types)
ament_target_dependencies(fl2_image_time_relay rclcpp sensor_msgs std_msgs)
install(TARGETS fl2_image_time_relay DESTINATION lib/${PROJECT_NAME})

if(fast_livo_FOUND AND cv_bridge_FOUND)
  find_package(rosbag2_cpp QUIET)
  message(STATUS "Building FAST-LIVO2 split nodes")
  get_target_property(_fl2_sophus_inc Sophus::Sophus INTERFACE_INCLUDE_DIRECTORIES)
  if(NOT _fl2_sophus_inc OR NOT EXISTS "${_fl2_sophus_inc}/sophus/se3.hpp")
    set(_fl2_sophus_inc "/opt/ros/humble/include")
  endif()
  include_directories(${_fl2_sophus_inc})
  add_library(fl2_frame_bridge src/fl2_frame_bridge.cpp)
  target_compile_definitions(fl2_frame_bridge PRIVATE FAST_LIVO_SPLIT_HAS_FL2=1)
  target_link_libraries(fl2_frame_bridge fast_livo_split_types)
  target_link_libraries(fl2_frame_bridge fast_livo::laser_mapping fast_livo::vio fast_livo::lio fast_livo::pre fast_livo::imu_proc fast_livo::utils ${OpenCV_LIBS} ${PCL_LIBRARIES} ${Sophus_LIBRARIES})
  ament_target_dependencies(fl2_frame_bridge rclcpp fast_livo fast_livo_split_msgs)

  include(CheckCXXSourceCompiles)
  # check_cxx_source_compiles does not inherit ament_target_dependencies().
  # Link the same imported targets as fl2_lio_node so missing transitive ROS
  # headers are not misdetected as an absent image_state_hook member.
  set(CMAKE_REQUIRED_INCLUDES "${_fl2_sophus_inc}")
  set(CMAKE_REQUIRED_LIBRARIES fast_livo::laser_mapping rclcpp::rclcpp)
  set(CMAKE_REQUIRED_FLAGS "-std=c++17")
  check_cxx_source_compiles("
    #include <LIVMapper.h>
    int main() {
      LIVMapper* m = nullptr;
      (void)m->image_state_hook;
      return 0;
    }" FAST_LIVO_HAS_IMAGE_STATE_HOOK)
  unset(CMAKE_REQUIRED_FLAGS)
  unset(CMAKE_REQUIRED_INCLUDES)
  unset(CMAKE_REQUIRED_LIBRARIES)

  add_executable(fl2_lio_node src/fl2_lio_node.cpp)
  target_compile_definitions(fl2_lio_node PRIVATE FAST_LIVO_SPLIT_HAS_FL2=1)
  if(FAST_LIVO_HAS_IMAGE_STATE_HOOK)
    target_compile_definitions(fl2_lio_node PRIVATE FAST_LIVO_HAS_IMAGE_STATE_HOOK=1)
  endif()
  target_link_libraries(fl2_lio_node fl2_frame_bridge fast_livo::laser_mapping fast_livo::vio fast_livo::lio fast_livo::pre fast_livo::imu_proc fast_livo::utils ${OpenCV_LIBS} ${PCL_LIBRARIES} ${Sophus_LIBRARIES})
  ament_target_dependencies(fl2_lio_node rclcpp image_transport)

  add_executable(fl2_vio_node src/fl2_vio_node.cpp)
  target_compile_definitions(fl2_vio_node PRIVATE FAST_LIVO_SPLIT_HAS_FL2=1)
  target_link_libraries(fl2_vio_node fast_livo_split_types fast_livo::laser_mapping fast_livo::vio fast_livo::lio fast_livo::pre fast_livo::imu_proc fast_livo::utils ${OpenCV_LIBS} ${PCL_LIBRARIES} ${Sophus_LIBRARIES})
  ament_target_dependencies(fl2_vio_node rclcpp cv_bridge image_transport)

  add_executable(fl2_lio_rgb_node src/fl2_lio_rgb_node.cpp)
  target_compile_definitions(fl2_lio_rgb_node PRIVATE FAST_LIVO_SPLIT_HAS_FL2=1)
  target_link_libraries(fl2_lio_rgb_node fast_livo_split_types fast_livo::laser_mapping fast_livo::vio fast_livo::lio fast_livo::pre fast_livo::imu_proc fast_livo::utils ${OpenCV_LIBS} ${PCL_LIBRARIES} ${Sophus_LIBRARIES})
  ament_target_dependencies(fl2_lio_rgb_node rclcpp nav_msgs cv_bridge image_transport)

  # Keep Eigen's aligned-allocation ABI identical to FL2 and system PCL.
  # Native AVX builds can select 32-byte handmade aligned storage while the
  # distro PCL filter returns ordinary 16-byte-malloc storage. Enable this only
  # together with FL2_ENABLE_NATIVE_ARCH=ON and a matching PCL/Eigen ABI.
  option(FAST_LIVO_SPLIT_FL2_NATIVE_FLAGS
    "Match a deliberately native FL2 x86 Eigen allocation ABI" OFF)
  if(FAST_LIVO_SPLIT_FL2_NATIVE_FLAGS AND
      CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
    message(STATUS "Using native x86 flags for FL2 adapter Eigen ABI")
    foreach(_fl2_adapter_target
        fl2_frame_bridge fl2_lio_node fl2_vio_node fl2_lio_rgb_node)
      target_compile_options(${_fl2_adapter_target} PRIVATE
        -O3 -march=native -mtune=native -funroll-loops)
    endforeach()
  else()
    message(STATUS "Not forcing native x86 flags for FL2 adapters; ensure Eigen ABI matches FL2")
  endif()
  set(FAST_LIVO_SPLIT_MP_PROC_NUM "4" CACHE STRING
    "Must match the linked FL2 MP_PROC_NUM; values <=1 disable MP_EN in adapters")
  foreach(_fl2_adapter_target
      fl2_frame_bridge fl2_lio_node fl2_vio_node fl2_lio_rgb_node)
    target_compile_definitions(${_fl2_adapter_target} PRIVATE
      MP_PROC_NUM=${FAST_LIVO_SPLIT_MP_PROC_NUM} X86_ARCH)
    if(FAST_LIVO_SPLIT_MP_PROC_NUM GREATER 1)
      target_compile_definitions(${_fl2_adapter_target} PRIVATE MP_EN)
    endif()
  endforeach()

  install(TARGETS fl2_frame_bridge
    EXPORT export_fast_livo_split
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
  install(TARGETS fl2_lio_node fl2_vio_node fl2_lio_rgb_node
    DESTINATION lib/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  include(CTest)
  add_executable(test_split_types tests/test_split_types.cpp)
  target_link_libraries(test_split_types fast_livo_split_types Eigen3::Eigen)
  ament_target_dependencies(test_split_types fast_livo_split_msgs)
  if(FAST_LIVO_SPLIT_FL2_NATIVE_FLAGS)
    target_compile_definitions(test_split_types PRIVATE FL2_TEST_NATIVE_FLAGS=1)
  endif()
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$" AND
      PCL_DIR STREQUAL "/usr/lib/x86_64-linux-gnu/cmake/pcl")
    target_compile_definitions(test_split_types PRIVATE
      FL2_TEST_SYSTEM_PCL_EIGEN16=1)
  endif()
  add_test(NAME test_split_types COMMAND test_split_types)

  add_executable(test_depth_service tests/test_depth_service.cpp)
  target_link_libraries(test_depth_service fast_livo_split_types Eigen3::Eigen)
  add_test(NAME test_depth_service COMMAND test_depth_service)

  add_executable(test_rgb_map_accumulator tests/test_rgb_map_accumulator.cpp)
  target_link_libraries(test_rgb_map_accumulator fast_livo_split_types Eigen3::Eigen ${OpenCV_LIBS})
  add_test(NAME test_rgb_map_accumulator COMMAND test_rgb_map_accumulator)

  find_package(Eigen3 REQUIRED)
  add_executable(test_vio_match tests/test_vio_match.cpp)
  target_link_libraries(test_vio_match fast_livo_split_types Eigen3::Eigen)
  add_test(NAME test_vio_match COMMAND test_vio_match)

  add_executable(test_diagnostic_point_recorder tests/test_diagnostic_point_recorder.cpp)
  target_link_libraries(test_diagnostic_point_recorder fast_livo_split_types)
  ament_target_dependencies(test_diagnostic_point_recorder fast_livo_split_msgs)
  add_test(NAME test_diagnostic_point_recorder COMMAND test_diagnostic_point_recorder)

  add_executable(test_state_stage_recorder tests/test_state_stage_recorder.cpp)
  target_link_libraries(test_state_stage_recorder fast_livo_split_types)
  add_test(NAME test_state_stage_recorder COMMAND test_state_stage_recorder)

  if(fast_livo_FOUND AND cv_bridge_FOUND)
    add_executable(test_vio_parity_codec tests/test_vio_parity_codec.cpp)
    target_compile_definitions(test_vio_parity_codec PRIVATE
      FAST_LIVO_SPLIT_HAS_FL2=1
      MP_PROC_NUM=${FAST_LIVO_SPLIT_MP_PROC_NUM} X86_ARCH)
    if(FAST_LIVO_SPLIT_MP_PROC_NUM GREATER 1)
      target_compile_definitions(test_vio_parity_codec PRIVATE MP_EN)
    endif()
    target_link_libraries(test_vio_parity_codec
      fast_livo_split_types
      fast_livo::laser_mapping fast_livo::vio fast_livo::lio
      fast_livo::pre fast_livo::imu_proc fast_livo::utils
      ${OpenCV_LIBS} ${PCL_LIBRARIES} ${Sophus_LIBRARIES})
    ament_target_dependencies(test_vio_parity_codec rclcpp fast_livo_split_msgs)
    add_test(NAME test_vio_parity_codec COMMAND test_vio_parity_codec)
  endif()
endif()

ament_package()
