cmake_minimum_required(VERSION 3.20)
project(super_livo_split_bridge)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(super_lio REQUIRED)
# Keep the bridge on the same standalone Super-LIO build whose headers define
# OutputData. Underlay setup files can otherwise make DT_NEEDED resolve to an
# older root-installed liblio.so at runtime even when super_lio_DIR is correct.
get_filename_component(_super_bridge_real_dir "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
set(SUPER_LIO_STANDALONE_ROOT
    "${_super_bridge_real_dir}/../../../third_party/Super-LIO/install/super_lio")
get_filename_component(SUPER_LIO_STANDALONE_ROOT "${SUPER_LIO_STANDALONE_ROOT}" ABSOLUTE)
if(EXISTS "${SUPER_LIO_STANDALONE_ROOT}/lib/liblio.so")
  # Preserve lio's full transitive dependency/interface graph, but force the
  # actual DSO to the standalone build matching the headers used by this bridge.
  set_target_properties(super_lio::lio PROPERTIES
    IMPORTED_LOCATION "${SUPER_LIO_STANDALONE_ROOT}/lib/liblio.so"
    IMPORTED_LOCATION_RELEASE "${SUPER_LIO_STANDALONE_ROOT}/lib/liblio.so")
  set(SUPER_LIO_BRIDGE_TARGET super_lio::lio)
  set(SUPER_LIO_FORCE_RPATH TRUE)
else()
  set(SUPER_LIO_BRIDGE_TARGET super_lio::lio)
endif()
find_package(fast_livo_split_msgs REQUIRED)
find_package(fast_livo_split REQUIRED)
# fast_livo_split's config currently re-exports upstream library dependencies;
# discover them explicitly until its export set is trimmed to the types library.
find_package(fast_livo QUIET)

add_executable(super_lio_split_bridge src/super_lio_split_bridge.cpp)
target_include_directories(super_lio_split_bridge PRIVATE
  ${super_lio_DIR}/../../../include/super_lio
)
target_link_libraries(super_lio_split_bridge
  ${SUPER_LIO_BRIDGE_TARGET}
  fast_livo_split::fast_livo_split_types
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
)
if(SUPER_LIO_FORCE_RPATH)
  set_target_properties(super_lio_split_bridge PROPERTIES
    BUILD_RPATH "${SUPER_LIO_STANDALONE_ROOT}/lib"
    INSTALL_RPATH "${SUPER_LIO_STANDALONE_ROOT}/lib"
    LINK_OPTIONS "-Wl,--disable-new-dtags")
endif()
ament_target_dependencies(super_lio_split_bridge
  rclcpp nav_msgs sensor_msgs std_msgs
  fast_livo_split_msgs fast_livo_split
)

install(TARGETS super_lio_split_bridge
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME} OPTIONAL)

if(BUILD_TESTING)
  add_executable(test_esKF_pose_adapter tests/test_eskf_pose_adapter.cpp)
  target_include_directories(test_esKF_pose_adapter PRIVATE
    ${super_lio_DIR}/../../../include/super_lio)
  target_link_libraries(test_esKF_pose_adapter
    ${SUPER_LIO_BRIDGE_TARGET} fast_livo_split::fast_livo_split_types Eigen3::Eigen)
  add_test(NAME test_esKF_pose_adapter COMMAND test_esKF_pose_adapter)
  add_executable(test_eskf_update_direction tests/test_eskf_update_direction.cpp)
  target_include_directories(test_eskf_update_direction PRIVATE
    ${super_lio_DIR}/../../../include/super_lio)
  target_link_libraries(test_eskf_update_direction
    ${SUPER_LIO_BRIDGE_TARGET} fast_livo_split::fast_livo_split_types Eigen3::Eigen)
  add_test(NAME test_eskf_update_direction COMMAND test_eskf_update_direction)
endif()

ament_package()
