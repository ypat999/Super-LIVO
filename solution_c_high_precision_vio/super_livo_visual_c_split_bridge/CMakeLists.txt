cmake_minimum_required(VERSION 3.16)
project(super_livo_visual_c_split_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(super_livo_visual_c REQUIRED)
find_package(super_livo_common REQUIRED)
find_package(std_srvs QUIET)
# Match the D Super bridge: use the standalone third_party Super-LIO prefix
# when available. The root install has a different liblio.so and must not be
# mixed into this target accidentally.
# Resolve the package itself first: REALPATH normalizes a relative ".."
# lexically when the source directory is reached through a symlinked colcon
# workspace, which would otherwise compute the wrong repository root.
get_filename_component(_c_bridge_real_dir "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(_c_repo_root "${_c_bridge_real_dir}/../.." ABSOLUTE)
set(_c_super_lio_root
    "${_c_repo_root}/third_party/Super-LIO/install/super_lio")
if(EXISTS "${_c_super_lio_root}/share/super_lio/cmake/lioTargetsExport.cmake")
  # The generated config can be absent in stale third_party installs. Provide
  # the message typesupport target expected by lioTargetsExport, then import
  # the same LIO target used by the D bridge.
  if(NOT TARGET super_lio::super_lio__rosidl_typesupport_cpp)
    find_package(super_lio_msgs QUIET)
  endif()
  if(NOT TARGET super_lio::super_lio__rosidl_typesupport_cpp)
    add_library(super_lio::super_lio__rosidl_typesupport_cpp SHARED IMPORTED)
    set_target_properties(super_lio::super_lio__rosidl_typesupport_cpp PROPERTIES
      IMPORTED_LOCATION
      "${_c_super_lio_root}/lib/libsuper_lio__rosidl_typesupport_cpp.so")
  endif()
  if(NOT TARGET basic::basic)
    include("${_c_super_lio_root}/../basic/share/basic/cmake/export_basicExport.cmake"
      OPTIONAL)
  endif()
  set(CMAKE_FIND_PACKAGE_NAME super_lio)
  include("${_c_super_lio_root}/share/super_lio/cmake/lioTargetsExport.cmake")
  unset(CMAKE_FIND_PACKAGE_NAME)
  set(super_lio_FOUND TRUE)
  # As in D, force the standalone DSO at link/run time so a root overlay cannot
  # silently substitute an older liblio.so with a different OutputData layout.
  set_target_properties(super_lio::lio PROPERTIES
    IMPORTED_LOCATION "${_c_super_lio_root}/lib/liblio.so"
    IMPORTED_LOCATION_RELEASE "${_c_super_lio_root}/lib/liblio.so"
    IMPORTED_LOCATION_NOCONFIG "${_c_super_lio_root}/lib/liblio.so")
  set(C_SUPER_FORCE_RPATH "${_c_super_lio_root}/lib")
else()
  find_package(super_lio QUIET)
endif()
find_package(fast_livo_split_msgs REQUIRED)
find_package(fast_livo_split REQUIRED)
find_package(fast_livo QUIET)
find_package(image_transport QUIET)
find_package(pcl_conversions QUIET)
find_package(PCL QUIET)
find_package(Sophus QUIET)
find_package(livox_ros_driver2 QUIET)
find_package(OpenMP REQUIRED)

add_library(c_split_math INTERFACE)
target_include_directories(c_split_math INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(c_split_math INTERFACE
  Eigen3::Eigen
  fast_livo_split::fast_livo_split_types
)

add_executable(c_factor_exporter src/c_factor_exporter.cpp)
target_link_libraries(c_factor_exporter
  c_split_math
  super_livo_visual_c::super_livo_visual_c
  Ceres::ceres
  ${OpenCV_LIBS}
)
target_include_directories(c_factor_exporter PRIVATE
  ${super_livo_visual_c_INCLUDE_DIRS}
)
ament_target_dependencies(c_factor_exporter
  rclcpp sensor_msgs cv_bridge super_livo_common fast_livo_split_msgs
)

if(TARGET super_lio::lio)
  add_executable(super_c_lio_node src/super_c_lio_node.cpp)
  target_include_directories(super_c_lio_node PRIVATE
    ${super_livo_DIR}/../../../include/super_lio
  )
  target_link_libraries(super_c_lio_node
    c_split_math super_lio::lio Eigen3::Eigen OpenMP::OpenMP_CXX)
  ament_target_dependencies(super_c_lio_node
    rclcpp nav_msgs sensor_msgs std_msgs fast_livo_split_msgs fast_livo_split)
  if(C_SUPER_FORCE_RPATH)
    set_target_properties(super_c_lio_node PROPERTIES
      BUILD_RPATH "${C_SUPER_FORCE_RPATH}"
      INSTALL_RPATH "${C_SUPER_FORCE_RPATH}"
      LINK_OPTIONS "-Wl,--disable-new-dtags")
  endif()
  install(TARGETS super_c_lio_node RUNTIME DESTINATION lib/${PROJECT_NAME})
  message(STATUS "C split bridge: Super-LIO host enabled")
else()
  message(WARNING "C split bridge: Super-LIO host disabled (super_lio not found)")
endif()

set(C_SPLIT_HAS_FL2 OFF)
if(fast_livo_FOUND AND TARGET fast_livo::laser_mapping AND
   TARGET fast_livo_split::fl2_frame_bridge AND image_transport_FOUND AND
   PCL_FOUND AND Sophus_FOUND)
  set(C_SPLIT_HAS_FL2 ON)
  add_executable(fl2_c_lio_node src/fl2_c_lio_node.cpp)
  target_compile_definitions(fl2_c_lio_node PRIVATE FAST_LIVO_SPLIT_HAS_FL2=1)
  target_include_directories(fl2_c_lio_node PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(fl2_c_lio_node
    fast_livo_split::fl2_frame_bridge
    fast_livo::laser_mapping fast_livo::vio fast_livo::lio
    fast_livo::pre fast_livo::imu_proc fast_livo::utils
    ${OpenCV_LIBS} ${PCL_LIBRARIES} ${Sophus_LIBRARIES} OpenMP::OpenMP_CXX
  )
  ament_target_dependencies(fl2_c_lio_node
    rclcpp image_transport pcl_conversions fast_livo_split_msgs
  )
  get_target_property(_c_split_sophus_inc Sophus::Sophus INTERFACE_INCLUDE_DIRECTORIES)
  if(_c_split_sophus_inc)
    target_include_directories(fl2_c_lio_node PRIVATE ${_c_split_sophus_inc})
  else()
    target_include_directories(fl2_c_lio_node PRIVATE /opt/ros/humble/include)
  endif()
  option(C_SPLIT_ASAN "Build an additional ASAN FL2 C host for diagnosis" OFF)
  if(C_SPLIT_ASAN)
    add_executable(fl2_c_lio_node_asan src/fl2_c_lio_node.cpp)
    target_compile_definitions(fl2_c_lio_node_asan PRIVATE FAST_LIVO_SPLIT_HAS_FL2=1)
    target_compile_options(fl2_c_lio_node_asan PRIVATE -O1 -g -fno-omit-frame-pointer
      -fsanitize=address)
    target_link_options(fl2_c_lio_node_asan PRIVATE -fsanitize=address)
    target_link_libraries(fl2_c_lio_node_asan
      fast_livo_split::fl2_frame_bridge
      fast_livo::laser_mapping fast_livo::vio fast_livo::lio
      fast_livo::pre fast_livo::imu_proc fast_livo::utils
      ${OpenCV_LIBS} ${PCL_LIBRARIES} ${Sophus_LIBRARIES} OpenMP::OpenMP_CXX)
    ament_target_dependencies(fl2_c_lio_node_asan
      rclcpp image_transport pcl_conversions fast_livo_split_msgs)
    target_include_directories(fl2_c_lio_node_asan PRIVATE
      ${_c_split_sophus_inc} ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()
  install(TARGETS fl2_c_lio_node RUNTIME DESTINATION lib/${PROJECT_NAME})
  message(STATUS "C split bridge: FL2 host enabled")
else()
  message(WARNING "C split bridge: FL2 host disabled; missing fast_livo/fl2_frame_bridge/image_transport/PCL/Sophus")
endif()

install(TARGETS c_factor_exporter RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config scripts DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
    USE_SOURCE_PERMISSIONS)
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_c_factor_conversion tests/test_c_factor_conversion.cpp)
  target_link_libraries(test_c_factor_conversion c_split_math
    super_livo_visual_c::super_livo_visual_c)
  target_include_directories(test_c_factor_conversion PRIVATE
    ${super_livo_visual_c_INCLUDE_DIRS})

  ament_add_gtest(test_fl2_pose6_updater tests/test_pose6_updater.cpp)
  target_link_libraries(test_fl2_pose6_updater c_split_math)
endif()

ament_package()
