cmake_minimum_required(VERSION 3.16)
project(visual_factor_adapters)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(fast_livo_split_msgs REQUIRED)
find_package(fast_livo_split REQUIRED)
find_package(super_livo_visual_c QUIET)
find_package(super_livo_visual_b QUIET)
find_package(super_livo_visual_a QUIET)
find_package(super_livo_common QUIET)
find_package(pointcloud_colorizer QUIET)
find_package(Ceres QUIET)
find_package(PCL QUIET COMPONENTS common io kdtree)
find_package(OpenCV REQUIRED)
find_package(cv_bridge QUIET)
find_package(sensor_msgs QUIET)
find_package(std_msgs QUIET)

add_library(${PROJECT_NAME} SHARED src/adapters.cpp src/snapshot_retry.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}
  fast_livo_split::fast_livo_split_types Eigen3::Eigen)
ament_target_dependencies(${PROJECT_NAME} fast_livo_split_msgs)
# The package is normally reached through solution_d/ws/src -> ../ws_src.
# Resolve both lexical and real source locations so B/C headers are found in
# an isolated colcon workspace as well as in this repository.
# colcon may see either solution_d/ws/src/<pkg> (src is a symlink to ws_src)
# or the real solution_d/ws_src/<pkg>. Try both root depths explicitly.
set(_c_header "super_livo_visual_c/factor/reprojection_factor.hpp")
set(_b_header "super_livo_visual_b/bridge/visual_factor_snapshot.hpp")
set(_a_header "super_livo_visual_a/pipeline/visual_pipeline.hpp")
set(_c_src "")
set(_b_src "")
set(_a_src "")
if(DEFINED ENV{SUPER_LIVO_ROOT})
  set(_vfa_env_root "$ENV{SUPER_LIVO_ROOT}")
  if(EXISTS "${_vfa_env_root}/solution_c_high_precision_vio/super_livo_visual_c/include")
    set(_c_src "${_vfa_env_root}/solution_c_high_precision_vio/super_livo_visual_c/include")
  endif()
  if(EXISTS "${_vfa_env_root}/solution_b_tight_coupled/super_livo_visual_b/include")
    set(_b_src "${_vfa_env_root}/solution_b_tight_coupled/super_livo_visual_b/include")
  endif()
  if(EXISTS "${_vfa_env_root}/solution_a_lightweight/super_livo_visual_a/include")
    set(_a_src "${_vfa_env_root}/solution_a_lightweight/super_livo_visual_a/include")
  endif()
endif()
foreach(_up "../../../.." "../../..")
  get_filename_component(_candidate "${CMAKE_CURRENT_SOURCE_DIR}/${_up}" ABSOLUTE)
  set(_c_candidate "${_candidate}/solution_c_high_precision_vio/super_livo_visual_c/include")
  set(_b_candidate "${_candidate}/solution_b_tight_coupled/super_livo_visual_b/include")
  set(_a_candidate "${_candidate}/solution_a_lightweight/super_livo_visual_a/include")
  if(NOT _c_src AND EXISTS "${_c_candidate}/${_c_header}")
    set(_c_src "${_c_candidate}")
  endif()
  if(NOT _b_src AND EXISTS "${_b_candidate}/${_b_header}")
    set(_b_src "${_b_candidate}")
  endif()
  if(NOT _a_src AND EXISTS "${_a_candidate}/${_a_header}")
    set(_a_src "${_a_candidate}")
  endif()
endforeach()
if(EXISTS "${_c_src}/${_c_header}")
  target_compile_definitions(${PROJECT_NAME} PUBLIC VFA_HAS_C=1)
  target_include_directories(${PROJECT_NAME} PUBLIC "${_c_src}")
  message(STATUS "visual_factor_adapters: C snapshot headers ${_c_src}")
elseif(super_livo_visual_c_FOUND)
  target_compile_definitions(${PROJECT_NAME} PUBLIC VFA_HAS_C=1)
  target_include_directories(${PROJECT_NAME} PUBLIC ${super_livo_visual_c_INCLUDE_DIRS})
  message(STATUS "visual_factor_adapters: C snapshot headers from installed package")
else()
  message(WARNING "visual_factor_adapters: C snapshot headers not found; fromC disabled")
endif()
if(EXISTS "${_b_src}/${_b_header}")
  target_compile_definitions(${PROJECT_NAME} PUBLIC VFA_HAS_B=1)
  target_include_directories(${PROJECT_NAME} PUBLIC "${_b_src}")
  message(STATUS "visual_factor_adapters: B snapshot headers ${_b_src}")
elseif(super_livo_visual_b_FOUND)
  target_compile_definitions(${PROJECT_NAME} PUBLIC VFA_HAS_B=1)
  target_include_directories(${PROJECT_NAME} PUBLIC ${super_livo_visual_b_INCLUDE_DIRS})
  message(STATUS "visual_factor_adapters: B snapshot headers from installed package")
else()
  message(WARNING "visual_factor_adapters: B snapshot headers not found; fromB disabled")
endif()
if(EXISTS "${_a_src}/${_a_header}")
  target_compile_definitions(${PROJECT_NAME} PUBLIC VFA_HAS_A=1)
  target_include_directories(${PROJECT_NAME} PUBLIC "${_a_src}")
  message(STATUS "visual_factor_adapters: A pipeline headers ${_a_src}")
elseif(super_livo_visual_a_FOUND)
  target_compile_definitions(${PROJECT_NAME} PUBLIC VFA_HAS_A=1)
  target_include_directories(${PROJECT_NAME} PUBLIC ${super_livo_visual_a_INCLUDE_DIRS})
  message(STATUS "visual_factor_adapters: A pipeline headers from installed package")
else()
  find_package(super_livo_visual_a QUIET)
endif()

add_executable(factor_injection_probe src/factor_injection_probe.cpp)
target_link_libraries(factor_injection_probe ${PROJECT_NAME})
ament_target_dependencies(factor_injection_probe rclcpp)
install(TARGETS factor_injection_probe DESTINATION lib/${PROJECT_NAME})

add_executable(a_odom_factor_exporter src/a_odom_factor_exporter.cpp)
target_link_libraries(a_odom_factor_exporter ${PROJECT_NAME})
ament_target_dependencies(a_odom_factor_exporter rclcpp nav_msgs)
# Some concurrent A/B/C build trees export headers but not complete package
# config files. Locate the existing shared library explicitly from this repo;
# never rebuild or modify those algorithm packages from the D build.
set(_vfa_b_lib "")
set(_vfa_c_lib "")
set(_vfa_repo_root "$ENV{SUPER_LIVO_ROOT}")
if(_vfa_repo_root AND NOT EXISTS "${_vfa_repo_root}/solution_b_tight_coupled")
  message(FATAL_ERROR "SUPER_LIVO_ROOT is not a Super-LIVO repository: ${_vfa_repo_root}")
endif()
foreach(_up ".." "../.." "../../.." "../../../..")
  if(_vfa_repo_root)
    break()
  endif()
  get_filename_component(_candidate_root "${CMAKE_CURRENT_SOURCE_DIR}/${_up}" ABSOLUTE)
  if(EXISTS "${_candidate_root}/third_party/FAST-LIVO2-ROS2" AND
     EXISTS "${_candidate_root}/solution_b_tight_coupled")
    set(_vfa_repo_root "${_candidate_root}")
    break()
  endif()
endforeach()
if(NOT _vfa_repo_root)
  message(FATAL_ERROR "Cannot locate Super-LIVO repository root from ${CMAKE_CURRENT_SOURCE_DIR}")
endif()
message(STATUS "visual_factor_adapters: repo root ${_vfa_repo_root}")
foreach(_candidate
    "${_vfa_repo_root}/build/super_livo_visual_b/libsuper_livo_visual_b.so"
    "${_vfa_repo_root}/install/super_livo_visual_b/lib/libsuper_livo_visual_b.so"
    "${_vfa_repo_root}/solution_b_tight_coupled/super_livo_visual_b/build/libsuper_livo_visual_b.so"
    "${_vfa_repo_root}/solution_b_tight_coupled/super_livo_visual_b/install/lib/libsuper_livo_visual_b.so")
  if(NOT _vfa_b_lib AND EXISTS "${_candidate}")
    set(_vfa_b_lib "${_candidate}")
  endif()
endforeach()
if(super_livo_visual_b_FOUND AND TARGET super_livo_visual_b::super_livo_visual_b)
  set(_vfa_b_lib super_livo_visual_b::super_livo_visual_b)
endif()
if(super_livo_visual_c_FOUND AND TARGET super_livo_visual_c::super_livo_visual_c)
  set(_vfa_c_lib super_livo_visual_c::super_livo_visual_c)
endif()
foreach(_candidate
    "${_vfa_repo_root}/solution_c_high_precision_vio/install/super_livo_visual_c/lib/libsuper_livo_visual_c.so"
    "${_vfa_repo_root}/install/super_livo_visual_c/lib/libsuper_livo_visual_c.so"
    "${_vfa_repo_root}/solution_c_high_precision_vio/build/super_livo_visual_c/libsuper_livo_visual_c.so")
  if(NOT _vfa_c_lib AND EXISTS "${_candidate}")
    set(_vfa_c_lib "${_candidate}")
  endif()
endforeach()
get_filename_component(_vfa_b_package "${_b_src}" DIRECTORY)
set(_vfa_b_pipeline "${_vfa_b_package}/src/pipeline/visual_pipeline.cpp")
if(_b_src AND _vfa_b_lib AND EXISTS "${_vfa_b_pipeline}")
  # B's pipeline is currently compiled only into visual_b_app, not its shared
  # algorithm library. Compile the unmodified upstream source into this
  # independent D-side host; do not edit B's app or CMake.
  set(_vfa_b_all_sources
    src/frontend/patch_tracker.cpp
    src/frontend/feature_lifecycle.cpp
    src/feature_map/feature_track.cpp
    src/feature_map/keyframe_manager.cpp
    src/constraint/lidar_visual_constraint.cpp
    src/constraint/msckf_constraint.cpp
    src/constraint/photometric_constraint.cpp
    src/estimator/rotation_refiner.cpp
    src/estimator/rotation_estimator.cpp
    src/pipeline/visual_pipeline.cpp)
  set(_vfa_b_source_paths "")
  foreach(_b_rel ${_vfa_b_all_sources})
    list(APPEND _vfa_b_source_paths "${_vfa_b_package}/${_b_rel}")
  endforeach()
  add_executable(b_factor_exporter src/b_factor_exporter.cpp ${_vfa_b_source_paths})
  target_link_libraries(b_factor_exporter ${PROJECT_NAME}
    ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)
  target_include_directories(b_factor_exporter PRIVATE ${_b_src} ${PCL_INCLUDE_DIRS})
  ament_target_dependencies(b_factor_exporter rclcpp sensor_msgs std_msgs cv_bridge
    super_livo_common pointcloud_colorizer fast_livo_split_msgs)
  install(TARGETS b_factor_exporter DESTINATION lib/${PROJECT_NAME})
  message(STATUS "visual_factor_adapters: B exporter ${_vfa_b_lib}")
else()
  message(WARNING "visual_factor_adapters: B exporter disabled; shared library not found")
endif()
get_filename_component(_vfa_a_package "${_a_src}" DIRECTORY)
set(_vfa_a_pipeline "${_vfa_a_package}/src/pipeline/visual_pipeline.cpp")
if(_a_src AND EXISTS "${_vfa_a_pipeline}" AND
   EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/a_pipeline_factor_exporter.cpp")
  set(_vfa_a_sources
    "${_vfa_a_package}/src/frontend/klt_frontend.cpp"
    "${_vfa_a_package}/src/constraint/depth_association.cpp"
    "${_vfa_a_package}/src/constraint/reprojection_constraint.cpp"
    "${_vfa_a_package}/src/constraint/degeneracy_gate.cpp"
    "${_vfa_a_package}/src/update/visual_update.cpp"
    "${_vfa_a_package}/src/pipeline/visual_pipeline.cpp"
    "${_vfa_a_package}/src/color/nn_color_transfer.cpp")
  add_executable(a_pipeline_factor_exporter
    src/a_pipeline_factor_exporter.cpp ${_vfa_a_sources})
  target_link_libraries(a_pipeline_factor_exporter ${PROJECT_NAME}
    ${PCL_LIBRARIES} OpenMP::OpenMP_CXX ${OpenCV_LIBS})
  target_include_directories(a_pipeline_factor_exporter PRIVATE
    ${_a_src} ${PCL_INCLUDE_DIRS})
  ament_target_dependencies(a_pipeline_factor_exporter
    rclcpp nav_msgs sensor_msgs std_msgs cv_bridge super_livo_common
    pointcloud_colorizer fast_livo_split_msgs)
  install(TARGETS a_pipeline_factor_exporter DESTINATION lib/${PROJECT_NAME})
  message(STATUS "visual_factor_adapters: A direct pipeline exporter enabled")
else()
  message(WARNING "visual_factor_adapters: A direct pipeline exporter disabled; sources not found")
endif()

get_filename_component(_vfa_c_package "${_c_src}" DIRECTORY)
set(_vfa_c_pipeline "${_vfa_c_package}/src/pipeline/visual_c_pipeline.cpp")
set(_vfa_c_all_sources "")
if(_c_src AND EXISTS "${_vfa_c_pipeline}" AND Ceres_FOUND)
  foreach(_c_rel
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
      src/pipeline/visual_c_pipeline.cpp)
    list(APPEND _vfa_c_all_sources "${_vfa_c_package}/${_c_rel}")
  endforeach()
  add_executable(c_factor_exporter src/c_factor_exporter.cpp ${_vfa_c_all_sources})
  target_link_libraries(c_factor_exporter ${PROJECT_NAME} Ceres::ceres ${OpenCV_LIBS})
  target_include_directories(c_factor_exporter PRIVATE
    ${_c_src}
    "${CMAKE_CURRENT_SOURCE_DIR}/../fast_livo_split/include")
  ament_target_dependencies(c_factor_exporter rclcpp sensor_msgs cv_bridge
    super_livo_common fast_livo_split_msgs)
  install(TARGETS c_factor_exporter DESTINATION lib/${PROJECT_NAME})
  message(STATUS "visual_factor_adapters: C exporter ${_vfa_c_lib}")
else()
  message(WARNING "visual_factor_adapters: C exporter disabled; current sources or Ceres unavailable")
endif()

install(TARGETS a_odom_factor_exporter DESTINATION lib/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(fast_livo_split_msgs fast_livo_split Eigen3)

if(BUILD_TESTING)
  set(_vfa_test_library_path "$<TARGET_FILE_DIR:${PROJECT_NAME}>")
  if(DEFINED ENV{LD_LIBRARY_PATH} AND NOT "$ENV{LD_LIBRARY_PATH}" STREQUAL "")
    string(APPEND _vfa_test_library_path ":$ENV{LD_LIBRARY_PATH}")
  endif()

  add_executable(test_visual_adapters tests/test_adapters.cpp)
  target_link_libraries(test_visual_adapters ${PROJECT_NAME})
  if(_a_src AND EXISTS "${_a_src}/${_a_header}")
    target_include_directories(test_visual_adapters PRIVATE ${_a_src})
    target_compile_definitions(test_visual_adapters PRIVATE VFA_HAS_A=1)
  endif()
  add_test(NAME test_visual_adapters COMMAND test_visual_adapters)
  set_tests_properties(test_visual_adapters PROPERTIES
    ENVIRONMENT "LD_LIBRARY_PATH=${_vfa_test_library_path}")

  add_executable(test_snapshot_retry tests/test_snapshot_retry.cpp)
  target_link_libraries(test_snapshot_retry ${PROJECT_NAME})
  add_test(NAME test_snapshot_retry COMMAND test_snapshot_retry)
  set_tests_properties(test_snapshot_retry PROPERTIES
    ENVIRONMENT "LD_LIBRARY_PATH=${_vfa_test_library_path}")

  if(TARGET c_factor_exporter)
    add_executable(test_lio_reset_export
      tests/test_lio_reset_export.cpp ${_vfa_c_all_sources})
    target_link_libraries(test_lio_reset_export
      ${PROJECT_NAME} Ceres::ceres ${OpenCV_LIBS})
    target_include_directories(test_lio_reset_export PRIVATE
      ${_c_src}
      "${CMAKE_CURRENT_SOURCE_DIR}/../fast_livo_split/include")
    target_compile_definitions(test_lio_reset_export PRIVATE
      VFA_EXPORTER_TESTING=1)
    ament_target_dependencies(test_lio_reset_export
      rclcpp sensor_msgs cv_bridge super_livo_common fast_livo_split_msgs)
    add_test(NAME test_lio_reset_export COMMAND test_lio_reset_export)
    set_tests_properties(test_lio_reset_export PROPERTIES
      ENVIRONMENT "LD_LIBRARY_PATH=${_vfa_test_library_path}")
  endif()
endif()
ament_package()
