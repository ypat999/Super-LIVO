cmake_minimum_required(VERSION 3.16)
project(super_livo_visual_a)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# Direct build-tree test executables must load this tree's libraries even when
# a previous workspace install contains another libsuper_livo_visual_a.so.
set(CMAKE_BUILD_RPATH_USE_ORIGIN ON)
list(APPEND CMAKE_BUILD_RPATH "$ORIGIN")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
list(APPEND CMAKE_PREFIX_PATH /usr)
find_package(Ceres REQUIRED)
# 可选 SURF 实验：不要求主 OpenCV 安装包含 xfeatures2d；可通过
# -DSURF_OPENCV_ROOT=<nonfree OpenCV 安装前缀> 单独指定。
set(SURF_OPENCV_ROOT "" CACHE PATH "非 free OpenCV 安装前缀（含 xfeatures2d）")
if(NOT "${SURF_OPENCV_ROOT}" STREQUAL "")
  # 实验前缀内统一使用同一源码树构建的 OpenCV 模块，避免 Debian d 后缀/
  # 内联布局差异导致跨构建 ABI 崩溃；不替换系统 OpenCV。
  set(OpenCV_DIR "${SURF_OPENCV_ROOT}/lib/cmake/opencv4" CACHE FILEPATH "" FORCE)
  find_package(OpenCV REQUIRED COMPONENTS
    core imgproc features2d flann calib3d video imgcodecs xfeatures2d)
else()
  find_package(OpenCV QUIET COMPONENTS xfeatures2d)
endif()
# 节点层新增依赖：图像/点云/里程计消息、cv_bridge、pcl、彩色点云包
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pointcloud_colorizer REQUIRED)
# A/B 共用算法：退化签名映射、各向异性先验、重投影方差模型（头文件库）
find_package(super_livo_common REQUIRED)
# 落盘彩色地图 PCD 需要 PCL io 组件（libpcl_io）；
# NN 染色最近邻搜索需要 kdtree 组件（libpcl_kdtree）
find_package(PCL REQUIRED COMPONENTS common io kdtree)
# 公共代码库 Super-LIO：本包只"引用"其资源（库级链接，不做话题级回灌）
find_package(super_lio REQUIRED)
# super_lio::lio 的 INTERFACE 带 OpenMP::OpenMP_CXX（pclomp 并行 GICP），
# 下游作用域必须自行 find_package 才能拿到该 imported target，
# 否则 CMake 退化成 -lOpenMP::OpenMP_CXX 字面量导致链接失败。
find_package(OpenMP REQUIRED)

# ---- 方案 A 算法库 ---------------------------------------------------------
add_library(${PROJECT_NAME} SHARED
  src/frontend/klt_frontend.cpp
  src/frontend/voxel_patch_map.cpp
  src/frontend/window_multiview_tracker.cpp
  src/constraint/depth_association.cpp
  src/constraint/reprojection_constraint.cpp
  src/constraint/degeneracy_gate.cpp
  src/update/visual_update.cpp
  src/navigation/visual_navigation_safety.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${super_livo_common_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen
  ${OpenCV_LIBS}
  OpenMP::OpenMP_CXX
)
target_link_libraries(${PROJECT_NAME} PRIVATE Ceres::ceres)
message(STATUS "Window multiview BA: Ceres enabled")

# ---- 方案 A 单体流水线（ROS 无关） ----------------------------------------
# 处理逻辑全部在这个不依赖 rclcpp 的类里：输入是普通类型，输出走 std::function
# 回调。Super-LIO 在同一进程内直接"推"数据给它，完全绕开 DDS 话题回环。
# （旧多 node 时代的 visual_a_node / visual_a_node_main 已删除。）
add_library(${PROJECT_NAME}_pipeline SHARED
  src/pipeline/visual_pipeline.cpp
  src/color/nn_color_transfer.cpp
)
target_include_directories(${PROJECT_NAME}_pipeline PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${super_livo_common_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}_pipeline
  ${PROJECT_NAME}
  ${PCL_LIBRARIES}
  OpenMP::OpenMP_CXX
)
ament_target_dependencies(${PROJECT_NAME}_pipeline pointcloud_colorizer)
if(NOT "${SURF_OPENCV_ROOT}" STREQUAL "" OR TARGET opencv_xfeatures2d)
  target_compile_definitions(${PROJECT_NAME}_pipeline PRIVATE SUPER_LIVO_HAVE_SURF=1)
  if(NOT "${SURF_OPENCV_ROOT}" STREQUAL "")
    target_link_libraries(${PROJECT_NAME}_pipeline ${OpenCV_LIBS})
  else()
    target_link_libraries(${PROJECT_NAME}_pipeline opencv_xfeatures2d)
  endif()
  message(STATUS "SURF experiment backend enabled: ${SURF_OPENCV_ROOT}")
else()
  message(STATUS "SURF experiment backend disabled (OpenCV xfeatures2d not found)")
endif()

# ---- 方案 A 独立可执行入口（单体） -----------------------------------------
# 同一进程内运行 Super-LIO 主干（super_lio::lio）与方案 A 视觉支路。
add_executable(visual_a_app src/app/visual_a_app.cpp)
if(NOT "${SURF_OPENCV_ROOT}" STREQUAL "" OR TARGET opencv_xfeatures2d)
  target_compile_definitions(visual_a_app PRIVATE SUPER_LIVO_SURF_EXPERIMENT=1)
endif()
target_include_directories(visual_a_app PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS}
  ${super_livo_common_INCLUDE_DIRS}
)
target_link_libraries(visual_a_app ${PROJECT_NAME} ${PROJECT_NAME}_pipeline ${PCL_LIBRARIES} super_lio::lio)
if(NOT "${SURF_OPENCV_ROOT}" STREQUAL "")
  ament_target_dependencies(visual_a_app rclcpp sensor_msgs nav_msgs geometry_msgs pcl_conversions pointcloud_colorizer)
  target_link_libraries(visual_a_app ${OpenCV_LIBS})
else()
  ament_target_dependencies(visual_a_app rclcpp sensor_msgs nav_msgs geometry_msgs cv_bridge pcl_conversions pointcloud_colorizer)
endif()

# ---- 独立最近邻染色工具（纯 PCL，不依赖 ROS） --------------------------------
# 对历史落盘的 super_livo_visual_a_colored.pcd / _uncolored.pcd 离线补做
# NN 染色；与退出时管线内走的 transferNNColor 同一实现。
add_executable(nn_color_transfer_app src/tools/nn_color_transfer_app.cpp)
target_include_directories(nn_color_transfer_app PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(nn_color_transfer_app ${PROJECT_NAME}_pipeline ${PCL_LIBRARIES})

# ---- 组合适配测试（默认不依赖 fast_livo_split_msgs） ----------------------
if(BUILD_TESTING)
  add_executable(test_factor_snapshot test/test_factor_snapshot.cpp)
  target_link_libraries(test_factor_snapshot ${PROJECT_NAME}_pipeline)
  add_test(NAME test_factor_snapshot COMMAND test_factor_snapshot)
  add_executable(test_color_pose_lookup test/test_color_pose_lookup.cpp)
  target_include_directories(test_color_pose_lookup PRIVATE include)
  target_link_libraries(test_color_pose_lookup Eigen3::Eigen)
  add_test(NAME test_color_pose_lookup COMMAND test_color_pose_lookup)
  add_executable(test_calibration_source test/test_calibration_source.cpp)
  target_include_directories(test_calibration_source PRIVATE ${super_livo_common_INCLUDE_DIRS})
  target_link_libraries(test_calibration_source Eigen3::Eigen ${OpenCV_LIBS})
  add_test(NAME test_calibration_source COMMAND test_calibration_source)
  add_executable(test_pose_correction_history test/test_pose_correction_history.cpp)
  target_include_directories(test_pose_correction_history PRIVATE include ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_pose_correction_history Eigen3::Eigen ${PCL_LIBRARIES})
  ament_target_dependencies(test_pose_correction_history pointcloud_colorizer)
  add_test(NAME test_pose_correction_history COMMAND test_pose_correction_history)
  add_executable(test_future_pose_buffer test/test_future_pose_buffer.cpp)
  target_include_directories(test_future_pose_buffer PRIVATE include)
  target_link_libraries(test_future_pose_buffer Eigen3::Eigen)
  add_test(NAME test_future_pose_buffer COMMAND test_future_pose_buffer)
  add_executable(test_color_archive test/test_color_archive.cpp)
  target_link_libraries(test_color_archive ${PROJECT_NAME}_pipeline)
  add_test(NAME test_color_archive COMMAND test_color_archive)
  add_executable(test_visual_update test/test_visual_update.cpp src/update/visual_update.cpp)
  target_include_directories(test_visual_update PRIVATE include ${super_livo_common_INCLUDE_DIRS})
  target_link_libraries(test_visual_update Eigen3::Eigen)
  add_test(NAME test_visual_update COMMAND test_visual_update)
  add_executable(test_eskf_pose_observation test/test_eskf_pose_observation.cpp)
  target_include_directories(test_eskf_pose_observation PRIVATE include)
  target_link_libraries(test_eskf_pose_observation super_lio::lio)
  add_test(NAME test_eskf_pose_observation COMMAND test_eskf_pose_observation)
  add_executable(test_eskf_injection_policy test/test_eskf_injection_policy.cpp)
  target_include_directories(test_eskf_injection_policy PRIVATE include)
  target_link_libraries(test_eskf_injection_policy Eigen3::Eigen)
  add_test(NAME test_eskf_injection_policy COMMAND test_eskf_injection_policy)
  add_executable(test_persistent_visual_anchor test/test_persistent_visual_anchor.cpp)
  target_include_directories(test_persistent_visual_anchor PRIVATE include)
  target_link_libraries(test_persistent_visual_anchor Eigen3::Eigen)
  add_test(NAME test_persistent_visual_anchor COMMAND test_persistent_visual_anchor)
  add_executable(test_visual_navigation_safety test/test_visual_navigation_safety.cpp)
  target_link_libraries(test_visual_navigation_safety ${PROJECT_NAME})
  add_test(NAME test_visual_navigation_safety COMMAND test_visual_navigation_safety)
  add_executable(test_window_multiview test/test_window_multiview.cpp)
  target_link_libraries(test_window_multiview ${PROJECT_NAME})
  add_test(NAME test_window_multiview COMMAND test_window_multiview)
  add_executable(test_voxel_patch_map test/test_voxel_patch_map.cpp)
  target_link_libraries(test_voxel_patch_map ${PROJECT_NAME})
  add_test(NAME test_voxel_patch_map COMMAND test_voxel_patch_map)

  # DT_RUNPATH is searched after LD_LIBRARY_PATH. ROS setup can therefore put
  # an older installed A library first unless the build directory is prepended
  # explicitly for ctest.
  get_property(a_all_tests DIRECTORY PROPERTY TESTS)
  set_tests_properties(${a_all_tests} PROPERTIES
    ENVIRONMENT "LD_LIBRARY_PATH=${CMAKE_CURRENT_BINARY_DIR}:$ENV{LD_LIBRARY_PATH}")
endif()

# 可选 LioFrame/VisualFactor 宿主与 FL2 修正帧桥。普通 A 构建默认 OFF，
# 只有 -DSUPER_LIVO_BUILD_COMBO=ON 且 source D 工作区后才查找 split messages。
option(SUPER_LIVO_BUILD_COMBO "Build A LioFrame image host and FL2 pose bridge" OFF)
if(SUPER_LIVO_BUILD_COMBO)
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/a_fl2_pose_bridge.cmake)
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/a_lio_image_host.cmake)
endif()

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/run_combo_group.sh scripts/record_tum.py
  DESTINATION share/${PROJECT_NAME}/scripts
)
install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_pipeline visual_a_app nn_color_transfer_app
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  # 可执行文件必须装到 lib/<pkg>，ros2 run / ros2 launch 才能按包名找到它
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)

ament_export_include_directories(include)
ament_export_dependencies(rclcpp Eigen3 OpenCV sensor_msgs nav_msgs geometry_msgs cv_bridge pcl_conversions pointcloud_colorizer super_livo_common)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_package()
