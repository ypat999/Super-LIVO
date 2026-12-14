cmake_minimum_required(VERSION 3.16)
project(super_livo_visual_b)

# super_lio 以 C++20 构建；继承其类布局时必须保持同一语言标准（尤其 std::function）。
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
# 节点层新增依赖：图像/点云/里程计/IMU 消息、cv_bridge、pcl、彩色点云包
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pointcloud_colorizer REQUIRED)
# A/B 共用算法：退化签名映射、各向异性先验、重投影方差模型（头文件库）
find_package(super_livo_common REQUIRED)
# 落盘彩色地图 PCD 需要 PCL io 组件（libpcl_io）
find_package(PCL REQUIRED COMPONENTS common io)
# 公共代码库 Super-LIO：本包只"引用"其资源（库级链接，不做话题级回灌）
find_package(super_lio REQUIRED)
# 同方案 A：lio 的 INTERFACE 依赖 OpenMP::OpenMP_CXX，需在本作用域建立 target
find_package(OpenMP REQUIRED)

# ---- 方案 B 算法库 ---------------------------------------------------------
add_library(${PROJECT_NAME} SHARED
  src/frontend/patch_tracker.cpp
  src/frontend/feature_lifecycle.cpp
  src/feature_map/feature_track.cpp
  src/feature_map/keyframe_manager.cpp
  src/constraint/lidar_visual_constraint.cpp
  src/constraint/msckf_constraint.cpp
  src/constraint/photometric_constraint.cpp
  src/estimator/rotation_refiner.cpp
  src/estimator/rotation_estimator.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${super_livo_common_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen
  ${OpenCV_LIBS}
)

# ---- 方案 B 独立可执行入口 -------------------------------------------------
# 同一进程内运行 Super-LIO 主干（super_lio::lio）与方案 B 视觉支路，
# 约束写回通过继承 SuperLIO 的 ExternalObserve() 在代码级完成。
# 视觉支路逻辑在 VisualPipeline（ROS 无关），输入由进程内钩子直推。
add_executable(visual_b_app
  src/app/visual_b_app.cpp
  src/pipeline/visual_pipeline.cpp)
target_include_directories(visual_b_app PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS}
  ${super_livo_common_INCLUDE_DIRS}
)
target_link_libraries(visual_b_app ${PROJECT_NAME} ${PCL_LIBRARIES} super_lio::lio)
ament_target_dependencies(visual_b_app rclcpp sensor_msgs nav_msgs geometry_msgs cv_bridge pcl_conversions pointcloud_colorizer)

# ---- 轻量回归测试（不依赖 GTest/ROS 运行时） ------------------------------
include(CTest)
if(BUILD_TESTING)
  add_executable(test_feature_geometry
    tests/test_feature_geometry.cpp
    src/feature_map/feature_track.cpp
    src/feature_map/keyframe_manager.cpp
    src/constraint/msckf_constraint.cpp
  )
  target_include_directories(test_feature_geometry PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_link_libraries(test_feature_geometry PRIVATE Eigen3::Eigen)
  add_test(NAME feature_geometry COMMAND test_feature_geometry)

  add_executable(test_visual_factor tests/test_visual_factor.cpp)
  target_include_directories(test_visual_factor PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_link_libraries(test_visual_factor PRIVATE Eigen3::Eigen)
  add_test(NAME visual_factor COMMAND test_visual_factor)

  add_executable(test_anchor_mismatch
    tests/test_anchor_mismatch.cpp
    src/constraint/lidar_visual_constraint.cpp
    src/feature_map/feature_track.cpp
  )
  target_include_directories(test_anchor_mismatch PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${super_livo_common_INCLUDE_DIRS}
  )
  target_link_libraries(test_anchor_mismatch PRIVATE Eigen3::Eigen)
  add_test(NAME anchor_mismatch COMMAND test_anchor_mismatch)

  add_executable(test_online_view_fusion tests/test_online_view_fusion.cpp)
  target_include_directories(test_online_view_fusion PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_link_libraries(test_online_view_fusion PRIVATE Eigen3::Eigen)
  add_test(NAME online_view_fusion COMMAND test_online_view_fusion)
endif()

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
install(TARGETS ${PROJECT_NAME} visual_b_app
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  # 可执行文件必须装到 lib/<pkg>，ros2 run / ros2 launch 才能按包名找到它
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)

ament_export_include_directories(include)
ament_export_dependencies(rclcpp Eigen3 OpenCV sensor_msgs nav_msgs geometry_msgs cv_bridge pcl_conversions pointcloud_colorizer super_livo_common)
# 公共头文件包含 super_lio.h；链接/继承该库的下游目标也必须使用 C++20。
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_compile_features(visual_b_app PRIVATE cxx_std_20)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_package()
