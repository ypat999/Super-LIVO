# Optional A-side bounded 6D correction bridge for unmodified FL2 VIO.
# 仅由上层显式 include；不在此调用 ament_package()。
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(fast_livo_split_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

set(A_FL2_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")

add_library(a_fl2_pose_bridge_logic STATIC
  ${A_FL2_ROOT}/src/combo/fl2_pose_bridge.cpp
)
target_include_directories(a_fl2_pose_bridge_logic PUBLIC
  $<BUILD_INTERFACE:${A_FL2_ROOT}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(a_fl2_pose_bridge_logic Eigen3::Eigen)
target_compile_features(a_fl2_pose_bridge_logic PUBLIC cxx_std_17)

add_library(a_fl2_pose_bridge_msg STATIC
  ${A_FL2_ROOT}/src/combo/fl2_pose_bridge_msg.cpp
)
target_include_directories(a_fl2_pose_bridge_msg PUBLIC
  $<BUILD_INTERFACE:${A_FL2_ROOT}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(a_fl2_pose_bridge_msg
  a_fl2_pose_bridge_logic
  Eigen3::Eigen
)
ament_target_dependencies(a_fl2_pose_bridge_msg
  rclcpp geometry_msgs fast_livo_split_msgs
)
target_compile_features(a_fl2_pose_bridge_msg PUBLIC cxx_std_17)

add_executable(a_fl2_pose_bridge ${A_FL2_ROOT}/src/combo/a_fl2_pose_bridge.cpp)
target_link_libraries(a_fl2_pose_bridge a_fl2_pose_bridge_msg)
ament_target_dependencies(a_fl2_pose_bridge
  rclcpp geometry_msgs fast_livo_split_msgs
)

if(BUILD_TESTING)
  add_executable(test_fl2_pose_bridge ${A_FL2_ROOT}/test/fl2_pose_bridge_test.cpp)
  target_link_libraries(test_fl2_pose_bridge a_fl2_pose_bridge_msg)
  target_compile_definitions(test_fl2_pose_bridge PRIVATE FL2_BRIDGE_HAS_ROS_MSG=1)
  add_test(NAME test_fl2_pose_bridge COMMAND test_fl2_pose_bridge)
endif()

install(TARGETS a_fl2_pose_bridge
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS a_fl2_pose_bridge_logic a_fl2_pose_bridge_msg
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
