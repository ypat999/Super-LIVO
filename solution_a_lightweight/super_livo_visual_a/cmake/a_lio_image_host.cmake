# Optional unified LioFrame -> A visual pipeline -> VisualFactor host.
find_package(fast_livo_split_msgs REQUIRED)
find_package(fast_livo_split REQUIRED)

add_executable(a_lio_image_node src/combo/a_lio_image_node.cpp)
target_include_directories(a_lio_image_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS}
  ${super_livo_common_INCLUDE_DIRS}
)
target_link_libraries(a_lio_image_node
  ${PROJECT_NAME}_pipeline
  a_fl2_pose_bridge_msg
  fast_livo_split::fast_livo_split_types
  ${PCL_LIBRARIES}
  OpenMP::OpenMP_CXX
)
ament_target_dependencies(a_lio_image_node
  rclcpp sensor_msgs std_msgs cv_bridge pcl_conversions
  fast_livo_split_msgs super_livo_common
)
if(BUILD_TESTING)
  add_executable(test_lio_image_mapping test/test_lio_image_mapping.cpp)
  target_link_libraries(test_lio_image_mapping a_fl2_pose_bridge_msg)
  add_test(NAME test_lio_image_mapping COMMAND test_lio_image_mapping)
endif()

install(TARGETS a_lio_image_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
