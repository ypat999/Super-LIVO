cmake_minimum_required(VERSION 3.16)
project(pointcloud_colorizer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/image_sync.cpp
  src/pose_interpolation.cpp
  src/projection.cpp
  src/occlusion_check.cpp
  src/rgb_assignment.cpp
  src/colorizer_pipeline.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen
  ${OpenCV_LIBS}
)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake REQUIRED)
  add_executable(test_occlusion_check test/test_occlusion_check.cpp)
  target_link_libraries(test_occlusion_check ${PROJECT_NAME})
  add_test(NAME test_occlusion_check COMMAND test_occlusion_check)
endif()

ament_export_include_directories(include)
ament_export_dependencies(rclcpp Eigen3 OpenCV)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_package()
