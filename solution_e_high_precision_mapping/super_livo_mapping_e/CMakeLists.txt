cmake_minimum_required(VERSION 3.16)
project(super_livo_mapping_e)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)

file(GLOB_RECURSE E_SOURCES CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/src/data/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/calibration/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/trajectory/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/map/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/factors/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/optimizer/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/frontend/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/reconstruction/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/evaluation/*.cpp"
)

add_library(${PROJECT_NAME} SHARED ${E_SOURCES})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_compile_definitions(${PROJECT_NAME} PRIVATE ${PCL_DEFINITIONS}
  E_PACKAGE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen
  Ceres::ceres
  ${OpenCV_LIBS}
  ${PCL_LIBRARIES}
  yaml-cpp
  nlohmann_json::nlohmann_json
  OpenSSL::Crypto
)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
  rclcpp sensor_msgs geometry_msgs nav_msgs cv_bridge
  rosbag2_cpp rosbag2_storage livox_ros_driver2
)

add_executable(e_mapping src/app/e_mapping.cpp)
target_link_libraries(e_mapping ${PROJECT_NAME})
ament_target_dependencies(e_mapping rclcpp rosbag2_cpp rosbag2_storage)

add_executable(e_pose_graph src/app/e_pose_graph.cpp)
target_link_libraries(e_pose_graph ${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  file(GLOB E_TESTS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_*.cpp")
  foreach(test_source ${E_TESTS})
    get_filename_component(test_name ${test_source} NAME_WE)
    ament_add_gtest(${test_name} ${test_source})
    target_link_libraries(${test_name} ${PROJECT_NAME})
    if(test_name STREQUAL "test_pose_graph")
      add_dependencies(${test_name} e_pose_graph)
      target_compile_definitions(${test_name} PRIVATE
        E_POSE_GRAPH_BINARY="$<TARGET_FILE:e_pose_graph>")
    endif()
    set_tests_properties(${test_name} PROPERTIES
      ENVIRONMENT "LD_LIBRARY_PATH=${CMAKE_BINARY_DIR}:$ENV{LD_LIBRARY_PATH}")
  endforeach()
  if(Python3_Interpreter_FOUND)
    add_test(NAME test_trajectory_metrics_py
      COMMAND ${Python3_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/scripts/test_trajectory_metrics.py)
    set_tests_properties(test_trajectory_metrics_py PROPERTIES
      ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts")
    add_test(NAME test_audit_colored_pcd_py
      COMMAND ${Python3_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_audit_colored_pcd.py)
    set_tests_properties(test_audit_colored_pcd_py PROPERTIES
      ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts")
    add_test(NAME test_loop_verification_py
      COMMAND ${Python3_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_loop_verification.py)
    set_tests_properties(test_loop_verification_py PROPERTIES
      ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts")
    add_test(NAME test_rtk_control_points_py
      COMMAND ${Python3_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_rtk_control_points.py)
    set_tests_properties(test_rtk_control_points_py PROPERTIES
      ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts")
    add_test(NAME test_ntu_prism_py
      COMMAND ${Python3_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ntu_prism.py)
    set_tests_properties(test_ntu_prism_py PROPERTIES
      ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts")
    add_test(NAME test_evaluation_regression_gates_py
      COMMAND ${Python3_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_evaluation_regression_gates.py)
    set_tests_properties(test_evaluation_regression_gates_py PROPERTIES
      ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts")
    add_test(NAME test_map_layer_diagnostics_py
      COMMAND ${Python3_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_map_layer_diagnostics.py)
    set_tests_properties(test_map_layer_diagnostics_py PROPERTIES
      ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts")
  endif()
endif()

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  INCLUDES DESTINATION include
)
install(TARGETS e_mapping e_pose_graph RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS
  scripts/inspect_bag.py
  scripts/compare_trajectory.py
  scripts/compare_pointcloud.py
  scripts/compare_projection.py
  scripts/evaluate_experiment.py
  scripts/trajectory_metrics.py
  scripts/aggregate_evaluation.py
  scripts/audit_colored_pcd.py
  scripts/diagnose_map_layers.py
  scripts/evaluate_ntu_prism.py
  scripts/evaluate_rtk_control_points.py
  scripts/verify_loop_candidates.py
  scripts/run_synthetic_regression.py
  scripts/reconstruct_surface.py
  DESTINATION lib/${PROJECT_NAME}
  OPTIONAL
)

ament_export_include_directories(include)
ament_export_dependencies(rclcpp sensor_msgs geometry_msgs nav_msgs cv_bridge
  rosbag2_cpp rosbag2_storage livox_ros_driver2 Eigen3 OpenCV Ceres PCL yaml-cpp)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_package()
