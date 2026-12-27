cmake_minimum_required(VERSION 3.16)
project(super_livo_visual_b)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(super_lio REQUIRED)
find_package(OpenMP REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc video calib3d)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS kdtree)
find_package(rosbag2_cpp REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

# B-Lite requires the reviewed ESKF rollback overload. Link the explicitly
# rebuilt library when provided instead of silently using an older install.
set(B_LITE_SUPER_LIO_LIBRARY "" CACHE FILEPATH
    "Exact liblio.so built from the B-Lite Super-LIO source tree")
if(B_LITE_SUPER_LIO_LIBRARY)
  if(NOT EXISTS "${B_LITE_SUPER_LIO_LIBRARY}")
    message(FATAL_ERROR "B_LITE_SUPER_LIO_LIBRARY does not exist")
  endif()
  if(NOT TARGET super_lio::lio)
    message(FATAL_ERROR "super_lio::lio imported target is required")
  endif()
  # Preserve all transitive ROS/PCL dependencies but replace only the library.
  get_target_property(_lio_interface_link super_lio::lio INTERFACE_LINK_LIBRARIES)
  set(B_LITE_LIO_TARGET super_lio::lio)
else()
  set(B_LITE_LIO_TARGET super_lio::lio)
endif()

add_library(${PROJECT_NAME}_core SHARED
  src/visual_update.cpp
  src/rotation_estimator.cpp
  src/rotation_refiner.cpp
  src/voxel_patch_map.cpp
  src/voxel_pose_refiner.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
if(B_LITE_SUPER_LIO_LIBRARY)
  set_target_properties(super_lio::lio PROPERTIES
    IMPORTED_LOCATION "${B_LITE_SUPER_LIO_LIBRARY}"
    IMPORTED_LOCATION_RELEASE "${B_LITE_SUPER_LIO_LIBRARY}"
  )
  if(B_LITE_SUPER_LIO_SOURCE_INCLUDE)
    target_include_directories(${PROJECT_NAME}_core BEFORE PUBLIC
      "${B_LITE_SUPER_LIO_SOURCE_INCLUDE}"
    )
  endif()
endif()
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  Eigen3::Eigen
  ${B_LITE_LIO_TARGET}
  OpenMP::OpenMP_CXX
  ${OpenCV_LIBS}
)

add_executable(visual_b_app src/app/visual_b_app.cpp)
target_link_libraries(visual_b_app PRIVATE ${PROJECT_NAME}_core ${PCL_LIBRARIES})
ament_target_dependencies(visual_b_app PUBLIC
  rclcpp sensor_msgs cv_bridge pcl_conversions rosbag2_cpp livox_ros_driver2
)
install(TARGETS visual_b_app
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Wpedantic)

include(CTest)
if(BUILD_TESTING)
  add_executable(test_projection tests/test_projection.cpp)
  target_link_libraries(test_projection PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME projection COMMAND test_projection)

  add_executable(test_frontend_queue tests/test_frontend_queue.cpp)
  target_link_libraries(test_frontend_queue PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME frontend_queue COMMAND test_frontend_queue)

  add_executable(test_eskf_update tests/test_eskf_update.cpp)
  target_link_libraries(test_eskf_update PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME eskf_update COMMAND test_eskf_update)

  add_executable(test_diagnostics tests/test_diagnostics.cpp)
  target_link_libraries(test_diagnostics PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME diagnostics
           COMMAND test_diagnostics ${CMAKE_CURRENT_BINARY_DIR}/diagnostics_audit)

  add_executable(test_perturbation_recovery tests/test_perturbation_recovery.cpp)
  target_link_libraries(test_perturbation_recovery PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME perturbation_recovery
           COMMAND test_perturbation_recovery
                   ${CMAKE_CURRENT_BINARY_DIR}/perturbation_recovery.csv)

  add_executable(test_color_sampling tests/test_color_sampling.cpp)
  target_link_libraries(test_color_sampling PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME color_sampling COMMAND test_color_sampling)

  add_executable(test_photometric tests/test_photometric.cpp)
  target_link_libraries(test_photometric PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME photometric COMMAND test_photometric)

  add_executable(test_colored_map_store tests/test_colored_map_store.cpp)
  target_link_libraries(test_colored_map_store PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME colored_map_store COMMAND test_colored_map_store)

  add_executable(test_information_modalities
                 tests/test_information_modalities.cpp)
  target_link_libraries(test_information_modalities
                        PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME information_modalities COMMAND test_information_modalities)

  add_executable(test_mapping_coordinate_contract
                 tests/test_mapping_coordinate_contract.cpp)
  target_link_libraries(test_mapping_coordinate_contract
                        PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME mapping_coordinate_contract
           COMMAND test_mapping_coordinate_contract)

  add_executable(test_persistent_anchor_store
                 tests/test_persistent_anchor_store.cpp)
  target_link_libraries(test_persistent_anchor_store
                        PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME persistent_anchor_store
           COMMAND test_persistent_anchor_store)

  add_executable(test_rotation_refinement tests/test_rotation_refinement.cpp)
  target_link_libraries(test_rotation_refinement
                        PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME rotation_refinement COMMAND test_rotation_refinement)

  add_executable(test_online_view_fusion tests/test_online_view_fusion.cpp)
  target_link_libraries(test_online_view_fusion
                        PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME online_view_fusion COMMAND test_online_view_fusion)

  add_executable(test_runtime_pipeline tests/test_runtime_pipeline.cpp)
  target_link_libraries(test_runtime_pipeline PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME runtime_pipeline COMMAND test_runtime_pipeline)

  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  add_test(NAME export_rgb255_view
           COMMAND ${Python3_EXECUTABLE}
                   ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_export_rgb255_view.py -v)

  set(B_LITE_TEST_LD_PATH "${CMAKE_CURRENT_BINARY_DIR}:$ENV{LD_LIBRARY_PATH}")
  if(B_LITE_SUPER_LIO_LIBRARY)
    get_filename_component(_lio_lib_dir "${B_LITE_SUPER_LIO_LIBRARY}" DIRECTORY)
    set(B_LITE_TEST_LD_PATH "${_lio_lib_dir}:${B_LITE_TEST_LD_PATH}")
  endif()
  set_tests_properties(projection frontend_queue eskf_update diagnostics perturbation_recovery
                       color_sampling photometric colored_map_store
                       information_modalities mapping_coordinate_contract
                       persistent_anchor_store rotation_refinement
                       online_view_fusion runtime_pipeline export_rgb255_view PROPERTIES
    ENVIRONMENT "LD_LIBRARY_PATH=${B_LITE_TEST_LD_PATH}")
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}_core
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_include_directories(include)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 super_lio OpenMP)
ament_package()
