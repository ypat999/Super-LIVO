cmake_minimum_required(VERSION 3.16)
project(hik_camera_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3 -Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# 海康 MVS SDK（设备上默认安装在 /opt/MVS）
set(MVS_ROOT "/opt/MVS" CACHE PATH "MVS SDK 根目录")

add_executable(hik_camera_publisher src/hik_camera_publisher.cpp)
target_include_directories(hik_camera_publisher PRIVATE ${MVS_ROOT}/include)
target_link_libraries(hik_camera_publisher
  ${MVS_ROOT}/lib/aarch64/libMvCameraControl.so
  ${OpenCV_LIBS})
target_include_directories(hik_camera_publisher PRIVATE ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(hik_camera_publisher rclcpp sensor_msgs)
# 运行时不必再设 LD_LIBRARY_PATH
set_target_properties(hik_camera_publisher PROPERTIES
  BUILD_RPATH "${MVS_ROOT}/lib/aarch64"
  INSTALL_RPATH "${MVS_ROOT}/lib/aarch64")

add_executable(hik_raw_recorder src/hik_raw_recorder.cpp)
target_include_directories(hik_raw_recorder PRIVATE ${MVS_ROOT}/include)
target_link_libraries(hik_raw_recorder
  ${MVS_ROOT}/lib/aarch64/libMvCameraControl.so
  pthread)
set_target_properties(hik_raw_recorder PROPERTIES
  BUILD_RPATH "${MVS_ROOT}/lib/aarch64"
  INSTALL_RPATH "${MVS_ROOT}/lib/aarch64")

install(TARGETS hik_camera_publisher hik_raw_recorder
  DESTINATION lib/${PROJECT_NAME})

ament_package()
