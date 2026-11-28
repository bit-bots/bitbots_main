cmake_minimum_required(VERSION 3.5)
project(bitbots_extrinsic_calibration)

# Add support for C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Build with -O2 optimizations and debug symbols by default, without disabling
# assertions (unlike CMake's built-in RelWithDebInfo, which defines NDEBUG).
if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  add_compile_options(-O2 -g)
endif()

find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
find_package(bitbots_docs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rot_conv REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_compile_options(-Wall -Werror -Wno-unused)

add_executable(extrinsic_calibration src/extrinsic_calibration.cpp)

ament_target_dependencies(
  extrinsic_calibration
  ament_cmake
  bitbots_docs
  rclcpp
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  rot_conv)

enable_bitbots_docs()

add_library(head_imu src/head_imu.cpp)
target_include_directories(head_imu PUBLIC include)
target_link_libraries(head_imu PUBLIC Eigen3::Eigen)

add_executable(extrinsic_camera_with_imu_calibration
               src/extrinsic_camera_with_imu_calibration.cpp)
target_link_libraries(extrinsic_camera_with_imu_calibration head_imu)
ament_target_dependencies(
  extrinsic_camera_with_imu_calibration
  geometry_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_eigen
  tf2_ros)

install(TARGETS extrinsic_calibration extrinsic_camera_with_imu_calibration
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(head_imu_test test/test_head_imu.cpp)
  target_link_libraries(head_imu_test head_imu)
endif()

ament_package()
