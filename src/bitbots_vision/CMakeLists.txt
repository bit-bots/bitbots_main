cmake_minimum_required(VERSION 3.22)
project(bitbots_vision)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(soccer_vision_2d_msgs REQUIRED)
find_package(soccer_vision_attribute_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

include(cmake/ggml.cmake)
include(cmake/shaders.cmake)

generate_parameter_library(vision_parameters config/vision_parameters.yaml)

# ---------------------------------------------------------------------------
# Processing library (independent of the inference) – used by tests and the
# handler
# ---------------------------------------------------------------------------
add_library(bitbots_vision_processing SHARED src/rfdetr_processing.cpp
                                             src/debug_image.cpp)

target_include_directories(
  bitbots_vision_processing
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(bitbots_vision_processing PUBLIC ${OpenCV_LIBS})

# ---------------------------------------------------------------------------
# Inference engine – independent of ROS
# ---------------------------------------------------------------------------
add_library(
  bitbots_vision_engine SHARED
  src/rfdetr_model.cpp src/rfdetr_engine.cpp src/graph_engine.cpp
  src/vulkan_engine.cpp ${SHADER_OUTPUTS})

target_include_directories(
  bitbots_vision_engine
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>
  PRIVATE ${SHADER_OUTPUT_DIR})

target_link_libraries(
  bitbots_vision_engine
  PUBLIC bitbots_vision_processing
  PRIVATE ggml ggml-vulkan)
# Other libraries in the same process might contain another version of ggml
target_link_options(bitbots_vision_engine PRIVATE "-Wl,--exclude-libs,ALL")

add_executable(rfdetr_benchmark src/rfdetr_benchmark.cpp)
target_link_libraries(rfdetr_benchmark bitbots_vision_engine)

# ---------------------------------------------------------------------------
# Full vision library (includes the inference handler) – used by the node
# ---------------------------------------------------------------------------
add_library(bitbots_vision_lib SHARED src/rfdetr_handler.cpp
                                      src/image_message.cpp)

target_include_directories(
  bitbots_vision_lib
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

target_link_libraries(
  bitbots_vision_lib PUBLIC bitbots_vision_processing bitbots_vision_engine
                            vision_parameters)

ament_target_dependencies(bitbots_vision_lib PUBLIC rclcpp sensor_msgs)

# ---------------------------------------------------------------------------
# vision node executable
# ---------------------------------------------------------------------------
add_executable(vision src/vision_node.cpp)

target_link_libraries(vision bitbots_vision_lib)

ament_target_dependencies(
  vision
  backward_ros
  cv_bridge
  rclcpp
  sensor_msgs
  soccer_vision_2d_msgs
  soccer_vision_attribute_msgs
  std_msgs
  vision_msgs)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_candidate test/test_candidate.cpp)
  target_link_libraries(test_candidate bitbots_vision_processing)

  ament_add_gtest(test_debug_image test/test_debug_image.cpp)
  target_link_libraries(test_debug_image bitbots_vision_processing)

  ament_add_gtest(test_rfdetr_processing test/test_rfdetr_processing.cpp)
  target_link_libraries(test_rfdetr_processing bitbots_vision_processing)

  ament_add_gtest(test_image_message test/test_image_message.cpp)
  target_link_libraries(test_image_message bitbots_vision_lib)

  ament_add_gtest(test_rfdetr_engine test/test_rfdetr_engine.cpp TIMEOUT 300)
  target_link_libraries(test_rfdetr_engine bitbots_vision_lib ggml)
endif()

install(TARGETS vision rfdetr_benchmark bitbots_vision_lib bitbots_vision_engine
                bitbots_vision_processing DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
