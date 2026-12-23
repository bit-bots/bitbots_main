cmake_minimum_required(VERSION 3.5)
project(bitbots_parameter_blackboard)

find_package(bitbots_docs REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

enable_bitbots_docs()

# Python install
ament_python_install_package(${PROJECT_NAME})

# Copy config and launch files
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(field_configs test/test_field_configs.py
                        PYTHON_EXECUTABLE "${PYTHON_EXECUTABLE}")
endif()

ament_package()
