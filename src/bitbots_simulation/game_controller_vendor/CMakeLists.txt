cmake_minimum_required(VERSION 3.21)
project(game_controller_vendor)

find_package(ament_cmake REQUIRED)
find_package(bitbots_cargo REQUIRED)

set(GAME_CONTROLLER_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../lib/GameController")

cargo_pyo3_extension(
  PACKAGE
  game_controller_py
  MODULE
  game_controller
  MANIFEST_PATH
  "${GAME_CONTROLLER_ROOT}/game_controller_py/Cargo.toml"
  PROFILE
  release
  LOCKED
  SKIP_CARGO_TEST)

install(DIRECTORY "${GAME_CONTROLLER_ROOT}/config"
        DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(game_controller_import test/test_import.py)
endif()

ament_package()
