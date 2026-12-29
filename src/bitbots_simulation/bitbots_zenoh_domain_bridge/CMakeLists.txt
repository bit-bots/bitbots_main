cmake_minimum_required(VERSION 3.21)
project(bitbots_zenoh_domain_bridge)

find_package(ament_cmake REQUIRED)
find_package(bitbots_cargo REQUIRED)

cargo_binary(zenoh_domain_bridge PACKAGE bitbots_zenoh_domain_bridge)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_zenoh_domain_bridge
                        test/test_zenoh_domain_bridge.py TIMEOUT 60)
endif()

ament_package()
