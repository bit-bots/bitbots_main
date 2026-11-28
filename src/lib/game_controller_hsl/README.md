# Game Controller Client (RoboCup Humanoid League)

[![Build and Test (humble)](../../actions/workflows/build_and_test_humble.yaml/badge.svg?branch=rolling)](../../actions/workflows/build_and_test_humble.yaml?query=branch:rolling)
[![Build and Test (jazzy)](../../actions/workflows/build_and_test_jazzy.yaml/badge.svg?branch=rolling)](../../actions/workflows/build_and_test_jazzy.yaml?query=branch:rolling)
[![Build and Test (rolling)](../../actions/workflows/build_and_test_rolling.yaml/badge.svg?branch=rolling)](../../actions/workflows/build_and_test_rolling.yaml?query=branch:rolling)

This is the client for the humanoid league game controller. It communicates with the game controller via UDP and publishes the game state.

In this repository it runs on the Bit-Bots core stack instead of ROS 2 (`bb launch game_controller_hsl game_controller.launch.yaml`, `python -m game_controller_hsl.sim_gamestate` to set game states manually). The messages are part of `bitbots_msgs` (`game_controller_hsl_interfaces`). The upstream repository needs the same change.

## Still work in progress