#!/bin/bash
# Emergency button on the PC: hold space to let the robot run.
#   publisher.sh <robot_name> | <BB_DOMAIN_ID> <IP_ADDRESS>
# The arguments are the ones of scripts/bind_robot.sh (domain and zenoh router of the robot).

[ -n "$1" ] || { echo "Usage: publisher.sh <robot_name> | <BB_DOMAIN_ID> <IP_ADDRESS>"; exit 1; }
cd "$(dirname "$0")/../../../.." || exit 1
source scripts/bind_robot.sh "$@" || exit 1
pixi run -e default emergency_publisher
