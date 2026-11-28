#!/bin/bash
# Regenerates tests/golden/vectors.txt from the original C++ implementation (tag ros2-migration-basis): the unit
# conversions of motor.cc and the CRCs of crc8.cc/crc16.cc are extracted unchanged and evaluated on fixed inputs.
# Run from the repository root inside the pixi environment: bash src/bitbots_lowlevel/bitbots_livelybot/tests/golden/generate.sh
set -euo pipefail
OUT=src/bitbots_lowlevel/bitbots_livelybot/tests/golden
TMP=$(mktemp -d)
SDK=src/lib/livelybot_hardware_sdk/src/livelybot_serial
git show ros2-migration-basis:$SDK/src/crc/crc8.cc | sed 's/#include "crc8.h"/#include <cstdint>/' > $TMP/crc8.cc
git show ros2-migration-basis:$SDK/src/crc/crc16.cc | sed 's/#include "crc16.h"/#include <cstdint>/' > $TMP/crc16.cc
# The conversion member functions (from pos_float2int to vel_int2float) as free functions
git show ros2-migration-basis:$SDK/src/hardware/motor.cc \
  | sed -n '/^inline int16_t motor::pos_float2int/,/^void motor::fresh_cmd_int16/p' | sed '$d' \
  | sed -e 's/motor:://' -e 's/RCLCPP_[A-Z]*(.*);/;/' > $TMP/conversions.inc
git show ros2-migration-basis:$SDK/include/hardware/motor.h | sed -n '/^#define my_2pi/,/^#define my_pi/p' > $TMP/consts.inc
git show ros2-migration-basis:$SDK/include/hardware/motor.h | sed -n '/^enum motor_type/,/^};/p' > $TMP/types.inc
git show ros2-migration-basis:$SDK/include/hardware/motor.h | sed -n '/^enum pos_vel_convert_type/,/^};/p' > $TMP/pvtypes.inc
cp $OUT/harness.cpp $TMP/
c++ -O2 -std=c++17 -I$TMP -o $TMP/harness $TMP/harness.cpp
$TMP/harness > $OUT/vectors.txt
rm -rf $TMP
echo "wrote $OUT/vectors.txt ($(wc -l < $OUT/vectors.txt) lines)"
