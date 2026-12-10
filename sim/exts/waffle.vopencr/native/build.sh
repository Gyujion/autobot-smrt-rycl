#!/bin/bash
# Build the virtual OpenCR: the vendored firmware + libraries (unmodified, checked against VENDOR.sha256) with
# waffle.patch applied (the same patch firmware/flash.sh puts on the real board), linked with the host HAL into
# ../bin/libvopencr.so. The firmware sources live in the repo firmware/ (vendor/, waffle.patch), shared with the real board.
set -euo pipefail
cd "$(dirname "$0")"
FW=../../../../firmware
(cd $FW/vendor && sha256sum --quiet -c ../VENDOR.sha256) || { echo "vendor sources differ from VENDOR.sha256" >&2; exit 1; }
V=$(mktemp -d); trap 'rm -rf "$V"' EXIT
cp -r $FW/vendor/. "$V"
patch -s -p1 -d "$V" < $FW/waffle.patch
INC="-Ihal -I$V/Dynamixel2Arduino/src -I$V/IMU -I$V/OLLO -I$V/RC100 -I$V/turtlebot3_ros2/src -I$V/turtlebot3_ros2/include"
OUT=../bin/libvopencr.so
mkdir -p ../bin
SRC="$(find $V -name '*.cpp' | sort) hal/hal.cpp hal/servo_bus.cpp hal/api.cpp"
# the .ino is the firmware's main file: compile it as C++ like the Arduino builder does
# like the Arduino build: drop unreferenced code (the IMU library declares functions it never defines)
g++ -std=gnu++17 -O2 -fPIC -shared -pthread -w -fvisibility=hidden -ffunction-sections -fdata-sections -D__OPENCR__ $INC \
  -x c++ $V/turtlebot3_ros2/examples/turtlebot3_manipulation/turtlebot3_manipulation.ino -x none $SRC \
  -Wl,--gc-sections -Wl,--no-undefined -o $OUT -lutil
echo "built $(realpath $OUT)"
