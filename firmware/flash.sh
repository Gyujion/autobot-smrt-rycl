#!/bin/bash
# Build the real OpenCR firmware from the same vendored sources and waffle.patch the virtual board compiles, minus
# the boot melody (sensors.makeMelody(1) at the end of setup()) and the power-off beeps, and upload it with arduino-cli.
#   firmware/flash.sh [/dev/ttyACM0]      (close the Arduino IDE serial monitor first)
# Needs arduino-cli with the OpenCR 1.5.3 board package (OpenCR:OpenCR:OpenCR).
# The IMU library is built from the vendored, patched copy (it takes priority over the board package's IMU).
set -euo pipefail
# Accelerometer offset of this robot's OpenCR in ADC counts (+-2 g: 16384 per g, 1 count = 0.000599 m/s^2), removed in
# the firmware. Measured 2026-11-29: the mean of two readings 180 deg apart on a level table (cancels the table tilt,
# 0.05 deg) = (0.157, -0.086) m/s^2, z 0.633 over 9.80665. Another board: measure again, or IMU_ACC_BIAS="x y z".
read -r BIAS_X BIAS_Y BIAS_Z <<< "${IMU_ACC_BIAS:-262 -144 1058}"
PORT=${1:-/dev/ttyACM0}
HERE=$(cd "$(dirname "$0")" && pwd)
VENDOR=$HERE/vendor
(cd "$VENDOR" && sha256sum --quiet -c ../VENDOR.sha256)
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
cp -r "$VENDOR/turtlebot3_ros2" "$VENDOR/IMU" "$T/"
# 10 ms update, merged servo reads, accelerometer offset hook (the same patch as the virtual board)
patch -s -p1 -d "$T" < "$VENDOR/../waffle.patch"
F=$T/turtlebot3_ros2/src/turtlebot3/turtlebot3.cpp  # upstream file has CRLF line endings
grep -q '^  sensors.makeMelody(1);' "$F"
sed -i 's|^  sensors.makeMelody(1);|  // sensors.makeMelody(1);  (waffle-rmx52: boot melody removed)|' "$F"
! grep -q '^  sensors.makeMelody(1)' "$F"
# Low-battery alarm: keep it for a real low battery (5-11 V), drop the beeps when the 12 V switch is turned
# off with USB still connected (the averaged voltage is then near 0 V when the state machine reaches WARNING).
D=$T/turtlebot3_ros2/src/turtlebot3/turtlebot3_diagnosis.cpp
grep -q '^        if(alram_state)$' "$D"
sed -i 's|^        if(alram_state)$|        if(alram_state \&\& battery_voltage_raw >= 5.0)  // waffle-rmx52: no beep at power off|' "$D"
mkdir "$T/turtlebot3_manipulation"
cp "$VENDOR/turtlebot3_ros2/examples/turtlebot3_manipulation/turtlebot3_manipulation.ino" "$T/turtlebot3_manipulation/"
arduino-cli compile --fqbn OpenCR:OpenCR:OpenCR --library "$T/turtlebot3_ros2" --library "$T/IMU" \
  --build-property "compiler.cpp.extra_flags=-DTB_IMU_ACC_BIAS_X=$BIAS_X -DTB_IMU_ACC_BIAS_Y=$BIAS_Y -DTB_IMU_ACC_BIAS_Z=$BIAS_Z" \
  "$T/turtlebot3_manipulation"
arduino-cli upload --fqbn OpenCR:OpenCR:OpenCR -p "$PORT" "$T/turtlebot3_manipulation"
