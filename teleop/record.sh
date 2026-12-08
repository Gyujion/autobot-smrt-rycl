#!/usr/bin/env bash
# Bag recorder for teleop runs: the teleop nodes only publish, this records. Run it beside teleop.sh.
# Usage: teleop/record.sh [twin] [parallel] [-- extra ros2 bag record args]
#   (always)   observation: /joint_states /odom /imu /scan /tf /tf_static, real D435 color (JPEG) + camera_info
#              action: arm/gripper commands, /cmd_vel, and the leader's own angles
#   twin       shadow sim sensors (sim/run_virtual.py --shadow): /twin/camera/wrist/color (raw rgb8), /twin/scan
#   parallel   twin/parallel.py output: /twin/joint_states, /twin/error (TF odom -> twin/base_footprint is in /tf)
# e.g. teleop/record.sh twin
# Run in the robot's domain shell. Bags stay on this machine, outside the repo: each run writes
# $BAG_DIR/teleop[_<sets>]_<time>/ (default ~/.ros/autobot_bags), mcap, zstd, split every 5 min so a crash loses at
# most the open file. Ctrl-C closes the bag.
# Color JPEG only from the robot (compressed_image_transport): raw images over its Wi-Fi starve /joint_states.
# Twin image stamps are the sim timeline's: align them to the real topics by bag receive time.
source /opt/ros/lyrical/setup.bash
topics=(/joint_states /odom /imu /scan /tf /tf_static /camera/wrist/color/image_raw/compressed /camera/wrist/color/camera_info
        /leader/joint_states /arm_controller/joint_trajectory /gripper_controller/joint_trajectory /cmd_vel)
name=teleop extra=()
while [ $# -gt 0 ]; do
    case $1 in
        twin) topics+=(/twin/camera/wrist/color/image_raw /twin/camera/wrist/color/camera_info /twin/scan) ;;
        parallel) topics+=(/twin/joint_states /twin/error) ;;
        --) shift; extra=("$@"); break ;;
        *) echo "unknown set: $1 (twin | parallel)" >&2; exit 1 ;;
    esac
    name+=_$1
    shift
done
dir=${BAG_DIR:-$HOME/.ros/autobot_bags}
out=$dir/${name}_$(date +%Y%m%d_%H%M%S)
mkdir -p "$dir"
echo "recording ${#topics[@]} topics to $out (domain ${ROS_DOMAIN_ID:-0})"
exec ros2 bag record -s mcap -o "$out" --storage-preset-profile zstd_fast -d 300 "${extra[@]}" --topics "${topics[@]}"
