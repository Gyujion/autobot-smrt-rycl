#!/usr/bin/env bash
# Bag recorder for Nav2 debug runs on the real robot. Run it on the PC beside nav2.launch.py (and patrol.py).
# Usage: ros_ws/src/navigation/scripts/record_nav.sh [costmap] [camera] [robot] [-- extra ros2 bag record args]
#   (always)   sensors: /scan /odom /tf /tf_static
#              localization: /map /initialpose /amcl_pose /particle_cloud
#              planning: /goal_pose (rviz Nav2 Goal tool), /plan, /transformed_global_plan (the part the controller
#              follows), MPPI optimal trajectory and RPP lookahead (matched by --regex: they sit under the controller
#              node's name), the NavigateToPose action (--actions: goal, feedback, status, result), /behavior_tree_log
#              velocity chain: /cmd_vel_nav -> /cmd_vel_smoothed -> /cmd_vel, /collision_monitor_state, /speed_limit
#              logs: /rosout (planner/controller warnings and failures with their stamps)
#   costmap    local and global costmaps + footprint (big: a full grid each update)
#   camera     D435 color (JPEG) + camera_info
#   robot      /imu (100 Hz) and /joint_states: off by default, each subscribed robot topic is one more copy over the
#              Pi's Wi-Fi (Fast DDS sends per subscribing process)
# e.g. ros_ws/src/navigation/scripts/record_nav.sh costmap
# Run in the robot's domain shell (source ~/autobot_env). Each run writes $BAG_DIR/nav[_<sets>]_<time>/ (default ~),
# mcap, zstd, split every 5 min so a crash loses at most the open file. Ctrl-C closes the bag.
source /opt/ros/lyrical/setup.bash
topics=(/scan /odom /tf /tf_static
        /map /initialpose /amcl_pose /particle_cloud
        /goal_pose /plan /transformed_global_plan /behavior_tree_log
        /cmd_vel_nav /cmd_vel_smoothed /cmd_vel /collision_monitor_state /speed_limit
        /rosout)
name=nav extra=()
while [ $# -gt 0 ]; do
    case $1 in
        costmap) topics+=(/local_costmap/costmap /global_costmap/costmap /local_costmap/published_footprint) ;;
        camera) topics+=(/camera/color/image_raw/compressed /camera/color/camera_info) ;;
        robot) topics+=(/imu /joint_states) ;;
        --) shift; extra=("$@"); break ;;
        *) echo "unknown set: $1 (costmap | camera | robot)" >&2; exit 1 ;;
    esac
    name+=_$1
    shift
done
dir=${BAG_DIR:-$HOME}
out=$dir/${name}_$(date +%Y%m%d_%H%M%S)
echo "recording ${#topics[@]} topics to $out (domain ${ROS_DOMAIN_ID:-0})"
exec ros2 bag record -s mcap -o "$out" --storage-preset-profile zstd_fast -d 300 \
    "${extra[@]}" --topics "${topics[@]}" --regex '.*(optimal_trajectory|lookahead).*' --actions /navigate_to_pose
