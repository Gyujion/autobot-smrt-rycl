#!/usr/bin/env bash
# Teleop launcher. Bringup (and Isaac for the virtual bot) must already be running.
# Usage: teleop/teleop.sh [wheel|arm|all] [virtual] [teleop.py args]
#   wheel (default)  gamepad -> game_controller_node -> gta_joy.py -> /cmd_vel
#   arm              real SO-101 leader -> leader_real.py (port LEADER_PORT) -> teleop.py -> arm/gripper controllers
#   all              both
#   (default)        real robot: gta_joy.py on the wall clock
#   virtual          virtual bot (Isaac): gta_joy.py on use_sim_time. The leader stays the real one.
# e.g. teleop/teleop.sh all   (record beside it: teleop/record.sh)
# Ctrl+C stops every node this script started.
cd "$(dirname "$0")/.."
source /opt/ros/lyrical/setup.bash && source ros_ws/install/setup.bash
mode=wheel real=true args=()
for a in "$@"; do
    case $a in
        wheel|arm|all) mode=$a ;;
        virtual) real=false ;;
        *) args+=("$a") ;;
    esac
done
s=teleop/scripts
trap 'kill $(jobs -p) 2>/dev/null' EXIT
if [ "$mode" != arm ]; then
    ros2 run joy game_controller_node &
    python3 $s/gta_joy.py --ros-args -p use_sim_time:=$([ $real = true ] && echo false || echo true) &
fi
if [ "$mode" != wheel ]; then
    teleop/.venv/bin/python $s/leader_real.py --port "${LEADER_PORT:-/dev/ws-servo-board-leader}" &
    python3 $s/teleop.py "${args[@]}" &
fi
wait
