#!/usr/bin/env bash
# Robot bringup with the team's Fast DDS profile: ros_ws/start.sh [robot.launch.py args, e.g. mode:=mock]
#
# Sources ROS 2 Lyrical + this ros_ws, points Fast DDS at ros_ws/fastdds.xml (peer range 64: a peer's 5th and later
# processes are found too), then runs waffle_bringup robot.launch.py (mode:=hardware by default). The ROS domain and
# any static peer stay as your shell sets them. ros_ws/stop.sh stops it.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$WS/install/setup.bash"  # chains /opt/ros/lyrical itself: sourcing that first too only doubles the time
export FASTDDS_DEFAULT_PROFILES_FILE="$WS/fastdds.xml"

# The CLI daemon keeps the settings it started with: restart it so ros2 topic/node list use this profile. In the
# background: the launch does not need the daemon, and the two CLI calls take seconds on the Pi.
{ ros2 daemon stop; ros2 daemon start; } > /dev/null 2>&1 &

echo "autobot: domain ${ROS_DOMAIN_ID:-0} · Fast DDS profile $FASTDDS_DEFAULT_PROFILES_FILE"
# A second bringup on the same domain doubles every node name (two controller_managers, two /odom): say so up front
others=$(for p in $(pgrep -u "$(id -u)" -f 'ros2 launch waffle_bringup robot.launch.py'); do
  tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -qx "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" && echo "$p"
done)
if [ -n "$others" ]; then
  echo "autobot: WARNING $(echo $others | wc -w) bringup already running on domain ${ROS_DOMAIN_ID:-0} (pid $(echo $others)): ros_ws/stop.sh first"
else
  echo "autobot: no other bringup on domain ${ROS_DOMAIN_ID:-0}"
fi
exec ros2 launch waffle_bringup robot.launch.py "$@"
