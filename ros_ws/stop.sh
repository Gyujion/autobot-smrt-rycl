#!/usr/bin/env bash
# Stop the ROS stack on this machine and clean Fast DDS shared memory: ros_ws/stop.sh
#
# Stops this user's ROS processes (ros2 launch/run, the nodes under /opt/ros and any ros_ws/install, rviz) that run on
# ROS domain $STOP_DOMAIN (default: this shell's ROS_DOMAIN_ID, the one start.sh ran with), so a stack on another
# domain (e.g. an Isaac sim) is left alone.
# Launches get SIGINT first so they shut their nodes down; whatever is left gets SIGTERM, then SIGKILL. Then the CLI
# daemon is stopped and `fastdds shm clean` removes the shared memory files no live process uses any more (a killed
# node leaves them in /dev/shm, and stale ones can keep new nodes on this machine from talking over SHM).
STOP_DOMAIN="${STOP_DOMAIN:-${ROS_DOMAIN_ID:-0}}"
ROS_CMD='/opt/ros/|/ros_ws/install/|/vendor_ws/install/|ros2cli|/bin/ros2 |rviz2'  # vendor_ws: the Pi's LiDAR driver

ros_pids() {  # this user's ROS processes on $STOP_DOMAIN, optionally only those matching $1 too
  for p in $(pgrep -u "$(id -u)" -f "$ROS_CMD"); do
    [ "$p" = "$$" ] && continue
    tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$STOP_DOMAIN" || continue
    [ -z "$1" ] || tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null | grep -qE "$1" && echo "$p"
  done
}

wait_gone() {  # wait up to $1 s for the ROS processes to exit
  for _ in $(seq $(( $1 * 5 ))); do
    [ -z "$(ros_pids)" ] && return 0
    sleep 0.2
  done
  return 1
}

count() { echo $#; }
names() { [ -n "$1" ] && ps -o comm= -p "$(echo $1 | tr ' ' ,)" | sort | uniq -c | awk '{printf "%s%s x%s", (NR > 1 ? ", " : ""), $2, $1}'; }

found=$(ros_pids)
n_found=$(count $found)
if [ "$n_found" = 0 ]; then
  echo "autobot: nothing running on domain $STOP_DOMAIN"
else
  echo "autobot: $n_found ROS processes on domain $STOP_DOMAIN: $(names "$found")"
  launches=$(ros_pids 'ros2 launch')
  [ -n "$launches" ] && kill -INT $launches 2>/dev/null
  n_term=0 n_kill=0
  if ! wait_gone 10; then
    left=$(ros_pids)
    n_term=$(count $left)
    [ -n "$left" ] && echo "SIGTERM: $(names "$left")" && kill -TERM $left 2>/dev/null
    if ! wait_gone 3; then
      left=$(ros_pids)
      n_kill=$(count $left)
      [ -n "$left" ] && echo "SIGKILL: $(names "$left")" && kill -KILL $left 2>/dev/null
    fi
  fi
fi

source /opt/ros/lyrical/setup.bash
ROS_DOMAIN_ID=$STOP_DOMAIN ros2 daemon stop > /dev/null 2>&1
fastdds shm clean > /dev/null 2>&1

left=$(ros_pids)
if [ -n "$left" ]; then
  echo "still running on domain $STOP_DOMAIN: $(ps -o pid=,comm= -p $(echo $left | tr ' ' ,) | tr '\n' ' ')"
  exit 1
fi
[ "$n_found" = 0 ] || echo "autobot: stopped $n_found ($(( n_found - n_term )) by SIGINT, $(( n_term - n_kill )) by SIGTERM, $n_kill by SIGKILL)"
echo "autobot: domain $STOP_DOMAIN clean, Fast DDS shared memory cleaned"
