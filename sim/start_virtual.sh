#!/usr/bin/env bash
# Virtual robot in one command: Isaac (sim/run_virtual.py) + the ROS stack (ros_ws/start.sh mode:=virtual).
#   export ROS_DOMAIN_ID=93          # 8 (the real robot's domain, same controller names) only when no real robot is up
#   sim/start_virtual.sh [run_virtual.py args, e.g. sim/pick_paper.usda --headless --carton x y z qw qx qy qz]
# Starts Isaac in the background (log: /tmp/run_virtual.log), waits for the virtual OpenCR's SIM READY, then runs the
# bringup in the foreground. Ctrl+C once stops both. One virtual robot per PC (PTY /tmp/vopencr).
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG=/tmp/run_virtual.log
: "${ISAAC_SIM_PYTHON:?set ISAAC_SIM_PYTHON to the Isaac Sim python}"
if [ -z "${ROS_DOMAIN_ID:-}" ]; then
    echo "set ROS_DOMAIN_ID (8 only when no real robot is up)"; exit 1
fi
[ "$ROS_DOMAIN_ID" = 8 ] && echo "warning: domain 8 is the real robot's; make sure it is off"
if pgrep -f "sim/run_virtual.py" > /dev/null; then
    echo "a virtual robot already runs (run_virtual.py): stop it first"; exit 1
fi
rm -f /tmp/vopencr
set +u; source /opt/ros/lyrical/setup.bash; set -u   # rclpy for the sensor extension; setup.bash reads unset variables

cd "$REPO"
"$ISAAC_SIM_PYTHON" sim/run_virtual.py "$@" > "$LOG" 2>&1 &
ISAAC=$!
stop() {
    [ -n "${BRINGUP:-}" ] && kill -INT "$BRINGUP" 2> /dev/null && wait "$BRINGUP" 2> /dev/null
    kill -INT "$ISAAC" 2> /dev/null && wait "$ISAAC" 2> /dev/null
}
trap 'stop; exit 0' INT TERM

echo "isaac: pid $ISAAC, log $LOG, waiting for SIM READY ..."
until grep -q "SIM READY" "$LOG" 2> /dev/null; do
    if ! kill -0 "$ISAAC" 2> /dev/null; then echo "isaac exited, see $LOG"; exit 1; fi
    sleep 1
done
echo "isaac: SIM READY, starting the bringup (domain $ROS_DOMAIN_ID)"
"$REPO/ros_ws/start.sh" mode:=virtual &
BRINGUP=$!
wait "$BRINGUP"
stop
