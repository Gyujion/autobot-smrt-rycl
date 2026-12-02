#!/bin/bash
# Parallel-mode test with the real robot on a box (wheels off the floor). Runs the sim side on this PC: Isaac
# (sim/on_the_box.usda, headless, Pi link delay) and robot.launch.py mode:=virtual on domain 30, localhost only; then
# twin/parallel.py in the foreground. Ctrl-C ends parallel.py (summary printed, CSV in twin/logs/) and stops the sim.
# Fan-out by default (parallel.py --fanout): the sim gets the original commands, topics relayed as they are (cmd_vel,
# the leader-arm teleop's joint_trajectory), action goals sent by their commander. The real bringup must be up on the
# Pi first. In a second terminal (source ~/autobot_env), drive both robots:
#   python3 measure/scripts/run.py wheel_full --twin   # about 2.5 min
#   python3 measure/scripts/run.py arm --twin          # about 5 min, arm clear of anything
#   or the leader-arm teleop (rmx52-IL teleop.py) as usual
# --relay instead, for action goals from a commander without fan-out (MoveIt): parallel.py relays the real arm's
# reference, 40-80 ms late.
# Optional third terminal for Foxglove / RViz: source ~/autobot_env && ros2 launch twin/view.launch.py
# usage: twin/parallel_on_box.sh [--relay] [extra parallel.py args, e.g. --no-arm]
# SCENE=scene twin/parallel_on_box.sh: sim on the floor scene (sim/scene.usda) instead of on the box, for floor runs
ROOT=$(cd "$(dirname "$0")/.." && pwd)
mode=--fanout
SIM_DOMAIN=${SIM_DOMAIN:-30}  # sim side, localhost only; change if it clashes with the real robot domain
SCENE=${SCENE:-on_the_box}    # a scene name in sim/ (run_virtual.py)
[ "$1" = --relay ] && { mode=; shift; }
LOG=$ROOT/twin/logs
mkdir -p "$LOG"
stamp=$(date +%Y-%m-%d_%H%M%S)

sim_env() {
  source /opt/ros/lyrical/setup.bash
  source "$ROOT/ros_ws/install/setup.bash"
  unset ROS_STATIC_PEERS
  export ROS_DOMAIN_ID=$SIM_DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
}

pids=()
stop() {
  for p in "${pids[@]}"; do kill -INT -- -"$p" 2>/dev/null; done
  sleep 5
  for p in "${pids[@]}"; do kill -9 -- -"$p" 2>/dev/null; done
}
trap stop EXIT

# Each sim process in its own process group (setsid), so stop() ends it with all its children
(sim_env; exec setsid "${ISAAC_SIM_PYTHON:-$HOME/IsaacSim_venv/bin/python}" "$ROOT/sim/run_virtual.py" "$SCENE" --headless --command-delay 0.025) \
  > "$LOG/${stamp}_isaac.log" 2>&1 &
pids+=($!)
echo "Isaac starting (log: twin/logs/${stamp}_isaac.log)"
for _ in $(seq 120); do grep -q "SIM READY" "$LOG/${stamp}_isaac.log" || ! kill -0 "${pids[0]}" 2>/dev/null && break; sleep 2; done
grep -q "SIM READY" "$LOG/${stamp}_isaac.log" || { echo "Isaac not ready, see the log"; exit 1; }

(sim_env; exec setsid ros2 launch waffle_bringup robot.launch.py mode:=virtual) > "$LOG/${stamp}_bringup.log" 2>&1 &
pids+=($!)
echo "sim bringup starting (log: twin/logs/${stamp}_bringup.log)"
for _ in $(seq 90); do grep -q "BRINGUP READY" "$LOG/${stamp}_bringup.log" || ! kill -0 "${pids[1]}" 2>/dev/null && break; sleep 2; done
grep -q "BRINGUP READY" "$LOG/${stamp}_bringup.log" || { grep "\[bringup\]" "$LOG/${stamp}_bringup.log"; echo "sim bringup not ready, see the log"; exit 1; }
sleep 5  # the robot settles

source ~/autobot_env
python3 "$ROOT/twin/parallel.py" --sim-domain $SIM_DOMAIN --log "$LOG" $mode "$@"
