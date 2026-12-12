#!/usr/bin/env bash
# One command for a whole mission run: opens one gnome-terminal window with a tab per process, logs every tab to a run
# folder and records a bag. Type "clean all" in the chat tab to start (after starting the screen recording).
#
#   ./mission_run.sh real            PC side of the real robot (Pi first: ros_ws/start.sh odom_tf:=false)
#   ./mission_run.sh sim [SEED]      Isaac Sim with the can, PET and carton at random spots (sim/random_objects.py)
#
# real: Nav2 (EKF) + mission (VLM + VLA) + dashboard + bag + chat, domain from your shell (9).
# sim:  Isaac (GUI) -> bringup -> Nav2 -> mission (fake inspect/pick, auto confirm) + dashboard + bag + chat, domain 30
#       on this PC only. Each tab waits for the one before it (SIM READY, BRINGUP READY, Nav2 active).
# Logs: ~/autobot_data/{real,sim}_runs/<time>/*.log, bag: ~/autobot_data/bags/<time>_{real_nav,sim_mission_seedN}.
# Stop: Ctrl+C in the mission tab first (cancels Nav2, stops the wheels), then the bag tab, then close the window.
set -eu
MODE=${1:-}
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAGALL=~/waffle_mpx/handoff_tools/bagall.sh
STAMP=$(date +%Y%m%d_%H%M%S)
[ -x "$BAGALL" ] || { echo "no $BAGALL (bag recorder)"; exit 1; }

case "$MODE" in
real)
    RUN=~/autobot_data/real_runs/$STAMP
    ENV="cd $REPO && source ros_ws/install/setup.bash && export FASTDDS_DEFAULT_PROFILES_FILE=$REPO/ros_ws/fastdds.xml"
    MAP=$REPO/ros_ws/src/navigation/maps/map_6_arena.yaml
    VLA="vla_python:=$REPO/vla/.venv/bin/python vla_policy:=$HOME/autobot_data/train/autobot_v1/checkpoints/last/pretrained_model"
    TABS=(
        "Nav2|ros2 launch waffle_navigation nav2.launch.py map:=$MAP rviz:=true ekf:=true|nav2"
        "mission|until grep -q 'Managed nodes are active' $RUN/nav2.log 2>/dev/null; do sleep 1; done; ros2 launch waffle_mission mission.launch.py fake:=none $VLA|mission"
        "dashboard|ros2 run waffle_mission dashboard.py|"
        "bag|BAG_DIR=~/autobot_data/bags $BAGALL real_nav|"
        "chat|until grep -q 'waiting for an order' $RUN/mission.log 2>/dev/null; do sleep 1; done; echo 'type: clean all'; ros2 run waffle_mission chat.py|"
    )
    echo "Pi first (ssh): cd ~/git/autobot-smrt-rycl && ros_ws/start.sh odom_tf:=false   (green BRINGUP READY)"
    ;;
sim)
    SEED=${2:-1}
    : "${ISAAC_SIM_PYTHON:?set ISAAC_SIM_PYTHON to the Isaac Sim python}"
    if pgrep -f "bin/python sim/run_virtual.py" > /dev/null; then echo "an Isaac run is already up: stop it first"; exit 1; fi
    RUN=~/autobot_data/sim_runs/${STAMP}_seed$SEED
    mkdir -p "$RUN"
    python3 "$REPO/sim/random_objects.py" --seed "$SEED" > "$RUN/objects.txt"
    cp "$REPO/sim/random_objects.usda" "$RUN/"
    OBJECTS=$(cat "$RUN/objects.txt")
    ENV="cd $REPO && source /opt/ros/lyrical/setup.bash && source ros_ws/install/setup.bash && export ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset ROS_STATIC_PEERS"
    MAP=$REPO/ros_ws/src/navigation/maps/arena.yaml
    NOCAM="--exclude-topics /camera/wrist/color/camera_info /camera/wrist/aligned_depth_to_color/camera_info /camera/wrist/depth/camera_info"
    TABS=(
        # by name: a .usda path is also handed to Kit, which then does not load the scene
        "Isaac|rm -f /tmp/vopencr && $ISAAC_SIM_PYTHON sim/run_virtual.py random_objects|isaac"
        "bringup|until grep -q 'SIM READY' $RUN/isaac.log 2>/dev/null; do sleep 1; done; ros_ws/start.sh mode:=virtual|bringup"
        "Nav2|until grep -q 'BRINGUP READY' $RUN/bringup.log 2>/dev/null; do sleep 1; done; ros2 launch waffle_navigation nav2.launch.py map:=$MAP use_sim_time:=true rviz:=true|nav2"
        "mission|until grep -q 'Managed nodes are active' $RUN/nav2.log 2>/dev/null; do sleep 1; done; ros2 launch waffle_mission mission.launch.py fake:=ai use_sim_time:=true objects:=3 auto_confirm:=true fake_objects:='$OBJECTS'|mission"
        "dashboard|until grep -q 'waiting for an order' $RUN/mission.log 2>/dev/null; do sleep 1; done; ros2 run waffle_mission dashboard.py --ros-args -p use_sim_time:=true|"
        "bag|until grep -q 'waiting for an order' $RUN/mission.log 2>/dev/null; do sleep 1; done; BAG_DIR=~/autobot_data/bags $BAGALL sim_mission_seed$SEED --use-sim-time $NOCAM|"
        "chat|until grep -q 'waiting for an order' $RUN/mission.log 2>/dev/null; do sleep 1; done; echo 'type: clean all'; ros2 run waffle_mission chat.py|"
    )
    echo "objects (seed $SEED): $OBJECTS"
    ;;
*)
    sed -n '2,13p' "$0"; exit 1 ;;
esac

# one script per tab (gnome-terminal takes a single "--" command per window, so each tab runs its own file)
mkdir -p "$RUN/tabs"
ARGS=()
n=0
for t in "${TABS[@]}"; do
    IFS='|' read -r title cmd log <<< "$t"
    [ -n "$log" ] && cmd="$cmd 2>&1 | tee $RUN/$log.log"
    n=$((n + 1))
    f="$RUN/tabs/$n-$title.sh"
    printf '#!/usr/bin/env bash\n%s && %s\nexec bash\n' "$ENV" "$cmd" > "$f"
    ARGS+=($([ $n = 1 ] && echo --window || echo --tab) --title="$title" --command="bash $f")
done
gnome-terminal "${ARGS[@]}" 2> /dev/null  # --command is deprecated but still the per-tab command
echo "logs: $RUN"
