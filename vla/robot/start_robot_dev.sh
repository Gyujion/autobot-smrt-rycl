#!/bin/bash
# develop 스택(waffle_bringup) 실행. 시작하면 팔이 SRDF stow로 이동(launch 기본 stow:=true)
# Ctrl+C: stow로 주차 → 종료. 주차 중 Ctrl+C 한 번 더 = 즉시 종료
source ~/env_dev.bash
setsid ros2 launch waffle_bringup robot.launch.py mode:=hardware opencr_port:=/dev/ttyACM0 lidar_port:=/dev/tb3_lidar &
PID=$!
STOPPING=0
on_stop() {
  if [ "$STOPPING" = 1 ]; then
    echo "[robot-dev] 강제 종료"; kill -INT -- -"$PID" 2>/dev/null; return
  fi
  STOPPING=1
  echo "[robot-dev] 팔 주차(stow) 후 종료합니다 (즉시 끄려면 Ctrl+C 한 번 더)"
  python3 ~/park.py --file ~/park_pose_dev.yaml --sec 5 || echo "[robot-dev] 주차 실패 — 그대로 종료"
  kill -INT -- -"$PID" 2>/dev/null
  wait "$PID"
}
trap on_stop INT TERM
wait "$PID"
