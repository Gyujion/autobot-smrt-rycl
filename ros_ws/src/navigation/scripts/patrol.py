#!/usr/bin/env python3
"""Drive a list of waypoints with Nav2, lap after lap, and log each leg.

    python3 patrol.py config/waypoints.yaml [--laps 3] [--timeout 60] [--log runs/patrol.csv] [--use-sim-time]

Goes to autobot-smrt-rycl: ros_ws/src/navigation/scripts/patrol.py. Needs nav2.launch.py running. Each waypoint is
its own NavigateToPose goal (not followWaypoints), so every leg gets its own result, time and recovery count; a leg
that runs past --timeout is cancelled and counted as failed, and the patrol goes on to the next waypoint.
The CSV (one row per leg) is what the navigation numbers are computed from: success rate, time per leg, and
recoveries (Nav2's replan/clear/spin/backup count, the "obstacle -> replan -> detour" of the brief).
"""
import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter


def pose(nav, frame, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = frame
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def drive(nav, goal, timeout):
    """One NavigateToPose leg: (result name, seconds, recoveries)."""
    start = time.monotonic()
    nav.goToPose(goal)
    recoveries = 0
    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        if feedback:
            recoveries = feedback.number_of_recoveries
        if time.monotonic() - start > timeout:
            nav.cancelTask()
            while not nav.isTaskComplete():
                pass
            return 'TIMEOUT', time.monotonic() - start, recoveries
    result = nav.getResult()
    name = result.name if isinstance(result, TaskResult) else str(result)
    return name, time.monotonic() - start, recoveries


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('waypoints', help='waypoints yaml (frame, optional initial_pose, waypoints)')
    ap.add_argument('--laps', type=int, default=1)
    ap.add_argument('--timeout', type=float, default=60.0, help='seconds per leg before it is cancelled')
    ap.add_argument('--log', default='', help='CSV path (default: patrol_<run id>.csv next to the yaml)')
    ap.add_argument('--use-sim-time', action='store_true', help='Isaac: follow /clock')
    args = ap.parse_args()

    spec = yaml.safe_load(Path(args.waypoints).read_text())
    frame = spec.get('frame', 'map')
    run_id = datetime.now().strftime('%Y%m%d-%H%M%S')
    log = Path(args.log or Path(args.waypoints).with_name(f'patrol_{run_id}.csv'))

    rclpy.init()
    nav = BasicNavigator()
    if args.use_sim_time:
        nav.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    if 'initial_pose' in spec:
        p = spec['initial_pose']
        nav.setInitialPose(pose(nav, frame, p['x'], p['y'], p['yaw']))
    nav.waitUntilNav2Active()  # also waits for AMCL's first pose (rviz 2D Pose Estimate if no initial_pose)

    rows, clean_laps, streak = [], 0, 0
    for lap in range(1, args.laps + 1):
        lap_ok = True
        for wp in spec['waypoints']:
            result, sec, rec = drive(nav, pose(nav, frame, wp['x'], wp['y'], wp['yaw']), args.timeout)
            lap_ok &= result == 'SUCCEEDED'
            rows.append({'run_id': run_id, 'lap': lap, 'waypoint': wp['name'], 'result': result,
                         'seconds': round(sec, 2), 'recoveries': rec})
            nav.info(f"lap {lap} {wp['name']}: {result} {sec:.1f} s, recoveries {rec}")
        streak = streak + 1 if lap_ok else 0
        clean_laps = max(clean_laps, streak)

    log.parent.mkdir(parents=True, exist_ok=True)
    with log.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    ok = sum(r['result'] == 'SUCCEEDED' for r in rows)
    nav.info(f'{ok}/{len(rows)} legs succeeded, longest clean lap streak {clean_laps}/{args.laps}, '
             f'recoveries {sum(r["recoveries"] for r in rows)}. Log: {log}')

    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
