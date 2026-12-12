#!/usr/bin/env python3
"""vla_pick_demo.py : 미션 없이 PICK 만 한 번(12-11, 벽 구석 PET 시험). mission_fsm.py 의 PICK 과 같은 순서 · 상수.

  팔 ready + 그리퍼 열기 -> /manipulation/pick(vla_node, 접근) -> 그리퍼 닫기 -> 판정(HELD_A) -> carry -> LIFT_SETTLE_S
  -> 판정(HELD_LIFT_A) -> 결과. 끝나면 (엔터 뒤) 그리퍼를 열어 물체를 내려놓고 ready.
물체는 로봇 앞(base_footprint x 약 0.18 m, 정면)에 사람이 둔다(미션 APPROACH 가 멈추는 자리).
자세: --pose lying | standing (미션은 localizer 높이로 정함, vla_node 는 z 0.10 m 경계).

  ros2 run recycling_manipulation vla_node.py --python <VLA venv python> --policy <pretrained_model> [--dump DIR]
  python3 vla_pick_demo.py --category pet --pose lying [--cond "I2 corner cap toward robot"] [--repeat 3]
기록: ~/autobot_data/vla_runs/demo.jsonl
"""
import argparse
import datetime
import json
import os
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ros_ws/src/mission/scripts'))
import mission_fsm as F  # noqa: E402  상수 · SRDF 자세 · 메시지 형식을 미션과 같게
from control_msgs.action import FollowJointTrajectory  # noqa: E402
from recycling_interfaces.action import Pick  # noqa: E402

ARM = ['joint1', 'joint2', 'joint3', 'joint4']


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--category', required=True, choices=['can', 'pet', 'carton'])
    ap.add_argument('--pose', required=True, choices=['lying', 'standing'])
    ap.add_argument('--cond', default='', help='배치 메모(기록용)')
    ap.add_argument('--repeat', type=int, default=1, help='회차 수(회차마다 물체를 다시 놓고 엔터)')
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/vla_runs'))
    a = ap.parse_args()
    rclpy.init()
    node = Node('vla_pick_demo')
    st, lock = {}, threading.Lock()

    def on_js(m):
        with lock:
            for n, p, e in zip(m.name, m.position, m.effort or [None] * len(m.name)):
                st[n] = (p, e)
    node.create_subscription(JointState, '/joint_states', on_js, 10)
    arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    grip = ActionClient(node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    pick = ActionClient(node, Pick, '/manipulation/pick')
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    def wait(fut, timeout):
        end = time.time() + timeout
        while not fut.done():
            if time.time() > end:
                raise RuntimeError('응답 없음')
            time.sleep(0.01)
        return fut.result()

    def move(client, names, pos, sec):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(names)
        g.trajectory.points = [F.JointTrajectoryPoint(positions=[float(v) for v in pos],
                                                      time_from_start=F.Duration(seconds=sec).to_msg())]
        h = wait(client.send_goal_async(g), 5.0)
        if not h.accepted:
            raise RuntimeError('컨트롤러가 goal 거부')
        return wait(h.get_result_async(), sec + 10.0).result.error_code

    def arm_to(name):
        p = F.srdf_pose(name)
        move(arm, ARM, [p[j] for j in ARM], F.ARM_TIME)

    def gripper(pos, sec=1.5):
        move(grip, ['gripper_left_joint'], [pos], sec)

    def grip_state():
        with lock:
            return st.get('gripper_left_joint', (None, None))

    for c in (arm, grip, pick):
        if not c.wait_for_server(timeout_sec=10.0):
            raise SystemExit(f'액션 서버 없음: {c._action_name} (bringup · vla_node 를 띄웠나?)')
    z = 0.05 if a.pose == 'lying' else 0.15  # mission_fsm pick(): lying 0.05 · standing 0.15
    os.makedirs(a.out, exist_ok=True)
    for k in range(a.repeat):
        input(f'[{k + 1}/{a.repeat}] {a.pose} {a.category} 를 로봇 앞 약 0.18 m 정면에 두고 엔터 (Ctrl+C 중단) ')
        run = dict(trial=f'd_{datetime.datetime.now():%m%d_%H%M%S}', category=a.category, pose=a.pose, cond=a.cond,
                   start=datetime.datetime.now().isoformat(timespec='seconds'))
        t0 = time.time()
        try:
            arm_to('ready')
            gripper(F.GRIPPER_OPEN)
            g = Pick.Goal(category=a.category)
            g.target.header.frame_id = 'base_footprint'
            g.target.pose.position.x, g.target.pose.position.z = F.PICK_X, z
            h = wait(pick.send_goal_async(g), 10.0)
            if not h.accepted:
                raise RuntimeError('Pick goal 거부(vla_node 사용 중?)')
            res = wait(h.get_result_async(), 120.0).result
            run.update(vla_success=res.success, vla_message=res.message)
            print(f'[VLA] {res.success} {res.message}')
            gripper(F.GRIPPER_CLOSED)
            time.sleep(0.5)
            p1, c1 = grip_state()
            run.update(close_pos=p1, close_a=c1, held_close=c1 is not None and c1 >= F.HELD_A)
            print(f'[닫기] 위치 {p1} 전류 {c1} A -> 잡음 {run["held_close"]} (기준 {F.HELD_A} A)')
            arm_to('carry')
            time.sleep(F.LIFT_SETTLE_S)
            p2, c2 = grip_state()
            run.update(lift_pos=p2, lift_a=c2, held_lift=c2 is not None and c2 >= F.HELD_LIFT_A)
            run['result'] = 'held' if run['held_close'] and run['held_lift'] else 'empty' if not run['held_close'] else 'slipped'
            print(f'[들기] 위치 {p2} 전류 {c2} A -> {run["result"]} (기준 {F.HELD_LIFT_A} A)')
        except (RuntimeError, KeyboardInterrupt) as e:
            run['result'] = f'aborted: {e or "Ctrl+C"}'
            print(run['result'])
        run['seconds'] = round(time.time() - t0, 1)
        with open(os.path.join(a.out, 'demo.jsonl'), 'a') as f:
            f.write(json.dumps(run, ensure_ascii=False) + '\n')
        try:
            input('엔터: 그리퍼를 열어 내려놓고 ready 로 ')
            arm_to('drop')
            gripper(F.GRIPPER_OPEN)
            arm_to('ready')
        except (RuntimeError, KeyboardInterrupt) as e:
            print(f'정리 중단: {e}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
