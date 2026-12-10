#!/usr/bin/env python3
"""weigh_probe.py : 선 페트병 잡기 판정 v2 후보 측정(3b) — 빈손 vs 선 병, 자세 A(carry) / B(앞으로 뻗음) 관절 전류 + 손목 사진.

한 회차 흐름(실제 FSM PICK과 같은 길):
  carry 자세에서 기준 측정(A0) → B 자세로 옮겨 기준 측정(B0) → carry 복귀
  → /manipulation/pick(vla_pick_server, 선 병 명령문) 접근 → 그리퍼 닫기 → carry로 들기
  → 들고 측정(A1) + 사진 → B 자세로 옮겨 들고 측정(B1) + 사진 → carry 복귀 → 사람 판정 → 손 받치고 그리퍼 열기
측정 = 2 s 대기 뒤 2 s 동안 10 Hz, 관절별 중앙값·표준편차(joint2·joint3·joint4·그리퍼).
빈손 회차는 물체 없이 같은 순서(VLA는 물체가 없어도 접근함). 상수·carry 자세는 팀 mission_fsm.py에서 읽음.

실행(노트북, 시스템 Python + ROS, VLA venv 아님. vla_pick_server는 --return-start 없이 따로 실행 중):
  source /opt/ros/lyrical/setup.bash && source ~/git/team_project/autobot-held/ros_ws/install/setup.bash
  python3 weigh_probe.py --kind empty    (물체 없음)
  python3 weigh_probe.py --kind bottle   (선 페트병, 범퍼 끝 13 cm 정중앙)
기록: ~/autobot_data/vla_runs/weigh/<회차 ID>/ (a1.jpg, b1.jpg) + ~/autobot_data/vla_runs/weigh/weigh.jsonl 한 줄
"""
import argparse
import datetime
import json
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from control_msgs.action import FollowJointTrajectory
from recycling_interfaces.action import Pick
from sensor_msgs.msg import CompressedImage, JointState

# B = 무게 재는 자세: 팔을 앞으로 수평에 가깝게 뻗어 joint2·3에서 그리퍼까지 수평 거리를 늘림(지렛대 길게).
# 전부 0 = link2 세움 + link3~5 앞으로 수평(OpenMANIPULATOR-X 기준), 손끝 높이 약 0.3 m(바닥·몸체와 거리 큼, URDF 계산).
WEIGH_B = {'joint1': 0.0, 'joint2': 0.0, 'joint3': 0.0, 'joint4': 0.0}
MEAS = ['joint2', 'joint3', 'joint4', 'gripper_left_joint']


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--kind', required=True, choices=['empty', 'bottle'])
    ap.add_argument('--cond', default='center')
    ap.add_argument('--fsm-dir', default=os.path.expanduser('~/git/team_project/autobot-held/ros_ws/src/mission/scripts'))
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/vla_runs/weigh'))
    ap.add_argument('--b-time', type=float, default=4.0, help='carry ↔ B 이동 시간(s)')
    a = ap.parse_args()
    sys.path.insert(0, a.fsm_dir)
    import mission_fsm as F
    carry = F.srdf_pose('carry')

    rclpy.init()
    node = Node('weigh_probe')
    lock = threading.Lock()
    st, img = {}, {}

    def on_js(m):
        with lock:
            eff = m.effort if len(m.effort) == len(m.name) else [None] * len(m.name)
            for n, p, e in zip(m.name, m.position, eff):
                st[n] = (p, e)

    def on_img(m):
        with lock:
            img['data'], img['t'] = bytes(m.data), time.time()
    node.create_subscription(JointState, '/joint_states', on_js, 10)
    node.create_subscription(CompressedImage, '/camera/wrist/color/image_raw/compressed', on_img, qos_profile_sensor_data)
    pick = ActionClient(node, Pick, '/manipulation/pick')
    arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    grip = ActionClient(node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    ex = MultiThreadedExecutor(); ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    def wait(fut, timeout):
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout: raise RuntimeError('응답 없음')
            time.sleep(0.01)
        return fut.result()

    def traj(client, joints, sec):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(joints)
        g.trajectory.points = [F.JointTrajectoryPoint(positions=[float(v) for v in joints.values()],
                                                      time_from_start=F.Duration(seconds=sec).to_msg())]
        h = wait(client.send_goal_async(g), 5.0)
        if not h.accepted: raise RuntimeError('goal 거부(컨트롤러)')
        code = wait(h.get_result_async(), sec + 10.0).result.error_code
        if code != 0: raise RuntimeError(f'궤적 실패 error_code {code}')

    def measure(tag, tdir=None):
        time.sleep(2.0)
        vals = []
        for _ in range(20):
            with lock:
                vals.append([(st.get(n, (None, None))[1] or 0.0) for n in MEAS])
            time.sleep(0.1)
        v = np.array(vals)
        out = dict(med=np.round(np.median(v, 0), 4).tolist(), std=np.round(np.std(v, 0), 4).tolist())
        if tdir:
            with lock:
                data = img.get('data')
            if data:
                with open(os.path.join(tdir, f'{tag}.jpg'), 'wb') as f: f.write(data)
                out['jpg'] = f'{tag}.jpg'
        print(f'  [{tag}] j2 j3 j4 grip 중앙값 {out["med"]}  흔들림 {out["std"]}')
        return out

    for c in (pick, arm, grip):
        if not c.wait_for_server(timeout_sec=10.0): raise SystemExit(f'액션 서버 없음: {c._action_name}')
    trial = 'w_' + datetime.datetime.now().strftime('%m%d_%H%M%S')
    tdir = os.path.join(a.out, trial); os.makedirs(tdir)
    run = dict(trial_id=trial, kind=a.kind, cond=a.cond, robot='pa24', carry=carry, weigh_b=WEIGH_B,
               start=datetime.datetime.now().isoformat(timespec='seconds'))
    print(f'[{trial}] {a.kind}: carry → 기준 측정(A0, B0). 팔·로봇을 건드리지 마세요')
    try:
        traj(grip, {'gripper_left_joint': F.GRIPPER_OPEN}, 1.5)
        traj(arm, carry, 6.0)
        run['A0'] = measure('a0', tdir)
        traj(arm, WEIGH_B, a.b_time); run['B0'] = measure('b0', tdir)
        traj(arm, carry, a.b_time)
        input('물체를 놓고(빈손 회차는 그대로) 손을 뺀 뒤 엔터 = 접근 시작 ')
        goal = Pick.Goal(); goal.category = 'pet'; goal.target.pose.position.z = 0.20
        res = wait(wait(pick.send_goal_async(goal), 10.0).get_result_async(), 120.0).result
        run['pick'] = res.message
        print(f'  [PICK] {res.success} {res.message}')
        if not res.success: raise RuntimeError(f'접근 실패: {res.message}')
        traj(grip, {'gripper_left_joint': F.GRIPPER_CLOSED}, 1.5); time.sleep(0.5)
        with lock:
            run['closed'] = st.get('gripper_left_joint')
        traj(arm, carry, F.ARM_TIME)
        run['A1'] = measure('a1', tdir)
        traj(arm, WEIGH_B, a.b_time); run['B1'] = measure('b1', tdir)
        traj(arm, carry, a.b_time)
        for k in ('A', 'B'):
            run[f'd{k}'] = np.round(np.array(run[f'{k}1']['med']) - np.array(run[f'{k}0']['med']), 4).tolist()
        print(f"  Δ(들고 − 기준) j2 j3 j4 grip  A: {run['dA']}   B: {run['dB']}")
        r = ''
        while r not in ('y', 'n', 'u'):
            r = input('사람 판정 — carry에서 물체를 들고 있나? (y/n/u): ').strip().lower()
        run['human'] = r
        run['result'] = 'ok'
    except (RuntimeError, KeyboardInterrupt) as e:
        run.update(result='aborted', reason=str(e)); print(f'중단: {e}')
    finally:
        input('물체를 받을 손을 댄 뒤 엔터 = 그리퍼 열기')
        try: traj(grip, {'gripper_left_joint': F.GRIPPER_OPEN}, 1.5)
        except Exception as e: print(f'그리퍼 열기 실패: {e}')
        try: traj(arm, carry, 6.0)
        except Exception as e: print(f'carry 이동 실패: {e}')
        run['end'] = datetime.datetime.now().isoformat(timespec='seconds')
        with open(os.path.join(a.out, 'weigh.jsonl'), 'a') as f:
            f.write(json.dumps(run, ensure_ascii=False) + '\n')
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
