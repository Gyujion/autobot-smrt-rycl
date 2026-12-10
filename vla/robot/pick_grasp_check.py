#!/usr/bin/env python3
"""pick_grasp_check.py : 실물에서 FSM PICK 단계만 재현 — /manipulation/pick(vla_pick_server) → 팀 grasp() 순서·판정.

mission_fsm.py 전체(Nav2·VLM·지도)를 띄우지 않고, PICK 안에서 FSM이 하는 일을 같은 상수로 그대로 한다:
  Pick 액션 호출(접근) → 그리퍼 닫기(GRIPPER_CLOSED, 1.5 s) → 0.5 s → holding(HELD_A)
  → carry(SRDF, ARM_TIME) → LIFT_SETTLE_S → holding(HELD_LIFT_A) → 결과
상수·SRDF 자세는 팀 mission_fsm.py에서 import(--fsm-dir, 기본 = develop 작업 폴더 autobot-held) → 판정 규칙이 FSM과 같음.
물체는 사람이 받고 그리퍼를 연 뒤 팔은 carry(= 시작 자세)에 둔다.

실행(노트북, 시스템 Python + ROS, VLA venv 아님):
  source /opt/ros/lyrical/setup.bash && source ~/git/team_project/autobot-held/ros_ws/install/setup.bash
  python3 pick_grasp_check.py --category can --z 0.12 [--mode practice]
기록: ~/autobot_data/vla_runs/runs.jsonl 에 한 줄(source = grasp_check, 서버 회차 ID 포함)
"""
import argparse
import datetime
import json
import os
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from recycling_interfaces.action import Pick
from sensor_msgs.msg import JointState


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--category', required=True, choices=['can', 'pet', 'carton'])
    ap.add_argument('--z', type=float, required=True, help='물체 꼭대기 높이(m): > 0.10 standing, 이하 lying')
    ap.add_argument('--mode', default='practice', choices=['practice', 'eval_unit', 'eval_full'])
    ap.add_argument('--cond', default='', help='조건 메모(위치 등)')
    ap.add_argument('--robot', default='pa24')
    ap.add_argument('--place', action='store_true',
                    help='잡았으면 팀 FSM place()와 같게 놓기: SRDF place(캔은 place_can) → 그리퍼 열기 → 0.5 s → carry')
    ap.add_argument('--fsm-dir', default=os.path.expanduser('~/git/team_project/autobot-held/ros_ws/src/mission/scripts'))
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/vla_runs'))
    a = ap.parse_args()

    sys.path.insert(0, a.fsm_dir)
    import mission_fsm as F   # 팀 상수·SRDF 읽기만 사용
    held_a, lift_a = F.HELD_A, getattr(F, 'HELD_LIFT_A', F.HELD_A)
    settle = getattr(F, 'LIFT_SETTLE_S', 0.3)
    carry = F.srdf_pose('carry')

    rclpy.init()
    node = Node('pick_grasp_check')
    st = {}
    lock = threading.Lock()

    def on_js(m):
        with lock:
            for n, p, *e in zip(m.name, m.position, m.effort if len(m.effort) == len(m.name) else [None] * len(m.name)):
                st[n] = (p, e[0] if e else None)
    node.create_subscription(JointState, '/joint_states', on_js, 10)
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

    def traj(client, names, pos, sec):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(names)
        g.trajectory.points = [F.JointTrajectoryPoint(positions=[float(v) for v in pos],
                                                      time_from_start=F.Duration(seconds=sec).to_msg())]
        h = wait(client.send_goal_async(g), 5.0)
        if not h.accepted: raise RuntimeError('goal 거부(컨트롤러)')
        return wait(h.get_result_async(), sec + 10.0).result.error_code

    def gripper():
        with lock:
            return st.get('gripper_left_joint', (None, None))

    for c in (pick, arm, grip):
        if not c.wait_for_server(timeout_sec=10.0): raise SystemExit(f'액션 서버 없음: {c._action_name}')
    run = dict(trial_id='g_' + datetime.datetime.now().strftime('%m%d_%H%M%S'), source='grasp_check', mode=a.mode,
               env='real', robot=a.robot, cond=a.cond, category=a.category, object_top_m=a.z,
               rule=f'FSM holding: close {held_a} A, carry {settle} s {lift_a} A (sign, no position)',
               start=datetime.datetime.now().isoformat(timespec='seconds'))
    t0 = time.time()
    try:
        goal = Pick.Goal(); goal.category = a.category; goal.target.pose.position.z = a.z
        h = wait(pick.send_goal_async(goal), 10.0)
        if not h.accepted: raise RuntimeError('Pick goal 거부(서버 사용 중?)')
        res = wait(h.get_result_async(), 120.0).result
        run.update(pick_success=res.success, pick_message=res.message)
        print(f'[PICK] success={res.success}  {res.message}')
        if not res.success:
            run['result'] = 'pick_failed'
        else:
            traj(grip, ['gripper_left_joint'], [F.GRIPPER_CLOSED], 1.5); time.sleep(0.5)
            p1, c1 = gripper()
            h1 = c1 is not None and c1 >= held_a
            run.update(closed_pos=p1, closed_effort=c1, held_close=h1)
            print(f'[닫기] 위치 {p1}  전류 {c1}  → 판정(≥{held_a}) {h1}')
            if not h1 and a.category == 'pet' and a.z > F.LYING_TOP and hasattr(F, 'WEIGH_POSE'):
                # 팀 grasp()와 같음: 선 병은 carry로 들고 WEIGH_POSE에서 joint4 전류(2 s 뒤 2 s 중앙값)로 판정
                traj(arm, list(carry), list(carry.values()), F.ARM_TIME)
                traj(arm, list(F.WEIGH_POSE), list(F.WEIGH_POSE.values()), F.WEIGH_MOVE_S); time.sleep(settle)
                vals = []
                for _ in range(20):
                    with lock:
                        e = st.get('joint4', (None, None))[1]
                    if e is not None: vals.append(e)
                    time.sleep(0.1)
                traj(arm, list(carry), list(carry.values()), F.WEIGH_MOVE_S)
                j4 = sorted(vals)[len(vals) // 2] if vals else None
                hw = j4 is not None and j4 <= F.WEIGH_J4_HELD
                run.update(weigh_j4=j4, held_weigh=hw, result='held' if hw else 'weigh_failed',
                           rule_weigh=f'standing pet: WEIGH_POSE joint4 <= {F.WEIGH_J4_HELD} (empty >= {F.WEIGH_J4_EMPTY})')
                print(f'[무게] joint4 {j4} → 판정(≤{F.WEIGH_J4_HELD}) {hw}')
            elif not h1:
                run['result'] = 'grasp_failed'
            else:
                traj(arm, list(carry), list(carry.values()), F.ARM_TIME); time.sleep(settle)
                p2, c2 = gripper()
                h2 = c2 is not None and c2 >= lift_a
                run.update(lift_pos=p2, lift_effort=c2, held_lift=h2, result='held' if h2 else 'slipped')
                print(f'[carry {settle} s] 위치 {p2}  전류 {c2}  → 판정(≥{lift_a}) {h2}')
        run['cycle_s'] = round(time.time() - t0, 2)
        r = ''
        while r not in ('y', 'n', 'u'):
            r = input('사람 판정 — 물체를 들고 있나? (y/n/u): ').strip().lower()
        run['human'] = r
        if a.place and r == 'y':
            input('수거함을 범퍼 앞 8.6 cm 정중앙에 놓고 엔터 = 놓기(FSM place와 같은 순서)')
            preset = 'place_can' if a.category == 'can' else 'place'
            pz = F.srdf_pose(preset)
            t1 = time.time()
            traj(arm, list(pz), list(pz.values()), F.ARM_TIME)
            traj(grip, ['gripper_left_joint'], [F.GRIPPER_OPEN], 1.5); time.sleep(0.5)
            traj(arm, list(carry), list(carry.values()), F.ARM_TIME)
            run.update(place_preset=preset, place_pose=pz, place_s=round(time.time() - t1, 2))
            pr = ''
            while pr not in ('y', 'n', 'u'):
                pr = input('놓기 성공? (y=수거함 안 / n=밖·걸림 / u=미확인): ').strip().lower()
            run['place_human'] = pr
            run['placed'] = True
    except (RuntimeError, KeyboardInterrupt) as e:
        run.update(result='aborted', reason=str(e))
        print(f'중단: {e}')
    finally:
        if not run.get('placed'):
            input('물체를 받을 손을 댄 뒤 엔터 = 그리퍼 열기')
        try: traj(grip, ['gripper_left_joint'], [F.GRIPPER_OPEN], 1.5)
        except Exception as e: print(f'그리퍼 열기 실패: {e}')
        try: traj(arm, list(carry), list(carry.values()), 6.0)   # 팔은 carry(= 시작 자세)에 둠(접근 자세에서 토크 방지)
        except Exception as e: print(f'carry 이동 실패: {e}')
        run['end'] = datetime.datetime.now().isoformat(timespec='seconds')
        with open(os.path.join(a.out, 'runs.jsonl'), 'a') as f:
            f.write(json.dumps(run, ensure_ascii=False) + '\n')
        print(json.dumps({k: run.get(k) for k in ('trial_id', 'pick_message', 'held_close', 'held_lift', 'weigh_j4', 'held_weigh', 'result', 'place_human',
                                                   'human', 'cycle_s')}, ensure_ascii=False))
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
