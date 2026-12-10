#!/usr/bin/env python3
"""pick_grasp_check.py : 실물에서 FSM PICK 단계만 재현 — /manipulation/pick(vla_pick_server) → 팀 grasp() 순서·판정.

mission_fsm.py 전체(Nav2·VLM·지도)를 띄우지 않고, PICK 안에서 FSM이 하는 일을 같은 상수로 그대로 한다:
  Pick 액션 호출(접근) → 그리퍼 닫기(GRIPPER_CLOSED, 1.5 s) → 0.5 s → holding(HELD_A)
  → carry(SRDF, ARM_TIME) → LIFT_SETTLE_S → holding(HELD_LIFT_A) → 결과
상수·SRDF 자세는 팀 mission_fsm.py에서 import(--fsm-dir, 기본 = develop 작업 폴더 autobot-held) → 판정 규칙이 FSM과 같음.
--place면 FSM place()처럼 놓고 carry로 돌아온다(아니면 사람이 받고 그리퍼를 연 뒤 carry).
--scan: Pick 전(carry, 물체는 바닥) /scan 20장 중앙값을 기준으로 잡고, 들고 carry에 온 뒤 다시 20장 → 새로 가려진 빔을 보고
  (Nav2 costmap·AMCL은 0.15 m 안쪽을 무시 → 0.15~2.0 m에 새로 생긴 점 = Nav2가 장애물로 봄, 반환 없음으로 바뀐 빔 = 그 방향 시야 가림).
  원본: <out>/scan/<회차 ID>.json

실행(노트북, 시스템 Python + ROS, VLA venv 아님):
  source /opt/ros/lyrical/setup.bash && source ~/git/team_project/autobot-held/ros_ws/install/setup.bash
  python3 pick_grasp_check.py --category can --z 0.12 [--mode practice] [--place] [--place-preset place_can_high] [--scan]
기록: ~/autobot_data/vla_runs/runs.jsonl 에 한 줄(source = grasp_check, 서버 회차 ID 포함)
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
from sensor_msgs.msg import JointState, LaserScan

# 놓기 후보(SRDF에 없는 것만). vla_run_v4.ARM_PRESETS와 같은 값
EXTRA_PLACE = {'place_can_high': {'joint1': -0.52, 'joint2': 0.54, 'joint3': -0.36, 'joint4': 0.22},
               'place_can_v2': {'joint1': -0.52, 'joint2': 0.82, 'joint3': -1.10, 'joint4': 0.64},
               'place_can_v3': {'joint1': -0.41, 'joint2': 0.72, 'joint3': -1.10, 'joint4': 0.56},
               'place_can_v4': {'joint1': -0.40, 'joint2': 0.75, 'joint3': -1.34, 'joint4': 0.53},
               # v4에서 손 기울기 그대로 손끝만 10 cm 아래(IK, 손끝 (0.227, −0.130, 0.231), 앞벽 위 팔 최저 FK 0.226 m)
               'place_can_v4_low': {'joint1': -0.40, 'joint2': 0.604, 'joint3': -0.229, 'joint4': -0.435}}
BIN_HINT = {'place': '수거함 중심을 로봇 중심선 정면, 범퍼 앞 8.6 cm',
            'place_can': '캔 수거함 중심을 로봇 중심선 오른쪽 20 cm, 범퍼 앞 8.6 cm(E1 도킹 위치)',
            'place_can_high': '캔 수거함 중심을 로봇 중심선 오른쪽 20 cm, 범퍼 앞 8.6 cm(E1 도킹 위치)',
            'place_can_v2': '캔 수거함 중심을 로봇 중심선 오른쪽 20 cm, 범퍼 앞 8.6 cm(E1 도킹 위치)',
            'place_can_v3': '캔 수거함 중심을 로봇 중심선 오른쪽 20 cm, 범퍼 앞 8.6 cm(E1 도킹 위치)',
            'place_can_v4': '캔 수거함 중심을 로봇 중심선 오른쪽 20 cm, 범퍼 앞 8.6 cm(E1 도킹 위치)'}
NAV_MIN, NAV_MAX = 0.15, 2.0   # nav2_params.yaml obstacle_min_range / obstacle_max_range (AMCL laser_min_range 0.15)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--category', required=True, choices=['can', 'pet', 'carton'])
    ap.add_argument('--z', type=float, required=True, help='물체 꼭대기 높이(m): > 0.10 standing, 이하 lying')
    ap.add_argument('--mode', default='practice', choices=['practice', 'eval_unit', 'eval_full'])
    ap.add_argument('--cond', default='', help='조건 메모(위치 등)')
    ap.add_argument('--robot', default='pa24')
    ap.add_argument('--place', action='store_true',
                    help='잡았으면 팀 FSM place()와 같게 놓기: SRDF place(캔은 place_can) → 그리퍼 열기 → 0.5 s → carry')
    ap.add_argument('--place-preset', default=None, choices=['place', 'place_can', 'place_can_high', 'place_can_v2', 'place_can_v3', 'place_can_v4'],
                    help='놓기 자세 직접 지정(기본 = FSM과 같게 캔 place_can, 나머지 place)')
    ap.add_argument('--place-lower', default=None, choices=['place_can_v4_low'],
                    help='놓기 자세(위)에 간 뒤 이 자세로 내려가서 열고, 다시 위 자세로 올라온 뒤 carry(사용자 제안 12/10: 튕김 방지)')
    ap.add_argument('--lower-time', type=float, default=2.0, help='위 ↔ 아래 이동 시간(s)')
    ap.add_argument('--place-settle', type=float, default=0.0,
                    help='놓기 자세 도착(궤적 결과) 뒤 그리퍼 열기 전 대기(s). 0 = FSM place()와 같음')
    ap.add_argument('--close-pos', type=float, default=None,
                    help='그리퍼 닫기 목표(m, 기본 = FSM GRIPPER_CLOSED −0.0063). 더 작게(예: −0.010) 주면 물체에 닿은 뒤에도 계속 밀어 쥐는 힘이 커짐(URDF 하한 −0.018)')
    ap.add_argument('--scan', action='store_true', help='들기 전·후 /scan 비교(carry 자세 라이다 가림 확인)')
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
    scans, smeta = [], {}

    def on_scan(m):
        # LDS는 메시지마다 빔 수가 조금씩 다름 → 각도 1° 칸(−180~179°, 360칸)으로 모아 칸마다 가장 가까운 값
        r = np.array(m.ranges, dtype=float)
        ok = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max)          # 나머지 = 반환 없음
        ang = np.degrees(m.angle_min + np.arange(r.size) * m.angle_increment)
        k = (np.floor((ang + 180.0) % 360.0)).astype(int)
        b = np.full(360, np.inf)
        np.minimum.at(b, k[ok], r[ok])
        b[np.isinf(b)] = np.nan
        with lock:
            scans.append(b); del scans[:-60]
            smeta.update(angle_min=-np.pi, angle_inc=np.radians(1.0), bin='1deg min', raw_beams=int(r.size),
                         raw_angle_min=m.angle_min, raw_angle_inc=m.angle_increment, range_min=m.range_min,
                         range_max=m.range_max, frame=m.header.frame_id)
    if a.scan:
        node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)

    def grab_scan(n=20, timeout=8.0):
        with lock: scans.clear()
        t = time.time()
        while True:
            with lock:
                if len(scans) >= n: arr = np.array(scans[:n]); break
            if time.time() - t > timeout: raise RuntimeError(f'/scan {n}장 못 받음({timeout} s)')
            time.sleep(0.05)
        with np.errstate(all='ignore'):
            med = np.nanmedian(arr, axis=0)
        return med, float(np.mean(np.isnan(arr)))

    def deg(i):
        return round(float(np.degrees(smeta['angle_min'] + i * smeta['angle_inc'])), 1)

    def spans(idx):
        out = []
        for i in idx:
            if out and i == out[-1][1] + 1: out[-1][1] = i
            else: out.append([i, i])
        return [[deg(x), deg(y)] for x, y in out]

    def compare(base, held):
        bv, hv = ~np.isnan(base), ~np.isnan(held)
        closer = np.where(hv & (~bv | (held < base - 0.05)))[0]          # 새로 가까운 점이 생김(든 물체·팔)
        lost = np.where(bv & ~hv)[0]                                      # 보이던 빔이 반환 없음(0.15 m 안쪽에 가려짐 추정)
        farther = np.where(bv & hv & (held > base + 0.05))[0]             # 멀어짐(바닥 물체를 들어 올림 → 각도 확인용)
        nav = closer[(held[closer] >= NAV_MIN) & (held[closer] <= NAV_MAX)]
        return dict(n_beams=int(base.size), n_closer=int(closer.size), n_lost=int(lost.size), n_nav_obstacle=int(nav.size),
                    closer_deg=spans(closer), lost_deg=spans(lost), farther_deg=spans(farther), nav_obstacle_deg=spans(nav),
                    closer_min_m=None if closer.size == 0 else round(float(np.nanmin(held[closer])), 3))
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
    scan_base = None
    try:
        if a.scan:
            with lock:
                dev = max(abs(st.get(j, (9, None))[0] - v) for j, v in carry.items())
            run['scan_base_carry_dev'] = round(dev, 3)
            scan_base, nan_b = grab_scan()
            print(f'[scan 기준] Pick 전, carry 차이 {dev:.3f} rad(≤ 0.05면 같은 팔 자세), 빔 {scan_base.size}개, 반환 없음 비율 {nan_b:.2f}')
            if dev > 0.05: print('  ⚠ 팔이 carry가 아님 → 비교에 팔 자세 차이도 섞임(기록만)')
        goal = Pick.Goal(); goal.category = a.category; goal.target.pose.position.z = a.z
        h = wait(pick.send_goal_async(goal), 10.0)
        if not h.accepted: raise RuntimeError('Pick goal 거부(서버 사용 중?)')
        res = wait(h.get_result_async(), 120.0).result
        run.update(pick_success=res.success, pick_message=res.message)
        print(f'[PICK] success={res.success}  {res.message}')
        if not res.success:
            run['result'] = 'pick_failed'
        else:
            close_pos = F.GRIPPER_CLOSED if a.close_pos is None else a.close_pos
            if not -0.0175 <= close_pos <= 0.0: raise RuntimeError(f'--close-pos {close_pos} 범위 밖(−0.0175~0)')
            run['close_pos_cmd'] = close_pos
            traj(grip, ['gripper_left_joint'], [close_pos], 1.5); time.sleep(0.5)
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
        if a.scan and scan_base is not None and run.get('result') == 'held':
            scan_held, nan_h = grab_scan()
            cmp = compare(scan_base, scan_held)
            run['scan'] = cmp
            os.makedirs(os.path.join(a.out, 'scan'), exist_ok=True)
            with open(os.path.join(a.out, 'scan', run['trial_id'] + '.json'), 'w') as f:
                json.dump(dict(meta=smeta, base=[None if np.isnan(v) else round(float(v), 4) for v in scan_base],
                               held=[None if np.isnan(v) else round(float(v), 4) for v in scan_held], compare=cmp), f)
            print(f"[scan 들고 carry] 새 점 {cmp['n_closer']}빔 {cmp['closer_deg']} 최소 {cmp['closer_min_m']} m / "
                  f"Nav2 장애물 범위(0.15~2.0 m) {cmp['n_nav_obstacle']}빔 {cmp['nav_obstacle_deg']} / "
                  f"반환 없어짐 {cmp['n_lost']}빔 {cmp['lost_deg']} / 멀어짐(바닥 물체 자리) {cmp['farther_deg']}")
        r = ''
        while r not in ('y', 'n', 'u'):
            r = input('사람 판정 — 물체를 들고 있나? (y/n/u): ').strip().lower()
        run['human'] = r
        if a.place and r == 'y':
            preset = a.place_preset or ('place_can' if a.category == 'can' else 'place')
            pz = EXTRA_PLACE[preset] if preset in EXTRA_PLACE else F.srdf_pose(preset)
            input(f'{BIN_HINT[preset]}에 놓고 엔터 = 놓기 {preset} {list(pz.values())}(FSM place와 같은 순서)')
            t1 = time.time()
            ec = traj(arm, list(pz), list(pz.values()), F.ARM_TIME)

            def arm_now():
                with lock:
                    return {j: round(st[j][0], 3) for j in pz if j in st}
            at0 = arm_now()                                   # 궤적 결과가 온 순간(= FSM이 그리퍼를 여는 순간)
            if a.place_settle > 0: time.sleep(a.place_settle)
            at1 = arm_now()                                   # 실제로 여는 순간
            err0 = max(abs(at0[j] - v) for j, v in pz.items()) if len(at0) == len(pz) else None
            err1 = max(abs(at1[j] - v) for j, v in pz.items()) if len(at1) == len(pz) else None
            run.update(place_error_code=ec, place_at_result=at0, place_err_at_result=err0,
                       place_settle_s=a.place_settle, place_at_open=at1, place_err_at_open=err1)
            print(f'[놓기 자세] 궤적 결과 {ec}, 결과 순간 실제 {at0}(목표와 최대 차이 {err0}) → {a.place_settle} s 뒤 {at1}(차이 {err1})')
            if a.place_lower:
                plo = EXTRA_PLACE[a.place_lower]
                ec2 = traj(arm, list(plo), list(plo.values()), a.lower_time)
                if a.place_settle > 0: time.sleep(a.place_settle)
                with lock:
                    at2 = {j: round(st[j][0], 3) for j in plo if j in st}
                err2 = max(abs(at2[j] - v) for j, v in plo.items()) if len(at2) == len(plo) else None
                run.update(place_lower=a.place_lower, place_lower_pose=plo, place_lower_error_code=ec2,
                           place_at_lower=at2, place_err_at_lower=err2)
                print(f'[내리기] {a.place_lower} 궤적 결과 {ec2}, 실제 {at2}(목표와 최대 차이 {err2})')
            traj(grip, ['gripper_left_joint'], [F.GRIPPER_OPEN], 1.5); time.sleep(0.5)
            if a.place_lower:
                traj(arm, list(pz), list(pz.values()), a.lower_time)   # 수거함 벽에 안 걸리게 위로 먼저 빼고 carry
            traj(arm, list(carry), list(carry.values()), F.ARM_TIME)
            run.update(place_preset=preset, place_pose=pz, place_s=round(time.time() - t1, 2))
            pr = ''
            while pr not in ('y', 'n', 'u'):
                pr = input('놓기 성공? (y=수거함 안 / n=밖·걸림 / u=미확인): ').strip().lower()
            run['place_human'] = pr
            run['placed'] = True
    except (Exception, KeyboardInterrupt) as e:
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
