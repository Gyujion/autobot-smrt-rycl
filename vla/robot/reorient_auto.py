#!/usr/bin/env python3
"""reorient_auto.py : 카메라로 보고 스스로 가로 누운 물체를 돌리기 (인식 → 밀기 → 다시 인식, 최대 N회)

1) 인식 자세(object_pose.PERCEIVE)로 이동 → 손목 D435 깊이로 물체 중심·긴 축 각도·길이·폭 (object_pose.py)
2) 누운 물체이고 반지름 방향과 어긋남 δ ≥ --min-deg 이면 reorient_push 계획(IK) → 검사 → 밀기
3) 인식 자세로 돌아와 다시 인식 → δ < --min-deg 이면 성공, 아니면 2)로 (최대 --max-tries)
결과: success(이미 세로 또는 돌림) / fail(횟수 초과·계획 불가·인식 실패) + 사유. 매 인식 캡처와 결과를 ~/push_runs 에 기록
성공 기준(시험 전 고정): 누운 물체의 긴 축이 로봇 반지름 방향과 30° 이내. 세운 물체는 밀지 않음.

실행(pa24 Pi, 브링업 켠 상태): 아래 env -i 줄로. 입력 대기 있음(시작 전 엔터).
  python3 reorient_auto.py                 # 기본: 실제 밀기
  python3 reorient_auto.py --dry           # 인식·계획만, 밀지 않음(인식 자세로는 이동함)
필요: 같은 폴더에 object_pose.py, reorient_push.py
"""
import argparse
import math
import datetime
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import object_pose as op                     # noqa: E402
import reorient_push as rp                   # noqa: E402

AUTO_VER = 'v1.1'   # v1.1: 몸체 이동 검사는 직진 1 cm 넘을 때만(회전만 하면 물체 거리가 늘 수 있음), object_pose v0.10. v1.0: v1.0: object_pose v0.9(범퍼 앞만·가림 덩어리 합침·누움=높이), 부분 인식이면 joint1 ±0.3 rad로 옆에서 다시 봄. v0.9: v0.9: 밀기 계획이 IK 밖이면 미는 길이 9 → 7 → 5 cm로 줄여 다시 계획. v0.8: v0.8: 밀기 사이 다가가기 목표 x 0.21(0.17은 그리퍼 가림), 성공 뒤 VLA용 x 0.18로 다가가고 끝(재인식 안 함), 밀고 난 뒤 '세움'은 가림 의심으로 성공 처리 안 함, --category 기록. v0.7: v0.7: 몸체 다가가기 — 물체가 밀려 멀어지면(또는 끝나고 VLA 범위 밖이면) /cmd_vel로 회전·직진해 물체 중심을 --base-target x에 맞춘 뒤 다시 인식(밀기 횟수에 안 셈). 12/11: 한 번 밀기 30~36°·3.5~4.9 cm 이동, 두 번째가 도달 거리 밖. v0.6: v0.6: 바깥 밀기만. v0.5: v0.5: 당기기 높이·처짐 보정 인자, 밀기 종류 출력. v0.4: v0.4: end_frac 0.35. v0.3: v0.3: 판정 이유 출력, stroke·end_frac 인자. v0.2: v0.2: 컬러 저장, 종료 segfault 수정


def push_args(a):
    """reorient_push.plan_push 가 쓰는 인자 묶음"""
    return argparse.Namespace(mode='push', min_deg=a.min_deg, stroke=a.stroke, end_frac=a.end_frac, clear=0.015, z_push=a.z_push,
                              z_pull=a.z_pull, sag_per_m=a.sag_per_m, z_cap=a.z_cap, allow_pull=a.allow_pull,
                              tip_offset=a.tip_offset, z_hover=0.12, z_min=0.010, z_offset=0.0, max_reach=0.37,
                              phi_max=1.45, phi_min=0.30)


def run_traj(node, traj, dt, grip_close=True):
    from rclpy.action import ActionClient
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint

    def go(client, names, pts, step):
        g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = names
        for k, p in enumerate(pts, 1):
            pt = JointTrajectoryPoint(); pt.positions = [float(v) for v in p]
            t = k * step; pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            g.trajectory.points.append(pt)
        f = client.send_goal_async(g); t0 = time.time()
        while not f.done():
            if time.time() - t0 > 5: raise RuntimeError('goal 응답 없음')
            time.sleep(0.02)
        gh = f.result()
        if not gh.accepted: raise RuntimeError('goal 거부(컨트롤러)')
        rf = gh.get_result_async(); t0 = time.time()
        try:
            while not rf.done():
                if time.time() - t0 > len(pts) * step + 10: raise RuntimeError('goal 시간 초과')
                time.sleep(0.02)
        except BaseException:
            gh.cancel_goal_async(); raise
        return rf.result().result.error_code

    arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    grip = ActionClient(node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    for c in (arm, grip):
        if not c.wait_for_server(timeout_sec=10): raise RuntimeError('액션 서버 없음')
    go(arm, rp.ARM, [traj[0]], 3.0)
    if grip_close:
        go(grip, [rp.GRIP], [[rp.GRIP_CLOSE]], 1.0)
    return go(arm, rp.ARM, traj, dt)


# ---------- 몸체 다가가기(v0.7) ----------
def base_setup(node):
    """Capture 노드에 /odom 구독·/cmd_vel(TwistStamped, 팀 FSM과 같은 형식) 발행 추가"""
    import math
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    node.odom = None

    def cb(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        node.odom = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), time.time())
    node.create_subscription(Odometry, '/odom', cb, 10)
    node.cmd_pub = node.create_publisher(TwistStamped, '/cmd_vel', 10)


def base_twist(node, v, w):
    from geometry_msgs.msg import TwistStamped
    t = TwistStamped()
    t.header.frame_id, t.header.stamp = 'base_link', node.get_clock().now().to_msg()
    t.twist.linear.x, t.twist.angular.z = float(v), float(w)
    node.cmd_pub.publish(t)


def base_move(node, turn, dist, v=0.04, w=0.25):
    """제자리 회전 turn rad → 직진 dist m (odom 기준, 저속). 반환: 실제 (회전, 이동)"""
    import math
    t0 = time.time()
    while node.odom is None or time.time() - node.odom[3] > 0.5:
        if time.time() - t0 > 3: raise RuntimeError('/odom 없음(몸체 이동 불가)')
        time.sleep(0.05)
    x0, y0, a0, _ = node.odom
    try:
        end = time.time() + abs(turn) / w + 3
        while abs(turn) > 0.02 and time.time() < end:
            d = math.remainder(node.odom[2] - a0, 2 * math.pi)
            if abs(d) >= abs(turn) - 0.01: break
            base_twist(node, 0.0, math.copysign(w, turn)); time.sleep(0.05)
        base_twist(node, 0, 0); time.sleep(0.3)
        x1, y1, _, _ = node.odom
        end = time.time() + abs(dist) / v + 3
        while dist > 0.005 and time.time() < end:
            if math.hypot(node.odom[0] - x1, node.odom[1] - y1) >= dist: break
            base_twist(node, v, 0.0); time.sleep(0.05)
    finally:
        for _ in range(5):
            base_twist(node, 0, 0); time.sleep(0.05)
    x2, y2, a2, _ = node.odom
    return round(math.remainder(a2 - a0, 2 * math.pi), 3), round(math.hypot(x2 - x1, y2 - y1), 3)


def base_need(res, a):
    """물체 중심을 (base_target, 0)으로: 필요한 (회전, 직진). 필요 없으면 None"""
    import math
    x, y = res['center']
    turn = math.atan2(y, x)
    dist = math.hypot(x, y) - a.base_target
    if abs(turn) < math.radians(4) and dist < 0.01:
        return None
    return round(turn, 3), round(min(max(dist, 0.0), a.base_max), 3)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dry', action='store_true', help='인식·계획만(밀지 않음)')
    ap.add_argument('--max-tries', type=int, default=3)
    ap.add_argument('--min-deg', type=float, default=30.0)
    ap.add_argument('--stroke', type=float, default=0.09)
    ap.add_argument('--end-frac', type=float, default=0.35)
    ap.add_argument('--z-push', type=float, default=0.020, help='손가락 끝 높이 m')
    ap.add_argument('--tip-offset', type=float, default=0.022)
    ap.add_argument('--z-pull', type=float, default=0.027, help='당길 때 손가락 끝 높이 m')
    ap.add_argument('--z-cap', type=float, default=0.030)
    ap.add_argument('--allow-pull', action='store_true', help='당기기 허용(기본 끔: 물체 위를 긁음)')
    ap.add_argument('--sag-per-m', type=float, default=0.10)
    ap.add_argument('--dt', type=float, default=0.10)
    ap.add_argument('--near', type=float, nargs=2, help='이 x y 가까운 물체(여러 개일 때)')
    ap.add_argument('--mode-eval', default='practice', choices=['practice', 'eval_unit', 'eval_full'])
    ap.add_argument('--out', default=os.path.expanduser('~/push_runs'))
    ap.add_argument('--no-base', action='store_true', help='몸체 다가가기 끔(v0.6 동작)')
    ap.add_argument('--base-target', type=float, default=0.21,
                    help='밀기 사이 물체 중심 목표 x(m). 0.17은 그리퍼가 물체를 가려 오인식(12/11 auto_1211_113348) → 0.21(밀기 도달 안쪽)')
    ap.add_argument('--vla-target', type=float, default=0.18,
                    help='성공 뒤 VLA 잡기용 물체 중심 x(m, 범퍼 앞 약 11 cm). 다가간 뒤 다시 인식하지 않음(가림)')
    ap.add_argument('--category', default='carton', choices=['carton', 'can', 'pet'], help='기록용(물체별 규칙은 측정 뒤)')
    ap.add_argument('--base-max', type=float, default=0.15, help='한 번에 직진 최대(m)')
    ap.add_argument('--yes', action='store_true', help='시작 엔터 대기 없음(mission_fsm 이 부를 때)')
    a = ap.parse_args()

    run_id = f"auto_{datetime.datetime.now():%m%d_%H%M%S}"
    rec = dict(run_id=run_id, ver=AUTO_VER, pose_ver=op.POSE_VER, push_ver=rp.PUSH_VER, mode=a.mode_eval,
               dry=a.dry, args=vars(a), tries=[], start=datetime.datetime.now().isoformat(timespec='seconds'))
    pa = push_args(a)
    node = op.make_capture_node()
    try:
        if not a.yes:
            input(f'[{run_id}] 물체를 놓고 주변 확인 후 엔터 (중단 Ctrl+C) ')
        if not a.dry and not a.no_base:
            base_setup(node)
        rec['base_moves'] = []
        k = pushes = 0
        while k < 2 * a.max_tries + 4:                       # 인식 횟수 상한(밀기 + 다가가기)
            op.move_arm(node, op.PERCEIVE)
            depth, K, q = node.grab(5, 5.0)
            res = op.estimate(depth, K, q, near=a.near)
            tag = op.save_capture(a.out, depth, K, q, res, node.color)
            print(f'[인식 {k}] ', end=''); op.show(res)
            if res['ok'] and res.get('partial'):
                # v1.0: 손가락이 물체 한쪽을 가림 → joint1을 ±0.3 rad 돌려 가림을 옆으로 옮겨 다시 봄(좌표는 FK로 같은 base 기준)
                for j1 in (0.30, -0.30):
                    op.move_arm(node, [j1] + list(op.PERCEIVE[1:]))
                    d2, K2, q2 = node.grab(5, 5.0)
                    r2 = op.estimate(d2, K2, q2, near=res['center'])
                    tag2 = op.save_capture(a.out, d2, K2, q2, r2, node.color)
                    print(f'  [옆에서 다시 보기 joint1 {j1:+.2f}] ', end=''); op.show(r2)
                    if r2['ok'] and r2['lying'] and not r2.get('partial'):
                        res, tag = r2, tag2; break
                op.move_arm(node, op.PERCEIVE)
            t = dict(k=k, capture=tag, pose=res, pushes=pushes)
            rec['tries'].append(t); k += 1
            if not res['ok']:
                rec.update(result='fail', reason=f"인식 실패: {res['reason']}"); break
            if not res['lying']:
                rec.update(result='success' if pushes else 'skip', reason=f"세운 물체(높이 {res['height']*100:.1f} cm, 밀지 않음)"); break
            if res.get('partial'):
                rec.update(result='fail', reason=f"부분 인식(옆에서 봐도 길이 {res['length']*100:.1f} cm): 손가락 가림"); break
            print(f"  판정: 누움, 반지름 방향(로봇→물체)과 긴 축 사이 {res['delta_deg']}° "
                  f"({'잡을 수 있는 방향' if res['delta_deg'] < a.min_deg else '돌려야 함'})")
            last = rec['base_moves'][-1] if rec['base_moves'] else None
            if last and 'x_after' not in last and not last.get('final'):               # 다가간 직후 인식: 물체가 실제로 가까워졌나(odom만 믿지 않음)
                last['x_after'] = round(math.hypot(*res['center']), 3)
                seen = last['x_before'] - last['x_after']
                if last['got'][1] > 0.01 and seen < 0.5 * last['got'][1]:   # v1.1: 제자리 회전만(직진 0)이면 검사 안 함(auto_1211_142756 오판)
                    rec.update(result='fail', reason=f"몸체 이동 안 됨: odom {last['got'][1]:.3f} m인데 물체 거리 변화 {seen:.3f} m "
                                                     f"(/cmd_vel 형식·구독자, /odom 발행자 확인)"); break
            done = res['delta_deg'] < a.min_deg
            if done:
                fin = None
                if not (a.dry or a.no_base):
                    fin = base_need(res, argparse.Namespace(base_target=a.vla_target, base_max=a.base_max))
                    if fin:
                        print(f"  VLA 자리로 다가가기: 회전 {fin[0]:+.3f} rad, 직진 {fin[1]:.3f} m (목표 물체 x {a.vla_target})")
                        got = base_move(node, *fin)
                        rec['base_moves'].append(dict(after_pushes=pushes, done=True, need=fin, got=got, final=True))
                        print(f"    실제: 회전 {got[0]:+.3f} rad, 이동 {got[1]:.3f} m")
                rec.update(result='success', reason=f"δ {res['delta_deg']}° < {a.min_deg}° ({pushes}회 밀기, 다가가기 {len(rec['base_moves'])}회)")
                break
            need = None if (a.dry or a.no_base) else base_need(res, a)
            if need and (pushes > 0 or not rp.plan_push(res['center'][0], res['center'][1], res['yaw'],
                                                                 res['length'], res['width'], pa)['ok']):
                # 밀린 뒤·끝난 뒤(VLA 범위로)·지금 자리에서 계획 불가일 때만 다가감. 처음 자리에서 밀 수 있으면 그대로 밂
                print(f"  몸체 다가가기: 회전 {need[0]:+.3f} rad, 직진 {need[1]:.3f} m (목표 물체 x {a.base_target})")
                got = base_move(node, *need)
                rec['base_moves'].append(dict(after_pushes=pushes, done=done, need=need, got=got,
                                              x_before=round(math.hypot(*res['center']), 3)))
                print(f"    실제: 회전 {got[0]:+.3f} rad, 이동 {got[1]:.3f} m")
                continue                                       # 다시 인식(밀기 횟수에 안 셈)
            if pushes == a.max_tries:
                rec.update(result='fail', reason=f"{a.max_tries}회 밀어도 δ {res['delta_deg']}°"); break
            plan = None
            for st in sorted({a.stroke, 0.07, 0.05}, reverse=True):   # v0.9: 9 cm 끝이 IK 밖이면 짧게(auto_1211_113821 오프라인 재계산: 0.07·0.05 OK)
                if st > a.stroke: continue
                pa.stroke = st
                plan = rp.plan_push(res['center'][0], res['center'][1], res['yaw'], res['length'], res['width'], pa)
                if plan['ok']: break
            pa.stroke = a.stroke
            t['stroke'] = st if plan and plan['ok'] else None
            t['plan'] = {kk: plan.get(kk) for kk in ('ok', 'reasons', 'end', 'phi', 'contact', 'push_dir', 'delta_deg')}
            if not plan['ok']:
                rec.update(result='fail', reason=f"계획 불가: {plan['reasons'][:2]}"); break
            traj = np.vstack([np.array(op.PERCEIVE)[None], rp.densify(op.PERCEIVE, plan['waypoints'] + [op.PERCEIVE])])
            bad = rp.check_traj(traj, pa.z_min + pa.tip_offset)
            if bad:
                rec.update(result='fail', reason=f'궤적 거부: {bad[0]}'); break
            print(f"  밀기 {pushes + 1}: {'바깥 밀기' if plan.get('kind') == 'push_out' else '당기기'} 끝{plan['end']:+d} 길이 {t['stroke']*100:.0f} cm 접촉 {plan['contact']} "
                  f"손가락 끝 {plan.get('z_tip', 0) * 100:.1f} cm 방향 {plan['push_dir']} ({len(traj) * a.dt:.1f} s)")
            if a.dry:
                rec.update(result='dry', reason='계획까지만'); break
            t['arm_result'] = run_traj(node, traj, a.dt)
            t['sent'] = True
            pushes += 1
        else:
            rec.update(result='fail', reason='인식 횟수 상한')
    except (RuntimeError, KeyboardInterrupt) as e:
        rec.update(result='aborted', reason=str(e) or 'Ctrl+C')
    finally:
        rec['end'] = datetime.datetime.now().isoformat(timespec='seconds')
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join(a.out, 'reorient_auto.jsonl'), 'a') as f:
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')        # 실패·중단도 기록(분모 포함)
        print(f"\n[{run_id}] 결과 {rec.get('result')} — {rec.get('reason')}")
        op.close_node(node)
    return rec.get('result')


if __name__ == '__main__':
    sys.exit(0 if main() in ('success', 'skip') else 1)  # mission_fsm: 0 = 잡을 수 있는 방향(또는 세운 물체)
