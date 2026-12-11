#!/usr/bin/env python3
"""reorient_push.py : 가로로 누운 물체를 IK 밀기로 돌려 "세로 누움"(긴 축이 로봇 방향)으로 만든다.

왜: 관절 4개 팔은 손목 회전이 없어서 그리퍼 닫는 방향이 joint1 방향(반지름 방향)에 묶여 있다.
    누운 물체의 긴 축이 반지름 방향과 직각(가로)이면 폭을 잡을 수 없다. 벽 옆 물체는 몸체를 돌려 접근할 수도 없다.
방법(스크립트 알고리즘, VLA 아님):
  1) 입력: 물체 중심 (x, y), 긴 축 각도 yaw, 길이 L, 폭 W  [m, rad, base_footprint 기준] ← 3D 비전
  2) 어긋남 δ = 긴 축과 반지름 방향 사이 각(0~90°). δ < --min-deg 이면 밀지 않음
  3) 물체 한쪽 끝(중심 ± 0.4L)의 "로봇 쪽 옆면"에 닫은 그리퍼를 내리고, 반지름 바깥쪽으로 stroke만큼 직선으로 민다
     → 그 끝이 멀어지면서 긴 축이 반지름 방향으로 돈다. 로봇 쪽에서만 닿으므로 벽 옆에서도 가능
     (--mode pull: 먼 쪽 옆면에서 로봇 쪽으로 끌기. 물체 뒤가 비어 있을 때만)
  4) 들어 올림 → 시작 자세 복귀 → (FSM) 다시 인식해서 δ 확인, 최대 2회 → VLA 접근(lying 명령문)
IK: OpenMANIPULATOR-X 해석해(팔꿈치 위), 그리퍼 끝 기울기 Φ = q2+q3+q4 를 경로 전체에서 하나로 고정.
    FK는 adapter.py v0.2와 같은 URDF 값. 왕복 오차 시험 포함.
검사(하나라도 걸리면 전송 없이 거부, 사유 기록): IK 해 없음 / URDF 관절 한계(여유 0.03) / 끝 높이 < --z-min /
    웨이포인트 사이 관절 이동 > 0.05 rad(보간으로 맞춤) / 밀기 끝점 반지름 > --max-reach

❗확인 필요(실물 전):
  - 관절 기준: IK 출력은 URDF(ROS 드라이버) 기준. logicat `--robot team` 기준과 다를 수 있음 → ROS 경로로만 전송
  - pa24 OpenCR가 usb_to_dxl 펌웨어면 ROS 전송 불가(핸드오프 작업 6)
  - 밀기 높이·stroke·여유는 물체(말차/초코 팩)로 공중 시험(--z-offset 0.05) 후 정함. 정하면 값 고정(결과 본 뒤 변경 금지)

예)
  python reorient_push.py --selftest
  python reorient_push.py --obj 0.20 0.00 1.571 --len 0.10 --width 0.055            # 계획·검사만(전송 없음)
  python reorient_push.py --obj 0.20 0.00 1.571 --send --z-offset 0.05              # ROS, 5 cm 위 공중 시험
실행 환경: 노트북 Python 3.12 + numpy (전송 시 ROS 2 Lyrical source). GPU 불필요.
"""
import argparse
import datetime
import json
import os
import time

import numpy as np

PUSH_VER = 'v0.9'   # v0.9: 당기기 끔(--allow-pull로 켬), 바깥 밀기만. v0.8: v0.8: 당기기 높이 3 cm, 먼 곳 처짐 보정(바닥 긁음 수정). v0.7: v0.7: 미는 점 0.45L → 0.35L(끝에서 약 2 cm 안쪽; auto_1208_083328에서 0.45L은 끝에서 3 mm라 인식 오차로 빈 곳을 당김). v0.6: v0.6: 끝을 긴 축 수직으로 밀기(회전 방향 맞춤, 버그 수정), stroke 0.09, 끝 0.45L. v0.5: v0.5: 관절 한계를 develop URDF(PR #40)로. v0.4: v0.4: 높이를 손가락 끝 기준으로(--tip-offset 0.022, 12/8 실측 push_1208_055034: 계획 4.0 → 실제 1.8 cm)
ARM = ['joint1', 'joint2', 'joint3', 'joint4']
GRIP = 'gripper_left_joint'
GRIP_CLOSE = -0.001
M = 0.03
LIM = np.array([(-2.827 + M, 2.827 - M), (-2.100 + M, 1.571 - M),          # develop model/waffle.urdf(PR #40, 12/8)
                (-1.830 + M, 1.550 - M), (-1.530 + M, 2.180 - M)])
J1_XY = np.array([-0.080, 0.0])      # joint1 축 위치(base_footprint)
J2_Z = 0.118 + 0.0595                 # joint2 높이
L1 = float(np.hypot(0.024, 0.128)); ALPHA = float(np.arctan2(0.024, 0.128))
L2, L3 = 0.124, 0.126
MAX_DQ = 0.05
TIP_OFFSET = [0.022]                  # send_ros 표시용(main에서 덮어씀)                         # 웨이포인트 사이 최대 관절 이동(rad)


# ---------- FK / IK ----------
def _ry(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def fk(q):
    p = np.array([-0.092 + 0.012, 0.0, 0.010 + 0.091 + 0.017])
    R = _rz(q[0])
    p = p + R @ [0, 0, 0.0595]; R = R @ _ry(q[1])
    p = p + R @ [0.024, 0, 0.128]; R = R @ _ry(q[2])
    p = p + R @ [0.124, 0, 0]; R = R @ _ry(q[3])
    return p + R @ [0.126, 0, 0]


def ik(p, phi):
    """p=[x,y,z] 그리퍼 끝, phi=끝 기울기(0 수평, +π/2 아래) → q[4] 또는 None (팔꿈치 위 해)."""
    d = np.asarray(p[:2]) - J1_XY
    q1 = float(np.arctan2(d[1], d[0]))
    r, z = float(np.hypot(*d)), float(p[2])
    wr, wz = r - L3 * np.cos(phi), z + L3 * np.sin(phi) - J2_Z       # joint4 위치(joint2 기준)
    D2 = wr * wr + wz * wz
    c = (D2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c) > 1:
        return None
    best = None
    for sgn in (+1, -1):
        g = sgn * np.arccos(c)                                       # 링크 A와 B 사이 각
        thA = np.arctan2(wz, wr) - np.arctan2(L2 * np.sin(g), L1 + L2 * np.cos(g))
        thB = thA + g
        q2 = np.pi / 2 - ALPHA - thA
        q3 = -thB - q2
        q4 = phi - q2 - q3
        q = np.array([q1, q2, q3, q4])
        q = (q + np.pi) % (2 * np.pi) - np.pi
        if np.linalg.norm(fk(q) - p) > 1e-4:
            continue
        if best is None or thA > np.arctan2(*(fk_elbow(best)[::-1])):  # 팔꿈치가 더 높은 해
            best = q
    return best


def fk_elbow(q):
    """joint3 위치의 (r, z) — 팔꿈치 위/아래 고르기용"""
    a = np.pi / 2 - ALPHA - q[1]
    return np.array([L1 * np.cos(a), L1 * np.sin(a)])


def in_lim(q):
    return bool(np.all(q >= LIM[:, 0]) and np.all(q <= LIM[:, 1]))


# ---------- 계획 ----------
def plan_push(cx, cy, yaw, length, width, a):
    """반환: dict(need, ok, reasons, delta_deg, waypoints(joint), tips, phi, ...)"""
    c = np.array([cx, cy])
    rhat = (c - J1_XY) / np.linalg.norm(c - J1_XY)
    u = np.array([np.cos(yaw), np.sin(yaw)])
    delta = float(np.degrees(np.arccos(min(1.0, abs(u @ rhat)))))       # 0=세로(잡기 가능), 90=가로
    out = dict(ver=PUSH_VER, obj=[cx, cy, yaw, length, width], delta_deg=round(delta, 1), mode=a.mode,
               need=delta >= a.min_deg, ok=False, reasons=[])
    if not out['need']:
        out['ok'] = True
        return out
    side = -1 if a.mode == 'push' else +1                               # push: 로봇 쪽 옆면에서 바깥으로
    cands = []
    # v0.6: 끝을 긴 축의 수직 방향으로 밀어 회전(가장 효율적인 돌림힘). 회전 방향은 긴 축을 반지름 방향으로 맞추는 가장 짧은 쪽.
    # 12/8 auto_1208_080806: v0.5는 반지름 방향으로 가까운 끝을 밀어 반대로 돌았음(δ 55→84°).
    # 끝 s(±1), 미는 방향 F = k·n (n = 긴 축 수직, k = ±1) → 돌림힘 부호 = s·k. 필요한 부호 want → (s, k) = (+1, want) 또는 (-1, -want)
    th_r = np.arctan2(rhat[1], rhat[0])
    d = (yaw - th_r + np.pi / 2) % np.pi - np.pi / 2
    want = -1 if d > 0 else 1
    nvec = np.array([-u[1], u[0]])
    for sgn in (+1, -1):
        k = want * sgn
        e = c + sgn * u * (a.end_frac * length)
        F = k * nvec
        p0 = e - F * (width / 2 + a.clear)                               # 미는 쪽 반대편 옆면 앞에 내림
        p1 = p0 + F * a.stroke
        cands.append((max(np.linalg.norm(p0 - J1_XY), np.linalg.norm(p1 - J1_XY)), sgn, p0, p1, float(F @ rhat)))
    # 둘 다 같은 방향으로 돌림. 바깥으로 미는 쪽(손가락이 로봇 쪽 빈 바닥에 내림 → 벽 옆에서도 가능)을 먼저,
    # 안 닿으면(IK·반지름) 로봇 쪽으로 당기는 쪽(손가락이 물체 너머에 내림 → 뒤가 비어 있어야 함)
    cands.sort(key=lambda t: (t[4] <= 0 if a.mode == 'push' else t[4] > 0, t[0]))
    if not getattr(a, 'allow_pull', False):
        # v0.9: 당기기 끔. 물체 너머에서 내려가면 기울어진 그리퍼가 물체 위를 긁음(auto_1209_001436) → 바깥 밀기만
        cands = [t for t in cands if t[4] > 0]
        if not cands:
            out['reasons'].append('바깥 밀기 방향 없음')
            return out
    for reach, s, p0, p1, fr in cands:
        # v0.8: 당기기(로봇 쪽으로)는 팔을 뻗은 자세에서 시작해 손가락이 처짐 → 바닥 긁음(auto_1209_000330) → 높게
        z_tip = a.z_push if fr > 0 else a.z_pull
        z_tip = min(a.z_cap, z_tip + a.sag_per_m * max(0.0, reach - 0.34))   # 멀리 뻗을수록 처짐 보정(팩 높이 3.7 cm 넘지 않게 상한)
        zp = z_tip + a.tip_offset + a.z_offset        # FK 점(end_effector) 높이 = 손가락 끝 높이 + 차이
        zh = max(a.z_hover, zp + 0.04)
        if reach > a.max_reach:
            out['reasons'].append(f'끝{s:+d} 밀기 끝 반지름 {reach:.3f} > {a.max_reach}(물체가 멀어짐 → 몸체를 앞으로)')
            continue
        seg = [np.r_[p0, zh], np.r_[p0, zp], np.r_[p1, zp], np.r_[p1, zh]]
        n_push = max(2, int(np.ceil(a.stroke / 0.005)))                 # 5 mm 간격 직선 보간
        tips = [seg[0]] + [seg[0] + (seg[1] - seg[0]) * k / 6 for k in range(1, 7)] \
            + [seg[1] + (seg[2] - seg[1]) * k / n_push for k in range(1, n_push + 1)] \
            + [seg[2] + (seg[3] - seg[2]) * k / 6 for k in range(1, 7)]
        for phi in np.arange(a.phi_max, a.phi_min - 1e-9, -0.05):        # 아래로 많이 숙인 기울기부터
            qs = [ik(t, phi) for t in tips]
            if any(q is None or not in_lim(q) for q in qs):
                continue
            if min(t[2] for t in tips) - a.tip_offset < a.z_min:
                continue
            qs = np.array(qs)
            if np.abs(np.diff(qs, axis=0)).max() > 0.3:                  # 해가 갈라짐(뒤집힘) 방지
                continue
            out.update(ok=True, end=int(s), phi=round(float(phi), 3), kind='push_out' if fr > 0 else 'pull_in',
                       z_tip=round(float(z_tip), 3), tips=np.round(tips, 4).tolist(),
                       waypoints=qs.round(4).tolist(), contact=np.round(seg[1], 4).tolist(),
                       push_dir=np.round((p1 - p0) / np.linalg.norm(p1 - p0), 3).tolist())
            out['reasons'] = []
            return out
        out['reasons'].append(f'끝{s:+d} IK 해 없음/한계 밖(phi {a.phi_min}~{a.phi_max})')
    return out


def densify(q_from, waypoints):
    """시작 자세 → 웨이포인트를 MAX_DQ 이하 간격으로 보간"""
    pts, prev = [], np.asarray(q_from, float)
    for q in np.asarray(waypoints, float):
        n = max(1, int(np.ceil(np.abs(q - prev).max() / MAX_DQ)))
        pts += [prev + (q - prev) * k / n for k in range(1, n + 1)]
        prev = q
    return np.array(pts)


def check_traj(traj, z_min):
    reasons = []
    for t, q in enumerate(traj):
        if not in_lim(q):
            reasons.append(f't{t} 관절 한계 밖 {np.round(q, 3).tolist()}')
        if fk(q)[2] < z_min:
            reasons.append(f't{t} FK 높이 {fk(q)[2]:.3f} < {z_min}(손가락 끝 한계 + tip_offset)')
    if len(traj) > 1 and np.abs(np.diff(traj, axis=0)).max() > MAX_DQ + 1e-6:
        reasons.append('보간 간격 초과')
    return reasons


# ---------- 전송(ROS, 선택) ----------
def send_ros(traj, dt, grip_close, pause_idx=None):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint

    def go(node, client, names, pts, step):
        g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = names
        for k, p in enumerate(pts, 1):
            pt = JointTrajectoryPoint(); pt.positions = [float(v) for v in p]
            t = k * step; pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            g.trajectory.points.append(pt)
        f = client.send_goal_async(g); rclpy.spin_until_future_complete(node, f, timeout_sec=5)
        gh = f.result()
        if gh is None or not gh.accepted:
            raise RuntimeError('goal 거부/응답 없음')
        try:
            rf = gh.get_result_async(); rclpy.spin_until_future_complete(node, rf, timeout_sec=len(pts) * step + 10)
            if rf.result() is None:
                raise RuntimeError('goal 시간 초과')
        except BaseException:                      # Ctrl+C·시간 초과 → 팔 멈춤(goal 취소)
            cf = gh.cancel_goal_async(); rclpy.spin_until_future_complete(node, cf, timeout_sec=2)
            raise
        return rf.result().result.error_code

    rclpy.init(); node = Node('reorient_push')
    try:
        arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        grip = ActionClient(node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        for c in (arm, grip):
            if not c.wait_for_server(timeout_sec=10):
                raise RuntimeError('액션 서버 없음')
        go(node, arm, ARM, [traj[0]], 3.0)        # 현재 자세 → 시작 자세(3 s, 급동작 방지)
        if grip_close:
            go(node, grip, [GRIP], [[GRIP_CLOSE]], 1.0)
        if pause_idx is None:
            return go(node, arm, ARM, traj, dt)
        go(node, arm, ARM, traj[:pause_idx + 1], dt)
        z = fk(traj[pause_idx])[2]
        input(f'접촉 자세에서 멈춤. FK 점 높이 {z * 100:.1f} cm → 손가락 끝 예상 {(z - TIP_OFFSET[0]) * 100:.1f} cm. 자로 재고 엔터 ')
        return go(node, arm, ARM, traj[pause_idx + 1:], dt)
    finally:
        node.destroy_node(); rclpy.shutdown()


# ---------- 자체 시험 ----------
def selftest(a):
    rng = np.random.default_rng(0)
    errs, n = [], 0
    for _ in range(2000):
        q = np.array([rng.uniform(*LIM[i]) for i in range(4)])
        p = fk(q); phi = q[1] + q[2] + q[3]
        s = ik(p, phi)
        if s is not None:
            n += 1; errs.append(np.linalg.norm(fk(s) - p))
    print(f'IK 왕복: 해 {n}/2000, 최대 위치 오차 {max(errs) * 1000:.3f} mm')
    for obj in [(0.20, 0.00, np.pi / 2), (0.22, 0.06, 1.2), (0.20, 0.00, 0.1), (0.30, 0.10, np.pi / 2)]:
        r = plan_push(*obj, 0.10, 0.055, a)
        print(f'obj {np.round(obj, 2).tolist()}: δ {r["delta_deg"]}°, 밀기 필요 {r["need"]}, ok {r["ok"]}',
              f'phi {r.get("phi")} 접촉 {r.get("contact")} 방향 {r.get("push_dir")}' if r.get('waypoints') else r['reasons'][:2])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--obj', type=float, nargs=3, metavar=('X', 'Y', 'YAW'), help='물체 중심·긴 축 각도(base_footprint)')
    ap.add_argument('--len', type=float, default=0.10, help='물체 길이 m')
    ap.add_argument('--width', type=float, default=0.055, help='물체 폭(누운 상태 옆면까지) m')
    ap.add_argument('--mode', choices=['push', 'pull'], default='push')
    ap.add_argument('--min-deg', type=float, default=30, help='이 각도 미만이면 밀지 않음')
    ap.add_argument('--stroke', type=float, default=0.09)
    ap.add_argument('--end-frac', type=float, default=0.35, help='중심에서 미는 점까지 = end_frac × 길이')
    ap.add_argument('--clear', type=float, default=0.015, help='옆면과 그리퍼 끝 사이 여유(내릴 때)')
    ap.add_argument('--z-push', type=float, default=0.020, help='밀 때 손가락 끝 높이 m(바닥 기준)')
    ap.add_argument('--tip-offset', type=float, default=0.022, help='FK 점이 손가락 끝보다 높은 양 m(12/8 실측)')
    ap.add_argument('--z-pull', type=float, default=0.027, help='당길 때 손가락 끝 높이 m(밀 때보다 높게)')
    ap.add_argument('--z-cap', type=float, default=0.030, help='손가락 끝 높이 상한 m')
    ap.add_argument('--sag-per-m', type=float, default=0.10, help='joint1 축에서 반지름 0.34 m 넘는 만큼 × 이 값 높이 더함')
    ap.add_argument('--z-hover', type=float, default=0.12)
    ap.add_argument('--z-min', type=float, default=0.010, help='손가락 끝 최저 높이 m')
    ap.add_argument('--z-offset', type=float, default=0.0, help='공중 시험용 높이 더하기(예 0.05)')
    ap.add_argument('--max-reach', type=float, default=0.37, help='joint1 축 기준 반지름 한계')
    ap.add_argument('--phi-max', type=float, default=1.45)
    ap.add_argument('--phi-min', type=float, default=0.30)
    ap.add_argument('--start', type=float, nargs=4, default=[0.0153, 0.198, -0.5495, 0.8539],
                    help='시작·복귀 자세(ROS 기준). 기본 = autobot_poses.yaml ready. '
                         'v3 teleop 시작 자세(0 -0.446 -1.072 1.985)는 joint3가 URDF 한계 밖이라 거부됨')
    ap.add_argument('--dt', type=float, default=0.10, help='보간 점 간격 s(0.05 rad/0.1 s = 0.5 rad/s)')
    ap.add_argument('--send', action='store_true')
    ap.add_argument('--pause-at-contact', action='store_true', help='접촉 자세에서 멈추고 엔터 기다림(높이 재기)')
    ap.add_argument('--mode-eval', default='practice', choices=['practice', 'eval_unit', 'eval_full'])
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/push_runs'))
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return selftest(a)
    if not a.obj:
        ap.error('--obj X Y YAW 필요')

    TIP_OFFSET[0] = a.tip_offset
    run_id = f"push_{datetime.datetime.now():%m%d_%H%M%S}"
    plan = plan_push(*a.obj, a.len, a.width, a)
    rec = dict(run_id=run_id, time=datetime.datetime.now().isoformat(timespec='seconds'), mode=a.mode_eval,
               env='real' if a.send else 'plan_only', input_source='cli --obj', args=vars(a), plan=plan, sent=False)
    print(f'[{run_id}] δ {plan["delta_deg"]}°  밀기 필요 {plan["need"]}  계획 ok {plan["ok"]}', plan['reasons'][:2])
    if plan['need'] and plan['ok']:
        traj = np.vstack([np.array(a.start)[None], densify(a.start, plan['waypoints'] + [a.start])])
        reasons = check_traj(traj, a.z_min + a.tip_offset)
        rec.update(n_points=len(traj), duration_s=round(len(traj) * a.dt, 1), traj_reasons=reasons[:10])
        print(f'  끝{plan["end"]:+d} phi {plan["phi"]} 접촉 {plan["contact"]} 밀기 방향 {plan["push_dir"]} '
              f'점 {len(traj)}개 {len(traj) * a.dt:.1f} s', '검사 통과' if not reasons else f'거부: {reasons[0]}')
        if a.send and not reasons:
            input('물체·주변 확인 후 엔터 (중단 Ctrl+C) ')
            try:
                pidx = None
                if a.pause_at_contact:
                    pidx = int(np.argmin([np.linalg.norm(fk(q) - np.array(plan['contact'])) for q in traj]))
                rec['arm_result'] = send_ros(traj, a.dt, grip_close=True, pause_idx=pidx); rec['sent'] = True
                if a.pause_at_contact:
                    v = input('잰 손가락 끝 높이 cm(모르면 엔터): ').strip()
                    rec['measured_tip_cm'] = float(v) if v else None
            except (RuntimeError, KeyboardInterrupt) as e:
                rec['error'] = str(e) or 'Ctrl+C'
            ans = ''
            while ans not in ('y', 'n', 'u'):
                ans = input('세로로 돌아갔나? (y/n/u=미확인): ').strip().lower()
            rec['result'] = {'y': 'success', 'n': 'fail', 'u': 'unknown'}[ans]
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'push_runs.jsonl'), 'a') as f:
        f.write(json.dumps(rec, ensure_ascii=False) + '\n')


if __name__ == '__main__':
    main()
