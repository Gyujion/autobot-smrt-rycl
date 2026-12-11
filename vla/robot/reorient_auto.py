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

AUTO_VER = 'v1.8'   # v1.8: (사용자 요청 16:39) 걸고 후진 전에 팔로 캔을 범퍼까지 당겨 붙이고, 손끝으로 캔을 범퍼에 눌러 지지한 채 몸체 후진 — 캔이 제멋대로 굴러가지 않음. 손끝 끝점이 IK 밖이면 1 cm씩 덜 당김. v1.7: 걸고 후진 뒤 캔이 범퍼까지 굴러와 손가락에 가려짐(12/11 auto_1211_163430: 실제 90° 그대로인데 가림·케이블로 축 16~27°·높이 10.9 cm '세움' 오인식 → skip, VLA x 0.117에서 빈손) → 손 올린 뒤 몸체만 더 후진(--after-back, 캔은 안 따라옴)해 캔을 인식 거리 x 0.21로, 당기기·옮기기 뒤 '세움'은 가림 의심으로 옆에서 다시 봄, 출력 문구(걸고 같이 후진) 수정. v1.6: 걸어 당기기(hook)는 팔을 캔 너머에 내린 채 몸체를 뒤로(--drag, 사용자 요청: 팔로 끌면서 로봇도 같이 후진) — 팔 행정 10 cm 제한 없이 벽에서 필요한 만큼(--wall-need) 떨어뜨림. 꼭대기 굴리기는 몸체가 같이 물러나면 손끝이 캔에서 빠지므로(굴림은 중심이 손끝의 절반만 옴) 팔만 씀. v1.5: 당기기 계획에 손목 D435 몸체~벽 충돌 검사(12/11 auto_1211_162353: 손목이 거의 수직(phi 1.35)이면 카메라가 손끝보다 4.6 cm 벽 쪽 → 벽에 부딪힘), 꼭대기 굴리기 접촉 = 캔 꼭대기 중심(너머 0.8 cm는 캔을 벽 쪽으로 눌렀음), 당긴 뒤 다시 보고 실제로 온 만큼만 후진(안 오면 더 눌러 1회 더), 도달 밖이면 앞으로 다가감. v1.4: object_pose v0.11 벽 빼기, 카메라 벽 선분도 장애물·틈 계산에 넣음(라이다가 못 보는 판 대비), 인식 출력에 벽 거리. v1.3: 캔 벽 앞 — ㄱ자 경로가 라이다 장애물(벽)에 막히면 팔로 캔을 로봇 쪽으로 당기고(뒤에 틈 있으면 너머에서 걸어 당김, 없으면 위를 눌러 굴림) 몸체를 뒤로 물린 뒤 다시 인식(최대 --max-pulls). ㄱ자 경로는 footprint를 라이다 점으로 쓸어 검사, 몸체 후진 지원. v1.2: --strategy base(캔 기본) — 둥근 물체는 밀면 굴러감(12/11 auto_1211_154248·154602: 3회 밀어 δ 84→80°, 회전 0~7°, 매번 6~7 cm 굴러감) → 물체 대신 몸체를 긴 축 끝으로 옮겨(/cmd_vel·/odom, 직선 또는 ㄱ자 경로) 축 방향에서 바라봄. v1.1: 몸체 이동 검사는 직진 1 cm 넘을 때만(회전만 하면 물체 거리가 늘 수 있음), object_pose v0.10. v1.0: v1.0: object_pose v0.9(범퍼 앞만·가림 덩어리 합침·누움=높이), 부분 인식이면 joint1 ±0.3 rad로 옆에서 다시 봄. v0.9: v0.9: 밀기 계획이 IK 밖이면 미는 길이 9 → 7 → 5 cm로 줄여 다시 계획. v0.8: v0.8: 밀기 사이 다가가기 목표 x 0.21(0.17은 그리퍼 가림), 성공 뒤 VLA용 x 0.18로 다가가고 끝(재인식 안 함), 밀고 난 뒤 '세움'은 가림 의심으로 성공 처리 안 함, --category 기록. v0.7: v0.7: 몸체 다가가기 — 물체가 밀려 멀어지면(또는 끝나고 VLA 범위 밖이면) /cmd_vel로 회전·직진해 물체 중심을 --base-target x에 맞춘 뒤 다시 인식(밀기 횟수에 안 셈). 12/11: 한 번 밀기 30~36°·3.5~4.9 cm 이동, 두 번째가 도달 거리 밖. v0.6: v0.6: 바깥 밀기만. v0.5: v0.5: 당기기 높이·처짐 보정 인자, 밀기 종류 출력. v0.4: v0.4: end_frac 0.35. v0.3: v0.3: 판정 이유 출력, stroke·end_frac 인자. v0.2: v0.2: 컬러 저장, 종료 segfault 수정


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
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    node.scan = None
    node.create_subscription(LaserScan, '/scan', lambda m: setattr(node, 'scan', (m, time.time())), qos_profile_sensor_data)


# ---------- 라이다 장애물 검사(v1.3) ----------
FOOT = (0.08, -0.21, 0.16)
BUMPER_X = 0.069                      # m: 실제 범퍼 앞면(object_pose X_MIN 주석)            # footprint 앞 x, 뒤 x, 반폭(develop nav2_params.yaml local costmap footprint)


def scan_points(node, max_r=1.0):
    """/scan → base_footprint (x, y) 점들(mission_fsm.obstacle_points 와 같은 변환: base_scan 2.1 cm 뒤, 회전 없음).
    지금 footprint 안의 점(몸체 반사)은 뺌. 라이다 높이 약 0.13 m → 누운 캔(5.5 cm)은 안 보이고 벽·상자만 보임."""
    t0 = time.time()
    while getattr(node, 'scan', None) is None or time.time() - node.scan[1] > 1.0:
        if time.time() - t0 > 3: raise RuntimeError('/scan 없음(장애물 검사 불가)')
        time.sleep(0.05)
    s = node.scan[0]
    pts = []
    for i, rng in enumerate(s.ranges):
        if s.range_min < rng < min(s.range_max, max_r):
            ang = s.angle_min + i * s.angle_increment
            pts.append((rng * math.cos(ang) - 0.021, rng * math.sin(ang)))
    P = np.array(pts).reshape(-1, 2)
    inside = (P[:, 0] < FOOT[0]) & (P[:, 0] > FOOT[1]) & (np.abs(P[:, 1]) < FOOT[2])
    return P[~inside]


def _hits(P, x, y, h, pad):
    """pose (x, y, h) 의 footprint(+pad)에 들어오는 점 수. P = (N, 3) [x, y, 반지름]"""
    if len(P) == 0:
        return 0
    c, s_ = math.cos(h), math.sin(h)
    dx, dy = P[:, 0] - x, P[:, 1] - y
    lx, ly = c * dx + s_ * dy, -s_ * dx + c * dy
    r = P[:, 2] + pad
    return int(((lx < FOOT[0] + r) & (lx > FOOT[1] - r) & (np.abs(ly) < FOOT[2] + r)).sum())


def sweep_check(P, legs, pad=0.02):
    """지금 자리(0, 0, 0)에서 legs [(회전, 직진)…] 대로 갈 때 footprint 가 쓸고 가는 곳에 점이 있나.
    반환: 막힌 곳 설명 또는 ''(통과). 회전 5°, 직진 2 cm 간격."""
    x = y = h = 0.0
    for k, (turn, dist) in enumerate(legs):
        n = max(1, int(abs(turn) / math.radians(5)))
        for i in range(1, n + 1):
            if _hits(P, x, y, h + turn * i / n, pad):
                return f'구간 {k + 1} 회전 중 {math.degrees(turn * i / n):+.0f}°'
        h += turn
        n = max(1, int(abs(dist) / 0.02))
        for i in range(1, n + 1):
            d = dist * i / n
            if _hits(P, x + d * math.cos(h), y + d * math.sin(h), h, pad):
                return f'구간 {k + 1} 직진 중 {d:+.2f} m'
        x, y = x + dist * math.cos(h), y + dist * math.sin(h)
    return ''


def wall_points(res, extend=0.30):
    """카메라가 찾은 벽(object_pose v0.11 res['wall']) 선분을 양쪽으로 extend 늘려 1 cm 간격 점. 라이다가 못 보는 벽
    (투명·광택 판, 12/11 파란 아크릴 판)도 장애물로 넣기 위함"""
    w = res.get('wall')
    if not w:
        return np.zeros((0, 2))
    e0, e1 = np.array(w['ends'])
    u = (e1 - e0) / max(np.linalg.norm(e1 - e0), 1e-6)
    L = np.linalg.norm(e1 - e0) + 2 * extend
    return np.array([e0 - u * extend + u * t for t in np.arange(0, L, 0.01)])


def obstacles(node, res, lidar=True):
    """라이다 점 + 카메라 벽 점(반지름 0) + 캔(물체 중심, 반지름 = 높이/2). (N, 3)"""
    P = np.vstack([scan_points(node) if lidar else np.zeros((0, 2)), wall_points(res)])
    P = np.c_[P, np.zeros(len(P))]
    r = res['height'] / 2
    return np.vstack([P, [[res['center'][0], res['center'][1], r]]])


def wall_gap(node, res, lateral=0.08, lidar=True):
    """로봇→물체 방향으로 물체 너머 벽까지 틈(m, 물체 바깥 면 기준): 라이다 점·카메라 벽 점 중 가까운 것. 없으면 None"""
    c = np.array(res['center']); rhat = (c - rp.J1_XY) / np.linalg.norm(c - rp.J1_XY)
    P = np.vstack([scan_points(node) if lidar else np.zeros((0, 2)), wall_points(res)])
    if len(P) == 0:
        return None
    d = P - c
    t = d @ rhat; lat = np.abs(d[:, 0] * rhat[1] - d[:, 1] * rhat[0])
    m = (t > 0) & (lat < lateral)
    return round(max(0.0, float(t[m].min() - res['height'] / 2)), 3) if m.any() else None


CAM_BOX = [(x, y, z) for x in (-0.065, -0.0175, 0.03) for y in (-0.0125, 0.0125) for z in (-0.025, 0.0)]  # color_optical 기준 D435 몸체(90×25×25 mm) 표본


def wrist_hits_body(q):
    """joint4(손목) 위치가 로봇 몸체 앞 위 모서리 안(x < 0.085 그리고 z < 0.16)이면 True — 캔을 범퍼까지 당길 때 손목이
    몸체에 닿지 않게(몸체 높이는 확인 필요, 보수적으로 잡음)"""
    M = (op._T((0, 0, 0.010)) @ op._T((-0.092, 0, 0.091)) @ op._T((0.012, 0, 0.017), op._rz(q[0])) @ op._T((0, 0, 0.0595), op._ry(q[1]))
         @ op._T((0.024, 0, 0.128), op._ry(q[2])) @ op._T((0.124, 0, 0), op._ry(q[3])))
    w = M[:3, 3]
    return bool(w[0] < 0.085 and w[2] < 0.16)


def cam_wall_clear(q, wall):
    """손목 D435 몸체 표본점이 카메라 벽면(res['wall'])에서 떨어진 최소 거리(m, 음수 = 벽 너머). 벽 없으면 +inf"""
    if not wall:
        return float('inf')
    T = op.cam_pose(q)
    pts = (T[:3, :3] @ np.array(CAM_BOX).T).T + T[:3, 3]
    return float(-((pts[:, :2] - np.array(wall['m'])) @ np.array(wall['n'])).max())


def plan_pull_can(res, a, gap, _cut=0.0):
    """누운 캔을 로봇 쪽(반지름 방향 −)으로 당기는 팔 궤적. gap(캔 바깥 면 ~ 벽, m)이 a.hook_gap 이상이면 캔 너머에 손끝을 내려
    걸어 당김(캔이 손끝 따라 굴러옴, 손끝 높이 = 반지름 + 0.5 cm: 힘이 캔 중심 위에서 아래·안쪽을 향해 타고 넘지 않음),
    작으면 캔 꼭대기 바로 너머를 3 mm 눌러 끌어 굴림(중심은 손끝의 약 절반만 옴). 반환 dict(ok, kind, waypoints, …)"""
    c = np.array(res['center']); r = res['height'] / 2
    rhat = (c - rp.J1_XY) / np.linalg.norm(c - rp.J1_XY)
    hook = gap is None or gap >= a.hook_gap
    if hook:
        p0 = c + rhat * (r + 0.015); z_tip = r + 0.005
        c_end_min = FOOT[0] + r + 0.02                        # 캔 중심이 범퍼 앞 2 cm 까지만
        stroke = min(a.pull_stroke, float((c - rp.J1_XY) @ rhat - (np.array([c_end_min, 0]) - rp.J1_XY) @ rhat))
    else:
        p0 = c.copy(); z_tip = 2 * r - a.press              # v1.5: 꼭대기 중심(너머를 누르면 벽 쪽으로 밀림)
        stroke = a.pull_stroke
    drag = hook and getattr(a, 'drag', False)                # v1.6: 팔은 내려 걸기만, 끄는 건 몸체 후진
    out = dict(kind='hook_drag' if drag else ('hook' if hook else 'top'), gap=gap, stroke=round(float(stroke), 3),
               ok=False, reasons=[])
    if drag:
        # v1.8: 캔 중심이 범퍼 앞(+반지름 + 3 mm)에 올 때까지 당기고, 손끝은 캔 바깥 면 + 8 mm(누르며 지지)에서 멈춤
        t_pin = float((c[0] - (BUMPER_X + r + 0.003)) / max(rhat[0], 0.3))   # 실제 범퍼 앞면(footprint 0.08보다 안쪽)
        stroke = max(0.0, t_pin + 0.007 - _cut)
        out['stroke'] = round(stroke, 3)
    elif stroke < 0.03:
        out['reasons'].append(f'당길 거리 {stroke:.3f} m < 0.03(캔이 이미 범퍼 가까이)')
        return out
    p1 = p0 - rhat * stroke
    zp = z_tip + a.tip_offset
    zh = max(0.12, zp + 0.05)
    seg = [np.r_[p0, zh], np.r_[p0, zp], np.r_[p1, zp], np.r_[p1, zh]]
    n = max(2, int(np.ceil(stroke / 0.005)))
    tips = [seg[0]] + [seg[0] + (seg[1] - seg[0]) * k / 6 for k in range(1, 7)] \
        + [seg[1] + (seg[2] - seg[1]) * k / n for k in range(1, n + 1)] \
        + [seg[2] + (seg[3] - seg[2]) * k / 6 for k in range(1, 7)]
    if drag:
        tips = tips[:7 + n]                                   # 내려가기 + 범퍼까지 당기기(올리기는 따로)
    if np.linalg.norm(p0 - rp.J1_XY) > 0.37:
        out['reasons'].append(f'손끝 시작 반지름 {np.linalg.norm(p0 - rp.J1_XY):.3f} > 0.37(몸체를 앞으로)')
        return out
    wall = res.get('wall')
    worst = None
    for phi in np.arange(1.45, 0.30 - 1e-9, -0.05):                 # 가장 수직에 가깝게(그리퍼 몸이 캔 위를 긁지 않게)
        qs = [rp.ik(t, phi) for t in tips]
        if any(q is None or not rp.in_lim(q) for q in qs):
            continue
        qs = np.array(qs)
        if np.abs(np.diff(qs, axis=0)).max() > 0.3:
            continue
        if any(wrist_hits_body(q) for q in qs):                        # v1.8: 손목이 몸체 앞 위 모서리에
            continue
        cc = min(cam_wall_clear(q, wall) for q in qs)                  # v1.5: 손목 카메라가 벽에 안 닿게
        if cc < a.cam_clear:
            worst = (round(float(phi), 2), round(cc, 3))
            continue
        out['cam_clear'] = round(cc, 3) if cc != float('inf') else None
        out.update(ok=True, phi=round(float(phi), 3), z_tip=round(float(z_tip), 3), contact=np.round(seg[1], 4).tolist(),
                   pull_dir=np.round(-rhat, 3).tolist(), waypoints=qs.round(4).tolist(),
                   waypoints_up=None, short_by=round(_cut, 3) if _cut else None)
        if drag:                                                    # 올리기: 끝점에서 수직으로
            up = [rp.ik(seg[2] + (seg[3] - seg[2]) * k / 6, phi) for k in range(1, 7)]
            if any(q is None or not rp.in_lim(q) for q in up):
                continue
            out['waypoints_up'] = [qs[-1].round(4).tolist()] + np.array(up).round(4).tolist()
        out['reasons'] = []
        return out
    if drag and stroke > 0.03:                               # v1.8: 범퍼까지 못 닿으면 1 cm 덜 당겨 다시
        o2 = plan_pull_can(res, a, gap, _cut + 0.01)
        if o2['ok']:
            return o2
    out['reasons'].append('IK 해 없음/한계 밖' if worst is None else f'손목 카메라가 벽에 닿음(phi {worst[0]} 여유 {worst[1]} m)')
    return out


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
        while abs(dist) > 0.005 and time.time() < end:                # v1.3: dist < 0 이면 후진
            if math.hypot(node.odom[0] - x1, node.odom[1] - y1) >= abs(dist): break
            base_twist(node, math.copysign(v, dist), 0.0); time.sleep(0.05)
    finally:
        for _ in range(5):
            base_twist(node, 0, 0); time.sleep(0.05)
    x2, y2, a2, _ = node.odom
    return round(math.remainder(a2 - a0, 2 * math.pi), 3), round(math.copysign(math.hypot(x2 - x1, y2 - y1), dist or 1), 3)



def plan_realign(res, a, P=None):
    """v1.2/v1.3: 누운 물체의 긴 축 끝 쪽 자리 T(물체에서 축 방향으로 a.realign_dist)로 가서 물체를 바라봄.
    좌표는 지금 base_footprint(로봇 원점, +x 정면). 후보: 먼저 b m 후진(0, 0.08, 0.16, 0.24) → 직선(회전→직진→회전) 또는
    ㄱ자(옆으로 먼저 → 앞으로). footprint(develop nav2)를 경로대로 쓸어 장애물 P(라이다 점 + 캔, (N, 3))와 겹치지 않는 첫 후보.
    P 가 없으면(--no-lidar) 캔만 장애물로 봄. v1.3: 12/11 R-C3(auto_1211_155527)에서 제자리 −90° 회전 때 footprint 앞 모서리
    (반지름 0.18 m)가 범퍼 앞 캔(x 0.149)을 쳐서 옮긴 뒤 캔이 x 0.166·y −0.125(기대 x 0.28·y 0)였음 → 후진 후보와 쓸기 검사."""
    c = np.array(res['center'], float)
    if P is None:
        P = np.array([[c[0], c[1], res['height'] / 2]])
    cands = []
    for h in (res['yaw'], res['yaw'] + math.pi):
        T = c - a.realign_dist * np.array([math.cos(h), math.sin(h)])
        cands.append((float(np.linalg.norm(T)), h, T))
    cands.sort(key=lambda t: t[0])                      # 가까운 끝 먼저
    tried = []
    for b in (0.0, 0.08, 0.16, 0.24):
        for _, h, T in cands:
            S = np.array([-b, 0.0])
            for name, pts in (('직선', [S, T]), ('ㄱ자', [S, np.array([-b, T[1]]), T])):
                legs, head = ([(0.0, -b)] if b else []), 0.0
                for k in range(1, len(pts)):
                    v = pts[k] - pts[k - 1]
                    if np.linalg.norm(v) < 0.01:
                        continue
                    ang = math.atan2(v[1], v[0])
                    legs.append((round(math.remainder(ang - head, 2 * math.pi), 3), round(float(np.linalg.norm(v)), 3)))
                    head = ang
                legs.append((round(math.remainder(h - head, 2 * math.pi), 3), 0.0))
                blk = sweep_check(P, legs)
                tried.append(f"후진 {b:.2f} {name} h {math.degrees(h):+.0f}°: {blk or '통과'}")
                if not blk:
                    return dict(ok=True, legs=legs, T=np.round(T, 3).tolist(), heading=round(h, 3),
                                path=(f'후진 {b:.2f} m + ' if b else '') + name, tried=tried)
    return dict(ok=False, reason='막히지 않는 경로 없음(' + '; '.join(tried[-2:]) + ')', tried=tried)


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
    ap.add_argument('--strategy', default='auto', choices=['auto', 'push', 'base'],
                    help='push = 밀어 돌리기, base = 몸체를 긴 축 끝으로 옮기기(v1.2), auto = 캔 base · 나머지 push')
    ap.add_argument('--realign-dist', type=float, default=0.28, help='base: 물체 중심 ~ 목표 자리(base_footprint) 거리 m')
    ap.add_argument('--max-pulls', type=int, default=4, help='base: ㄱ자 경로가 막힐 때 당기기+뒤로 물리기 최대 횟수(0 = 끔)')
    ap.add_argument('--pull-stroke', type=float, default=0.10, help='base: 한 번 당기는 손끝 이동 m')
    ap.add_argument('--pull-backup', type=float, default=0.10, help='base: 당긴 뒤 몸체 후진 m')
    ap.add_argument('--hook-gap', type=float, default=0.035, help='base: 캔 ~ 벽 틈이 이 이상이면 너머에 걸어 당김, 아니면 꼭대기 눌러 굴림')
    ap.add_argument('--no-drag', dest='drag', action='store_false', help='걸어 당길 때 몸체 같이 후진 끔(v1.5 동작)')
    ap.add_argument('--wall-need', type=float, default=0.28, help='끌며 후진: 캔 바깥 면 ~ 벽 목표 틈 m(ㄱ자 경로용)')
    ap.add_argument('--after-back', type=float, default=0.10, help='걸고 후진 뒤 손 올리고 몸체만 더 후진 m(범퍼 앞 캔을 인식 거리로)')
    ap.add_argument('--drag-max', type=float, default=0.25, help='끌며 후진 한 번 최대 m')
    ap.add_argument('--press', type=float, default=0.005, help='꼭대기 굴리기: 캔 윗면을 누르는 깊이 m(안 오면 3 mm씩 늘림)')
    ap.add_argument('--cam-clear', type=float, default=0.015, help='당기기: 손목 D435 몸체 ~ 벽면 최소 여유 m')
    ap.add_argument('--no-lidar', action='store_true', help='base: 라이다 장애물 검사 끔(v1.2 동작)')
    a = ap.parse_args()
    strategy = a.strategy if a.strategy != 'auto' else ('base' if a.category == 'can' else 'push')

    run_id = f"auto_{datetime.datetime.now():%m%d_%H%M%S}"
    rec = dict(run_id=run_id, ver=AUTO_VER, strategy=strategy, pose_ver=op.POSE_VER, push_ver=rp.PUSH_VER, mode=a.mode_eval,
               dry=a.dry, args=vars(a), tries=[], start=datetime.datetime.now().isoformat(timespec='seconds'))
    pa = push_args(a)
    node = op.make_capture_node()
    try:
        if not a.yes:
            input(f'[{run_id}] 물체를 놓고 주변 확인 후 엔터 (중단 Ctrl+C) ')
        if not a.no_base:
            base_setup(node)                                 # v1.3: dry 에서도 /scan·/odom 구독(발행은 움직일 때만)
        rec['base_moves'] = []
        k = pushes = realigns = pulls = approaches = 0
        while k < 2 * a.max_tries + 4:                       # 인식 횟수 상한(밀기 + 다가가기)
            op.move_arm(node, op.PERCEIVE)
            depth, K, q = node.grab(5, 5.0)
            res = op.estimate(depth, K, q, near=a.near)
            tag = op.save_capture(a.out, depth, K, q, res, node.color)
            print(f'[인식 {k}] ', end=''); op.show(res)
            if res.get('wall'):
                print(f"  벽(카메라): 로봇에서 {res['wall']['dist']:.3f} m, 법선 {res['wall']['n']}, 빼낸 점 {res['wall']['removed']}")
            if res['ok'] and (res.get('partial') or (not res['lying'] and (pulls or realigns))):   # v1.7: 당긴 뒤 '세움' = 가림 의심
                # v1.0: 손가락이 물체 한쪽을 가림 → joint1을 ±0.3 rad 돌려 가림을 옆으로 옮겨 다시 봄(좌표는 FK로 같은 base 기준)
                for j1 in (0.30, -0.30):
                    op.move_arm(node, [j1] + list(op.PERCEIVE[1:]))
                    d2, K2, q2 = node.grab(5, 5.0)
                    r2 = op.estimate(d2, K2, q2, near=res['center'])
                    tag2 = op.save_capture(a.out, d2, K2, q2, r2, node.color)
                    print(f'  [옆에서 다시 보기 joint1 {j1:+.2f}] ', end=''); op.show(r2)
                    if r2['ok'] and r2['lying'] and not r2.get('partial'):   # 옆에서 누움으로 보이면 그 결과
                        res, tag = r2, tag2; break
                op.move_arm(node, op.PERCEIVE)
            t = dict(k=k, capture=tag, pose=res, pushes=pushes)
            rec['tries'].append(t); k += 1
            if not res['ok']:
                rec.update(result='fail', reason=f"인식 실패: {res['reason']}"); break
            if not res['lying'] and (pulls or realigns):
                rec.update(result='fail', reason=f"당기기·옮기기 뒤 '세움'(높이 {res['height']*100:.1f} cm) — 가림 의심, 사진 확인"); break
            if not res['lying']:
                rec.update(result='success' if pushes else 'skip', reason=f"세운 물체(높이 {res['height']*100:.1f} cm, 밀지 않음)"); break
            if res.get('partial'):
                rec.update(result='fail', reason=f"부분 인식(옆에서 봐도 길이 {res['length']*100:.1f} cm): 손가락 가림"); break
            print(f"  판정: 누움, 반지름 방향(로봇→물체)과 긴 축 사이 {res['delta_deg']}° "
                  f"({'잡을 수 있는 방향' if res['delta_deg'] < a.min_deg else '돌려야 함'})")
            last = rec['base_moves'][-1] if rec['base_moves'] else None
            if last and 'x_before' in last and 'x_after' not in last and not last.get('final'):               # 다가간 직후 인식: 물체가 실제로 가까워졌나(odom만 믿지 않음)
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
            if strategy == 'base':
                # v1.2: 밀지 않고 몸체를 긴 축 끝으로(둥근 물체는 밀면 굴러감)
                if realigns == a.max_tries:
                    rec.update(result='fail', reason=f"몸체 옮기기 {a.max_tries}회 뒤에도 δ {res['delta_deg']}°"); break
                P = obstacles(node, res, lidar=not (a.no_lidar or a.no_base))
                rp_ = plan_realign(res, a, P)
                t['realign'] = rp_
                if not rp_['ok']:
                    # v1.3: 경로가 막힘(벽 앞 캔) → 캔을 로봇 쪽으로 당기고 몸체를 뒤로 물려 공간을 만든 뒤 다시 인식
                    if pulls >= a.max_pulls:
                        rec.update(result='fail', reason=f"당기기 {pulls}회 뒤에도 {rp_['reason']}"); break
                    gap = wall_gap(node, res, lidar=not (a.no_lidar or a.no_base))
                    pl = plan_pull_can(res, a, gap)
                    t['pull'] = {kk: pl.get(kk) for kk in ('ok', 'kind', 'gap', 'stroke', 'phi', 'z_tip', 'contact', 'pull_dir', 'reasons')}
                    print(f"  ㄱ자 경로 막힘({rp_['reason']})")
                    if not pl['ok'] and math.hypot(*res['center']) > a.base_target + 0.02 and not (a.dry or a.no_base) and approaches < 2:
                        need = base_need(res, a)                          # v1.5: 캔이 도달 밖 → 앞으로 다가가 다시
                        S = obstacles(node, res, lidar=not a.no_lidar)
                        blk = sweep_check(S, [need]) if need else 'need 없음'
                        if not blk:
                            print(f"  당기기 도달 밖 → 다가가기 {need}")
                            got = base_move(node, *need)
                            rec['base_moves'].append(dict(after_pushes=pushes, approach_pull=True, need=need, got=got))
                            approaches += 1
                            continue
                    if not pl['ok']:
                        rec.update(result='fail', reason=f"당기기 계획 불가: {pl['reasons']}"); break
                    print(f"  당기기 {pulls + 1}: {dict(hook='캔 너머 걸기', hook_drag='캔 너머 걸고 같이 후진', top='꼭대기 눌러 굴리기')[pl['kind']]} "
                          f"(벽 틈 {gap if gap is not None else '없음'} m) 길이 {pl['stroke'] * 100:.0f} cm 접촉 {pl['contact']} "
                          f"손가락 끝 {pl['z_tip'] * 100:.1f} cm, 뒤로 {a.pull_backup * 100:.0f} cm 물림")
                    if a.dry:
                        rec.update(result='dry', reason='계획까지만(당기기)'); break
                    if pl['kind'] == 'hook_drag':
                        # v1.6: 내려 걸기 → 몸체 후진(팔 고정, 손끝이 캔을 밀며 같이 옴) → 올리기 → 인식 자세
                        dd = float(np.clip(a.wall_need - (gap if gap is not None else 0.0), 0.05, a.drag_max))
                        S = scan_points(node) if not a.no_lidar else np.zeros((0, 2))
                        blk = sweep_check(np.c_[S, np.zeros(len(S))], [(0.0, -dd)])
                        print(f"    팔로 캔을 범퍼까지 {pl['stroke'] * 100:.0f} cm 당겨 누른 채"
                              + (f"(범퍼까지 {pl['short_by'] * 100:.0f} cm 모자람)" if pl.get('short_by') else ''))
                        print(f"    걸고 같이 후진 {dd:.2f} m (뒤 {'막힘: ' + blk if blk else '비어 있음'})")
                        if blk:
                            rec.update(result='fail', reason=f'끌며 후진할 공간 없음({blk})'); break
                        down = np.vstack([np.array(op.PERCEIVE)[None], rp.densify(op.PERCEIVE, pl['waypoints'])])
                        up = rp.densify(pl['waypoints'][-1], pl['waypoints_up'][1:] + [op.PERCEIVE])
                        bad = rp.check_traj(np.vstack([down, up]), 0.010 + a.tip_offset)
                        cmin = min(cam_wall_clear(q, res.get('wall')) for q in np.vstack([down, up]))
                        if cmin < 0.008:
                            bad = bad + [f'보간 궤적에서 손목 카메라~벽 여유 {cmin:.3f} m < 0.008']
                        if bad:
                            rec.update(result='fail', reason=f'걸기 궤적 거부: {bad[0]}'); break
                        t['pull']['arm_result'] = run_traj(node, down, a.dt)
                        got = base_move(node, 0.0, -dd, v=0.03)
                        print(f"    후진 실제: {got}")
                        run_traj(node, np.vstack([np.array(pl['waypoints'][-1])[None], up]), a.dt, grip_close=False)
                        rec['base_moves'].append(dict(after_pushes=pushes, drag=True, need=[(0.0, -dd)], got=got))
                        # v1.7: 끌려온 캔은 범퍼까지 굴러와 손가락에 가려짐 → 손 올린 채 몸체만 더 후진(캔은 그 자리)
                        S = scan_points(node) if not a.no_lidar else np.zeros((0, 2))
                        if a.after_back > 0 and not sweep_check(np.c_[S, np.zeros(len(S))], [(0.0, -a.after_back)]):
                            g3 = base_move(node, 0.0, -a.after_back)
                            print(f"    손 올리고 몸체만 더 후진: {g3}")
                            rec['base_moves'].append(dict(after_pushes=pushes, after_back=True, need=[(0.0, -a.after_back)], got=g3))
                        pulls += 1
                        d2, K2, q2 = node.grab(5, 5.0)
                        r2 = op.estimate(d2, K2, q2, near=res['center'])
                        tag2 = op.save_capture(a.out, d2, K2, q2, r2, node.color)
                        g2 = wall_gap(node, r2, lidar=not a.no_lidar) if r2['ok'] else None
                        t['pull'].update(after=tag2, drag=dd, gap_after=g2)
                        print(f"    끈 뒤: ", end=''); op.show(r2)
                        print(f"    캔~벽 틈 {gap} → {g2} m")
                        continue
                    traj = np.vstack([np.array(op.PERCEIVE)[None], rp.densify(op.PERCEIVE, pl['waypoints'] + [op.PERCEIVE])])
                    bad = rp.check_traj(traj, 0.010 + a.tip_offset)
                    cmin = min(cam_wall_clear(q, res.get('wall')) for q in traj)   # v1.5: 보간 궤적 전체에서 카메라~벽
                    if cmin < 0.008:
                        bad = bad + [f'보간 궤적에서 손목 카메라~벽 여유 {cmin:.3f} m < 0.008']
                    if bad:
                        rec.update(result='fail', reason=f'당기기 궤적 거부: {bad[0]}'); break
                    t['pull']['arm_result'] = run_traj(node, traj, a.dt)
                    pulls += 1
                    # v1.5: 당긴 뒤 다시 봄 — 캔이 실제로 로봇 쪽으로 왔나
                    d2, K2, q2 = node.grab(5, 5.0)
                    r2 = op.estimate(d2, K2, q2, near=res['center'])
                    tag2 = op.save_capture(a.out, d2, K2, q2, r2, node.color)
                    rh = (np.array(res['center']) - rp.J1_XY); rh /= np.linalg.norm(rh)
                    moved = round(float((np.array(res['center']) - np.array(r2['center'])) @ rh), 3) if r2['ok'] else None
                    t['pull'].update(after=tag2, moved=moved)
                    print(f"    당긴 뒤: ", end=''); op.show(r2)
                    print(f"    캔이 로봇 쪽으로 {moved if moved is not None else '?'} m 옴")
                    if moved is None or moved < 0.02:
                        a.press += 0.003                                  # 안 오면 더 눌러 다시(꼭대기 굴리기)
                        print(f"    거의 안 옴 → 누름 {a.press * 1000:.0f} mm로 다시")
                        continue
                    back = [(0.0, -min(a.pull_backup, moved))]
                    S = scan_points(node)
                    blk = '' if a.no_lidar else sweep_check(np.c_[S, np.zeros(len(S))], back)
                    if blk:
                        rec.update(result='fail', reason=f'뒤로 물릴 공간 없음({blk})'); break
                    got = base_move(node, 0.0, back[0][1])
                    print(f"    뒤로: {got}")
                    rec['base_moves'].append(dict(after_pushes=pushes, pull=True, need=back, got=got))
                    continue
                print(f"  몸체 옮기기 {realigns + 1}({rp_['path']}): 목표 자리 {rp_['T']} 방향 {math.degrees(rp_['heading']):+.0f}°, "
                      f"구간 {rp_['legs']}")
                if a.dry or a.no_base:
                    rec.update(result='dry', reason='계획까지만'); break
                got = [base_move(node, turn, dist) for turn, dist in rp_['legs']]
                print(f"    실제: {got}")
                rec['base_moves'].append(dict(after_pushes=pushes, realign=True, need=rp_['legs'], got=got))
                realigns += 1
                continue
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
