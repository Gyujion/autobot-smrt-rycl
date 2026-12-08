#!/usr/bin/env python3
"""sim_teacher.py : Isaac Sim 자동 교사. 시뮬이 알려 주는 종이팩 실제 위치·자세(/sim/carton_pose, 정답)로
IK grasp·lift 관절값을 계산해 자세 파일에 쓰고, demo_pick.py --sim --moveit --auto --record 를 회차 수만큼 돌린다.
회차마다 위치를 다시 읽는다(내려놓으며 밀린 위치를 따라감). 종이팩은 실행 중 옮기지 않는다(run_virtual --carton 이 Play 전에 둠).
순서(demo_pick): 열기 → ready → aim(ready 자세로 joint1만 종이팩 쪽) → grasp → 닫기(멈추는 즉시) → lift → 2초 유지
[녹화 끝] → 내려놓기 → ready. aim이 없으면 PTP가 joint1 회전과 하강을 같이 해 옆쪽 종이팩을 손가락으로 침(12-05 시뮬 007·008).

자세: 서 있음(upright, 윗면 30 mm 아래를 pitch 37°로) / 누움(lying, 옆면 4개 중 하나가 바닥, pitch 70°로 위에서).
손목 회전이 없어 그리퍼는 반지름 방향에 직각으로만 닫힌다 → 패드가 닿는 띠(반지름 ±12 mm) 안의 단면 폭 ≤ 50.8 mm.
납작하게 누운 자세(115x48 면이 바닥, 48 mm가 손가락 사이)는 긴 축이 반지름 방향 ±8° 안이어야 잡힌다.

준비: run_virtual.py sim/pick_paper.usda --carton ..., bringup mode:=virtual, move_group.launch.py use_sim_time:=true
예)  python3 sim_teacher.py --dry                  # 지금 위치로 IK·검사만
     python3 sim_teacher.py --episodes 3           # 녹화
     python3 sim_teacher.py --urdf ../../model/waffle.urdf --check 0.2 0.05 0.0175 1 0 0 0   # ROS 없이 검사
"""
import argparse, itertools, json, os, subprocess, sys, time, xml.etree.ElementTree as ET
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ARM = ['joint1', 'joint2', 'joint3', 'joint4']
# 시작 자세 = SRDF ready: 미션 FSM이 APPROACH(look으로 접근)를 끝내면 팔을 여기로 옮기고 그리퍼를 연 뒤 /manipulation/pick(vla_node)을 부름.
# ready = (0, -0.62, -0.58, 1.9): 12-05 GUI로 정한 자세. 종이팩(base 앞 x 0.22 m)이 손목 카메라 화면 위쪽에 가리지 않고 보임
READY = [float(ET.parse(os.path.join(HERE, '..', '..', 'model', 'waffle.srdf')).find(
    f"group_state[@name='ready']/joint[@name='{j}']").get('value')) for j in ARM]
# joint3 하한 -0.87: 핸드오프 "joint3은 -0.87보다 더 내리지 않음"
LIM = {'joint1': (-2.797, 2.797), 'joint2': (-1.761, 1.541), 'joint3': (-0.87, 1.352), 'joint4': (-1.47, 2.012)}
CARTON = np.array([0.048, 0.035, 0.115])  # sim/assets/chocoemon, 원점 = 중심 (로컬 x, y, z)
ROBOT_XY = (0.55, 0.55)                   # sim/pick_paper.usda 로봇 위치(world, yaw 0)
PITCH = {'upright': 37.0, 'lying': 70.0}
# 그리퍼 열림과 손가락 사이 최대 폭. 패드 간격 = 2 (열림 + 0.0098) - 0.0066 (캘리퍼 실측, waffle.vopencr):
# 0.0225(SRDF open, URDF 상한 0.0229 바로 아래: 실물이 끝에서 0.022908로 읽혀 한계 초과) → 58.0 mm, 양쪽 4 mm 여유
GRIP_OPEN = 0.0225
MAX_WIDTH = 2 * (GRIP_OPEN + 0.0098) - 0.0066 - 0.008
PAD_BAND = 0.012
# 쥐는 깊이: 종이팩 중심을 eef(패드 중심)보다 손끝 쪽으로 이만큼. 깊이 쥐면 닫을 때 손가락 뿌리 상자(root_b, link5 x 0.097~0.105)가
# 종이팩 뒷모서리를 파고들어 시뮬에서 종이팩이 튐(12-05 GUI). 12 mm: 닫았을 때 겹침 최대 5.8 → 1.3 mm(윗모서리), 패드는 48 mm 중 38 mm를 덮음
GRASP_OUT = 0.012


def eef_for(c_xy, z, pitch, rad):
    """종이팩 중심 c_xy·높이 z를 잡으려면 eef가 있어야 할 곳: 그리퍼 x축(앞·아래)으로 GRASP_OUT만큼 뒤"""
    p = np.radians(pitch)
    return np.r_[c_xy - rad * GRASP_OUT * np.cos(p), z + GRASP_OUT * np.sin(p)]                          # 패드가 반지름 방향으로 덮는 반폭(패드 0.024 m)


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def quat_to_R(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def box(c, s):
    return [np.array(c) + np.array(d) * np.array(s) / 2 for d in itertools.product((-1, 1), repeat=3)]


# 손 충돌 형상(URDF collision box, link5는 mesh 대신 상자로 근사). PADS = 종이팩 옆에 오는 손가락 패드
PADS = {'gripper_left_link': box((0.0441, -0.0058, 0), (0.0416, 0.0108, 0.024)),
        'gripper_right_link': box((0.0441, 0.0058, 0), (0.0416, 0.0108, 0.024))}
HAND = {'gripper_left_link': box((0.01, -0.0004, 0), (0.01, 0.013, 0.038)) + box((0.01915, -0.0011, 0), (0.0083, 0.0228, 0.0346)),
        'gripper_right_link': box((0.01, 0.0004, 0), (0.01, 0.013, 0.038)) + box((0.01915, 0.0011, 0), (0.0083, 0.0228, 0.0346)),
        'camera_link': box((-0.008225, -0.0175, 0), (0.02505, 0.09, 0.025)),
        'link5': box((0.04, 0, 0), (0.08, 0.045, 0.04))}


class Arm:
    """URDF(robot_description) FK·IK, base_footprint 기준"""

    def __init__(self, urdf_xml):
        self.joints = {j.find('child').get('link'): j for j in ET.fromstring(urdf_xml).findall('joint')}

    def fk(self, q, link='end_effector_link', grip=0.019):
        q = dict(zip(ARM, q), gripper_left_joint=grip, gripper_right_joint=grip)
        chain, l = [], link
        while l in self.joints:
            chain.append(self.joints[l]); l = self.joints[l].find('parent').get('link')
        M = np.eye(4)
        for j in reversed(chain):
            o, A = j.find('origin'), np.eye(4)
            if o is not None:
                A[:3, :3] = rpy(*map(float, o.get('rpy', '0 0 0').split()))
                A[:3, 3] = list(map(float, o.get('xyz', '0 0 0').split()))
            M = M @ A
            if j.get('name') in q:
                ax = np.array(list(map(float, j.find('axis').get('xyz').split()))); t = q[j.get('name')]; B = np.eye(4)
                if j.get('type') == 'prismatic':
                    B[:3, 3] = ax * t
                else:
                    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                    B[:3, :3] = np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K
                M = M @ B
        return M

    @staticmethod
    def pitch_of(M):  # 그리퍼 x축이 수평 아래로 숙인 각도(deg)
        return np.degrees(np.arctan2(-M[2, 0], np.hypot(M[0, 0], M[1, 0])))

    def ik(self, p, pitch, seed):
        """위치 p + 숙인 각도 고정. 4축이라 위치 3 + pitch 1 = 해가 정해짐"""
        def f(q):
            M = self.fk(q)
            return np.r_[M[:3, 3] - p, np.radians(self.pitch_of(M) - pitch) * 0.1]
        lo, hi = zip(*(LIM[j] for j in ARM))
        from scipy.optimize import least_squares   # IK only; FK / collision users need no scipy
        q = least_squares(f, np.clip(seed, lo, hi), bounds=(lo, hi)).x
        M = self.fk(q)
        if np.linalg.norm(M[:3, 3] - p) > 0.002 or abs(self.pitch_of(M) - pitch) > 1.0:
            return None
        return q

    def points(self, q, groups):
        return np.array([(self.fk(q, l) @ np.r_[p, 1])[:3] for l, P in groups.items() for p in P])


def sweep_hits(arm, a, b, c, R, n=40):
    """관절 공간 직선 a→b(Pilz PTP와 같은 경로) 위에서 손이 종이팩 상자 안으로 들어가는지(끝 3 % 제외: 쥐는 자리)"""
    half = CARTON / 2
    for s in np.linspace(0, 0.97, n):
        P = np.vstack([arm.points(a + s * (b - a), PADS), arm.points(a + s * (b - a), HAND)])
        if (np.abs((P - c) @ R) < half).all(1).any():
            return True
    return False


def grip_width(c, R, up, axis):
    """손가락 사이에 올 폭 = 패드가 덮는 띠(반지름 방향 ±PAD_BAND) 안에서 종이팩 바닥 단면의 접선 방향 폭"""
    half = CARTON / 2
    rad = axis / np.linalg.norm(axis); tang = np.array([-rad[1], rad[0]])
    a, b = [k for k in range(3) if k != up]
    u, v = np.meshgrid(np.linspace(-half[a], half[a], 41), np.linspace(-half[b], half[b], 41))
    pts = c[:2] + np.outer(u.ravel(), R[:2, a]) + np.outer(v.ravel(), R[:2, b])
    band = np.abs((pts - c[:2]) @ rad) <= PAD_BAND
    return float(np.ptp((pts[band] - c[:2]) @ tang)) if band.any() else 1.0


def plan(arm, c, R):
    """종이팩 중심 c, 회전 R(둘 다 base_footprint) → ((pose, q_grasp, q_lift, info), None) 또는 (None, 사유)"""
    up = int(np.argmax(np.abs(R[2])))            # world z에 가장 가까운 로컬 축
    pose, h = ('upright' if up == 2 else 'lying'), float(CARTON[up])
    axis = np.array([c[0] - arm.fk([0, 0, 0, 0], 'link2')[0, 3], c[1]])   # joint1 축 → 종이팩 = 반지름 방향
    half = CARTON / 2
    width = grip_width(c, R, up, axis)
    if width > MAX_WIDTH:
        return None, f'손가락 사이 폭 {width * 1000:.0f} mm > {MAX_WIDTH * 1000:.0f} (반지름 방향과 어긋난 자세)'
    pitch, z = PITCH[pose], max(0.026, h - 0.03)   # 패드 끝이 eef보다 21 mm 더 나감: 26 mm 위면 바닥에 안 닿음
    why = 'IK 해 없음'
    for seed in ([0, 0.8, -0.3, 0.3], [0, 1.0, -0.6, 0.5], [0, 0.5, 0.3, -0.3], [0, 0.2, 0.8, -0.5]):
        seed = np.array(seed); seed[0] = np.arctan2(axis[1], axis[0])
        q = arm.ik(eef_for(c[:2], z, pitch, axis / np.linalg.norm(axis)), pitch, seed)
        if q is None:
            continue
        pad, hand = arm.points(q, PADS), arm.points(q, HAND)
        local = (hand - c) @ R                     # 손 점을 종이팩 로컬 좌표로
        over = np.all([np.abs(local[:, k]) < half[k] + 0.003 for k in range(3) if k != up], axis=0)
        in_base = (hand[:, 0] < 0.075) & (np.abs(hand[:, 1]) < 0.14) & (hand[:, 2] < 0.16)
        if min(pad[:, 2].min(), hand[:, 2].min()) <= 0.002:
            why = '바닥 충돌'
        elif not (hand[over, 2] > h + 0.003).all():
            why = '손이 종이팩 윗면에 걸림'
        elif in_base.any():
            why = '본체 충돌'
        elif sweep_hits(arm, np.r_[q[0], READY[1:]], q, c, R):
            why = 'aim → grasp 경로에서 종이팩에 닿음'
        else:
            lift = q - [0, 0.3, 0, 0]              # 캔 시범과 같이 joint2만 뒤로, 약 10 cm 들어올림
            return (pose, q, lift, dict(width_mm=round(width * 1000, 1), pitch=pitch, eef_z=z, height=h)), None
    return None, why


def smooth(arm, c, R, rng, tries=40):
    """서 있는 종이팩용 '사람처럼' 시범(--style smooth): ready → (종이팩 뒤쪽 위 경유점) → grasp를 멈추지 않는 3차 스플라인
    하나로 잇고(joint1 회전과 하강이 함께), 쥔 뒤 짧게 멈췄다가 손끝을 수직으로 든다. 매번 무작위로:
    시작 자세(joint1 ±0.15, joint2~4 ±0.08 rad), pitch 33~41°, 쥐는 높이(윗면 25~40 mm 아래), 경유점(뒤 20~50 mm, 위 50~100 mm),
    접근 2.2~3.2 s(1.2 rad/s 넘으면 늘림, 최대 3.6 s), 멈춤 0.2~0.4 s, 들기 80~120 mm(먼 위치는 손목을 세워, 최소 70 mm)·1.0~1.6 s.
    vla_node는 100 step(15 Hz, 6.7 s)만 실행하므로 닫기(약 0.5~1 s)까지 합쳐 6 s 안에 들기를 끝냄. 경로 전체를 손·종이팩·바닥 충돌로 검사하고 통과한 것만 돌려줌.
    → (궤적 dict, q_grasp, q_lift, info) 또는 (None, 사유)"""
    from scipy.interpolate import CubicSpline
    up = int(np.argmax(np.abs(R[2])))
    if up != 2:
        return None, '--style smooth 는 서 있는 종이팩만'
    axis = np.array([c[0] - arm.fk([0, 0, 0, 0], 'link2')[0, 3], c[1]]); rad = axis / np.linalg.norm(axis)
    half, why = CARTON / 2, 'IK 해 없음'
    width = grip_width(c, R, up, axis)
    if width > MAX_WIDTH:                        # FSM은 종이팩 yaw를 맞추지 않음: 대각선 방향은 손가락 사이에 안 들어감
        return None, f'손가락 사이 폭 {width * 1000:.0f} mm > {MAX_WIDTH * 1000:.0f} (yaw)'
    for _ in range(tries):
        pitch = rng.uniform(33, 41); z_g = CARTON[2] - rng.uniform(0.025, 0.040)
        seed = np.array([np.arctan2(axis[1], axis[0]), 0.9, -0.3, 0.0])
        q_g = arm.ik(eef_for(c[:2], z_g, pitch, rad), pitch, seed)
        if q_g is None:
            continue
        back, rise = rng.uniform(0.02, 0.05), rng.uniform(0.05, 0.10)
        q_p = arm.ik(np.r_[c[:2] - rad * back, z_g + rise], pitch + rng.uniform(-5, 5), q_g)
        if q_p is None:
            continue
        q_0 = np.array(READY) + rng.uniform(-1, 1, 4) * [0.15, 0.08, 0.08, 0.08]   # ready 주변에서 출발: 관절값만으로 행동을 못 맞히게
        t1, t2 = rng.uniform(1.3, 1.9), rng.uniform(0.9, 1.3)
        for _ in range(2):                       # 빠르면 1.2 rad/s에 맞게 늘림(1/15 s에 0.08 rad, 어댑터 1스텝 0.1 rad 안)
            sp = CubicSpline([0, t1, t1 + t2], np.vstack([q_0, q_p, q_g]), bc_type='clamped')
            ts = np.linspace(0, t1 + t2, int(round((t1 + t2) / 0.04)) + 1)[1:]   # 끝 시각을 정확히 포함
            Q, QD = sp(ts), sp(ts, 1); QD[-1] = 0                                # 컨트롤러는 끝 속도 0이 아니면 거부
            k = np.abs(QD).max() / 1.2
            if k <= 1:
                break
            t1, t2 = t1 * k * 1.02, t2 * k * 1.02
        if k > 1 or t1 + t2 > 3.6:               # vla_node 6.7 s 안에 닫기·들기까지 끝나야 함
            why = '접근이 너무 빠름'; continue
        lims = np.array([LIM[j] for j in ARM])
        if (Q < lims[:, 0]).any() or (Q > lims[:, 1]).any():
            why = '관절 한계'; continue
        hit = False
        for q in Q[::2]:
            pad, hand = arm.points(q, PADS), arm.points(q, HAND)
            if min(pad[:, 2].min(), hand[:, 2].min()) <= 0.003:
                hit = '바닥'; break
            if (np.abs((pad - c) @ R) < half).all(1).any() or (np.abs((hand - c) @ R) < half + 0.003).all(1).any():
                hit = '종이팩'; break
        if hit:
            why = f'접근 경로가 {hit}에 닿음'; continue
        H = rng.uniform(0.08, 0.12)            # 쥔 채 약 10 mm 미끄러져도 50 mm 이상 들리게(12-05 미리보기 62 → 52 mm)
        q_m = q_l = None
        while H >= 0.07 and q_l is None:         # 먼 위치는 손목을 세워(pitch를 줄여) 든다. 70 mm 미만으로는 깎지 않음
            for lp in (pitch, pitch - 10, pitch - 20):
                q_m = arm.ik(eef_for(c[:2], z_g + H / 2, (pitch + lp) / 2, rad), (pitch + lp) / 2, q_g)
                q_l = arm.ik(eef_for(c[:2], z_g + H, lp, rad), lp, q_m if q_m is not None else q_g)
                if q_m is not None and q_l is not None:
                    break
                q_l = None
            if q_l is None:
                H -= 0.01
        if q_l is None:
            why = '들기 IK 없음(70 mm)'; continue
        t3 = rng.uniform(1.0, 1.6)
        sl = CubicSpline([0, t3 / 2, t3], np.vstack([q_g, q_m, q_l]), bc_type='clamped')
        tl = np.linspace(0, t3, int(round(t3 / 0.04)) + 1)[1:]
        QL, QLD = sl(tl), sl(tl, 1); QLD[-1] = 0
        traj = dict(ready=q_0.tolist(), pause=float(rng.uniform(0.2, 0.4)),
                    approach=dict(t=ts.tolist(), q=Q.tolist(), qd=QD.tolist()),
                    lift=dict(t=tl.tolist(), q=QL.tolist(), qd=QLD.tolist()))
        info = dict(style='smooth', pitch=round(pitch, 1), eef_z=round(z_g, 3), back=round(back, 3), rise=round(rise, 3),
                    lift_m=round(H, 3), t_approach=round(t1 + t2, 2), t_lift=round(t3, 2), pause=round(traj['pause'], 2))
        return (traj, q_g, q_l, info), None
    return None, why


class Sim:
    """ROS 연결 하나: /sim/carton_pose 최신값·최고 높이를 계속 받고, robot_description을 한 번 읽음"""

    def __init__(self):
        import rclpy, threading
        from rclpy.executors import SingleThreadedExecutor
        from geometry_msgs.msg import PoseStamped
        rclpy.init(); self.node = rclpy.create_node('sim_teacher')
        self.latest, self.n, self.zmax = None, 0, -np.inf
        self.node.create_subscription(PoseStamped, '/sim/carton_pose', self._on_pose, 1)
        ex = SingleThreadedExecutor(); ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()

    def _on_pose(self, m):
        self.latest, self.n, self.zmax = m, self.n + 1, max(self.zmax, m.pose.position.z)

    def pose(self):
        """다음에 오는 종이팩 자세(최대 10초)"""
        n0, t0 = self.n, time.time()
        while self.n == n0:
            if time.time() - t0 > 10: sys.exit('/sim/carton_pose 없음: run_virtual --carton 확인')
            time.sleep(0.05)
        return self.latest

    def urdf(self):
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_msgs.msg import String
        got = {}
        self.node.create_subscription(String, '/robot_description', lambda m: got.update(x=m.data),
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        t0 = time.time()
        while 'x' not in got:
            if time.time() - t0 > 10: sys.exit('/robot_description 없음: bringup mode:=virtual 확인')
            time.sleep(0.05)
        return got['x']


def carton_base(msg):
    p, o = msg.pose.position, msg.pose.orientation
    return np.array([p.x - ROBOT_XY[0], p.y - ROBOT_XY[1], p.z]), quat_to_R(o.w, o.x, o.y, o.z)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--episodes', type=int, default=1)
    ap.add_argument('--moveit', type=float, default=0.3, help='MoveIt 속도·가속도 배율')
    ap.add_argument('--pose-file', default='~/sim_home/autobot_poses.yaml')
    ap.add_argument('--out', default='~/autobot_data/demos_sim')
    ap.add_argument('--urdf', help='robot_description 대신 URDF 파일(오프라인)')
    ap.add_argument('--check', type=float, nargs=7, metavar=('X', 'Y', 'Z', 'QW', 'QX', 'QY', 'QZ'),
                    help='ROS 없이 이 base 기준 종이팩 자세를 검사만')
    ap.add_argument('--dry', action='store_true', help='지금 위치로 IK·검사만, 녹화 안 함')
    ap.add_argument('--style', choices=['scripted', 'smooth'], default='scripted',
                    help='scripted: aim → grasp → lift 단계 재생(v1) / smooth: 멈추지 않는 곡선 + 무작위(서 있는 종이팩만)')
    ap.add_argument('--seed', type=int, help='smooth 무작위 seed(없으면 매번 다름)')
    a = ap.parse_args()
    sim = None if a.check or a.urdf else Sim()
    arm = Arm(open(a.urdf).read() if a.urdf else sim.urdf())
    if a.check:
        r, why = plan(arm, np.array(a.check[:3]), quat_to_R(*a.check[3:]))
        print(json.dumps(dict(r[3], pose=r[0]) if r else {'reject': why}, ensure_ascii=False))
        sys.exit(0 if r else 1)
    pose_file, out = os.path.expanduser(a.pose_file), os.path.expanduser(a.out)
    os.makedirs(os.path.dirname(pose_file), exist_ok=True); os.makedirs(out, exist_ok=True)

    rng = np.random.default_rng(a.seed)
    traj_file = os.path.join(os.path.dirname(pose_file), 'sim_teacher_traj.json')
    for i in range(a.episodes):
        c, R = carton_base(sim.pose())
        if a.style == 'smooth':
            r, why = smooth(arm, c, R, rng)
            if r is not None:
                traj, q_grasp, q_lift, info = r; pose = 'upright'
                json.dump(traj, open(traj_file, 'w'))
        else:
            r, why = plan(arm, c, R)
            if r is not None:
                pose, q_grasp, q_lift, info = r
        if r is None:
            print(f'[{i}] 종이팩 base ({c[0]:.3f}, {c[1]:+.3f}) 집을 수 없음: {why} → 중단'); sys.exit(2)
        yaml.safe_dump({'ready': dict(zip(ARM, READY), gripper_left_joint=0.0189),
                        'p1_pre_grasp': dict(zip(ARM, map(float, np.r_[q_grasp[0], READY[1:]]))),   # aim
                        'p1_grasp': dict(zip(ARM, map(float, q_grasp))),
                        'p1_lift': dict(zip(ARM, map(float, q_lift)))}, open(pose_file, 'w'), sort_keys=False)
        print(f'[{i}] 종이팩 base ({c[0]:.3f}, {c[1]:+.3f}) {pose} {info}  grasp {np.round(q_grasp, 3)}', flush=True)
        if a.dry:
            continue
        meta = os.path.join(out, 'meta.jsonl')     # 회차 번호 = meta.jsonl 줄 수
        n = sum(1 for _ in open(meta)) if os.path.exists(meta) else 0
        with open(os.path.join(out, 'teacher.jsonl'), 'a') as f:   # 회차별 정답 배치
            f.write(json.dumps(dict(meta_line=n, pose=pose, base_xyz=c.round(4).tolist(), R=R.round(4).tolist(),
                                    q_grasp=q_grasp.round(4).tolist(), q_lift=q_lift.round(4).tolist(), **info)) + '\n')
        cmd = [sys.executable, os.path.join(HERE, 'demo_pick.py'), '--sim', '--auto', '--smooth', '--grip-open', str(GRIP_OPEN),
               *(['--moveit', '0', '--traj', traj_file] if a.style == 'smooth' else ['--moveit', str(a.moveit)]),
               '--record', '--pos', '1', '--item', 'carton', '--pose', pose, '--mode', 'train',
               '--pose-file', pose_file, '--out', out]
        z0 = sim.pose().pose.position.z; sim.zmax = z0
        rc = subprocess.run(cmd).returncode
        # 성공 = 그리퍼 판정(held) + 종이팩이 실제로 5 cm 이상 들림(시뮬 정답 높이). 아니면 meta 결과를 fail로 고침
        lift_mm = round((sim.zmax - z0) * 1000, 1)
        lines = open(meta).read().splitlines()
        if len(lines) <= n:                          # demo_pick이 meta를 남기지 못하고 끝남(출력 참고)
            sys.exit(f'[{i}] demo_pick 이 meta 기록 없이 끝남(rc {rc}), 중단')
        m = json.loads(lines[n]); m['lift_mm'] = lift_mm
        if m.get('result') == 'success' and lift_mm < 50:
            m['result'] = 'fail'; m['note'] = f'grip held but carton rose only {lift_mm} mm (sim pose)'
        lines[n] = json.dumps(m, ensure_ascii=False)
        open(meta, 'w').write('\n'.join(lines) + '\n')
        print(f'[{i}] 결과 {m.get("result")}  들린 높이 {lift_mm} mm', flush=True)
        if rc != 0:
            sys.exit(f'[{i}] demo_pick 실패, 중단')
        time.sleep(1.0)                              # 내려놓은 종이팩 안착(wall)
    if sim:
        sys.stdout.flush()
        os._exit(0)                                  # rclpy 스레드가 남은 채 정상 종료하면 abort(rc -6)


if __name__ == '__main__':
    main()
