#!/usr/bin/env python3
"""sim_collect.py : 시뮬 종이팩 시범 일괄 수집. 배치(자세·위치)를 뽑아 오프라인으로 집을 수 있는지 거른 뒤,
배치마다 Isaac(run_virtual --carton, Play 전에 둠) → bringup → move_group → sim_teacher K회 녹화 → 전부 종료를 반복한다.

배치(--style smooth): 서 있는 종이팩을 미션 FSM 정지 자리(base 앞 x 0.20~0.24, y ±0.03)에 yaw 무작위로 둠(sample_fsm).
배치(--style scripted, v1): 자세 = 서 있음 + 누움 옆면 4개(+x, -x, +y, -y가 위) 고르게, joint1 축 기준 전방 ±30°, 거리는 자세별 가용 범위.
누움은 손목 회전이 없어 긴 축이 반지름 방향 근처일 때만 잡히므로 ±15°에서 뽑고 sim_teacher.plan 이 거른다.

ROS 2 Lyrical + 레포의 ros_ws/install 을 source한 셸, ROS_DOMAIN_ID는 실물과 다르게.
예)  python3 sim_collect.py --poses 1 --per-pose 1 --face y     # 누움 1배치 1회 시험
     python3 sim_collect.py --poses 20 --per-pose 3 --seed 1    # 본 수집
     python3 sim_collect.py --poses 20 --plan-only              # 배치만 뽑아 보기
"""
import argparse, json, os, signal, subprocess, sys, time
import numpy as np
import sim_teacher as T

SIM = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))   # 레포 루트(sim/, model/)
STOP = '/tmp/sim_collect.stop'                     # 이 파일을 만들면 지금 배치가 끝난 뒤 멈춤
ISAAC_PY = os.environ.get('ISAAC_SIM_PYTHON', os.path.expanduser('~/IsaacSim_venv/bin/python'))
# 위를 향한 로컬 축 → 긴 축(로컬 z)을 +x(반지름 방향)로 눕히는 회전, 바닥에서 중심 높이
FACES = {'z': (np.eye(3), 0.0575),
         'y': (None, 0.0175), '-y': (None, 0.0175), 'x': (None, 0.024), '-x': (None, 0.024)}
R_RANGE = {'upright': (0.27, 0.35), 'lying': (0.22, 0.30)}   # joint1 축에서 종이팩 중심까지(가용 범위 그림 기준)


def Rx(a): c, s = np.cos(a), np.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def Ry(a): c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def Rz(a): c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


FACES['y'] = (Rz(np.pi / 2) @ Rx(np.pi / 2), 0.0175)
FACES['-y'] = (Rz(-np.pi / 2) @ Rx(-np.pi / 2), 0.0175)
FACES['x'] = (Ry(-np.pi / 2), 0.024)
FACES['-x'] = (Ry(np.pi / 2), 0.024)


def R_to_quat(R):
    w = np.sqrt(max(1e-12, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    q = np.array([w, x, y, z]); return q / np.linalg.norm(q)


def sample(rng, arm, face, axis_x, phi_bin=(-30, 30)):
    """한 배치: (base 중심, 회전, 정보). 집을 수 없으면 다시 뽑음"""
    Rf, zc = FACES[face]
    pose = 'upright' if face == 'z' else 'lying'
    for _ in range(200):
        phi = np.radians(rng.uniform(*phi_bin)); r = rng.uniform(*R_RANGE[pose])
        c = np.array([axis_x + r * np.cos(phi), r * np.sin(phi), zc + 0.001])
        spin = rng.choice([0, np.pi / 2, np.pi, 3 * np.pi / 2]) if pose == 'upright' else rng.choice([0, np.pi])
        R = Rz(phi + spin + np.radians(rng.uniform(-15, 15))) @ Rf
        ok, why = T.plan(arm, c, R)
        if ok:
            return c, R, dict(face=face, pose=pose, phi_deg=round(float(np.degrees(phi)), 1), r=round(float(r), 3))
    raise RuntimeError(f'{face} {phi_bin}: 집을 수 있는 배치를 못 찾음({why})')


# 미션 FSM 정지 자리(feat/integration mission): 종이팩이 base_footprint 앞 x 0.22 m(±0.01), 정면(±1.1 cm)에 오도록 멈춤.
# 인식·주행 오차 여유로 x ±2 cm, y ±3 cm. 종이팩 yaw는 FSM이 맞추지 않으므로 전 범위에서 뽑고, 손가락 사이에 안 들어가는 yaw는 버리고 셈
FSM_X, FSM_Y = (0.20, 0.24), (-0.03, 0.03)


# --wide: 서 있는 종이팩 집기 가용 범위 전부(joint1 축에서 반지름 0.20~0.35 m, 정면 ±40°) 중 ready 자세 손목 카메라에
# 종이팩이 통째로 보이는 곳. 좁은 FSM 자리만 쓰면 정책이 영상을 안 보고 가운데로 가는 동작만 외움(12-05 실물: 종이팩이 없어도 같은 동작)
WIDE_R, WIDE_PHI = (0.20, 0.35), 40.0
CAM_F, CAM_W, CAM_H, CAM_MARGIN = 615.0, 640, 480, 10   # D435 컬러 640x480(sim/exts/waffle.sensors)


def in_view(arm, c):
    """ready 자세 손목 카메라 화면 안에 종이팩 상자 꼭짓점 8개가 모두 들어오는지"""
    M = arm.fk(T.READY, 'camera_color_optical_frame'); R, p = M[:3, :3], M[:3, 3]
    for d in [np.array([dx, dy, dz]) for dx in (-.024, .024) for dy in (-.024, .024) for dz in (-c[2], T.CARTON[2] - c[2])]:
        q = R.T @ (c + d - p)
        if q[2] <= 0:
            return False
        u, v = CAM_W / 2 + CAM_F * q[0] / q[2], CAM_H / 2 + CAM_F * q[1] / q[2]
        if not (CAM_MARGIN <= u < CAM_W - CAM_MARGIN and CAM_MARGIN <= v < CAM_H - CAM_MARGIN):
            return False
    return True


def sample_fsm(rng, arm, wide=False):
    """smooth용 한 배치: 서 있는 종이팩 + yaw 전 범위 무작위. wide 면 가용 범위 전부(카메라에 보이는 곳). → (c, R, 정보)"""
    rejected, axis_x = 0, arm.fk([0, 0, 0, 0], 'link2')[0, 3]
    for _ in range(400):
        if wide:   # 면적에 고르게: 반지름은 제곱근으로 뽑음
            r = np.sqrt(rng.uniform(WIDE_R[0] ** 2, WIDE_R[1] ** 2)); phi = np.radians(rng.uniform(-WIDE_PHI, WIDE_PHI))
            c = np.array([axis_x + r * np.cos(phi), r * np.sin(phi), FACES['z'][1] + 0.001])
            if c[0] < 0.11 or not in_view(arm, c):   # 차체 앞면 x 0.069: 종이팩 반경 3 cm + 1 cm 떨어뜨림
                continue
        else:
            c = np.array([rng.uniform(*FSM_X), rng.uniform(*FSM_Y), FACES['z'][1] + 0.001])
        yaw = rng.uniform(-np.pi, np.pi); R = Rz(yaw)
        ok, why = T.smooth(arm, c, R, np.random.default_rng(rng.integers(1 << 31)), tries=10)
        if ok:
            return c, R, dict(face='z', pose='upright', yaw_deg=round(float(np.degrees(yaw)), 1), yaw_rejected=rejected,
                              phi_deg=round(float(np.degrees(np.arctan2(c[1], c[0] - axis_x))), 1))
        rejected += 1
    raise RuntimeError(f'집을 수 있는 배치를 못 찾음({why})')


BINS = [(-30 + 10 * i, -20 + 10 * i) for i in range(6)]          # 각도 6구간
CLASSES = [['z'], ['y', '-y'], ['z'], ['x', '-x']]               # 서 있음 : 납작 누움 : 옆면 누움 = 2 : 1 : 1


def schedule(n, faces=None):
    """배치 k → (자세, 각도 구간). 자세 종류마다 각도 구간을 차례로 돌아 고르게 채움"""
    out, seen = [], {}
    for k in range(n):
        cls = [faces] if faces else CLASSES
        group = cls[k % len(cls)]
        j = seen.get(id(group), 0); seen[id(group)] = j + 1
        out.append((group[j % len(group)], BINS[(j // len(group)) % len(BINS)]))
    return out


def wait_log(path, marks, timeout, proc):
    t0 = time.time()
    while time.time() - t0 < timeout:
        txt = open(path, errors='ignore').read() if os.path.exists(path) else ''
        for m in marks:
            if m in txt:
                return m
        if proc.poll() is not None:
            return 'exited'
        time.sleep(1)
    return 'timeout'


def stop(procs):
    for p in reversed(procs):                     # move_group → bringup → Isaac
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(timeout=60)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL); p.wait()


def run_pose(k, c, R, a, logdir):
    w = np.array(T.ROBOT_XY + (0,)) + c
    q = R_to_quat(R)
    if os.path.exists('/tmp/vopencr'):
        os.remove('/tmp/vopencr')
    env = dict(os.environ)
    L = {n: os.path.join(logdir, f'{k:03d}_{n}.log') for n in ('isaac', 'bringup', 'movegroup', 'teacher')}
    procs = []
    try:
        procs.append(subprocess.Popen([ISAAC_PY, 'sim/run_virtual.py', 'sim/pick_paper.usda', '--headless', '--carton',
                                       *map(str, [*w, *q])], cwd=SIM, env=env, stdout=open(L['isaac'], 'w'),
                                      stderr=subprocess.STDOUT, start_new_session=True))
        if wait_log(L['isaac'], ['SIM READY'], 300, procs[-1]) != 'SIM READY':
            return 'isaac'
        procs.append(subprocess.Popen(['ros2', 'launch', 'waffle_bringup', 'robot.launch.py', 'mode:=virtual'], env=env,
                                      stdout=open(L['bringup'], 'w'), stderr=subprocess.STDOUT, start_new_session=True))
        if wait_log(L['bringup'], ['BRINGUP READY', 'FAIL'], 180, procs[-1]) != 'BRINGUP READY':
            return 'bringup'
        procs.append(subprocess.Popen(['ros2', 'launch', 'waffle_bringup', 'move_group.launch.py', 'use_sim_time:=true',
                                       'rviz:=false'], env=env, stdout=open(L['movegroup'], 'w'),
                                      stderr=subprocess.STDOUT, start_new_session=True))
        mark = 'initialize move group sequence action'   # Lyrical move_group의 마지막 기동 줄(Pilz sequence capability)
        if a.style == 'smooth':                      # smooth 는 MoveIt 없이 궤적을 직접 보냄
            pass
        elif wait_log(L['movegroup'], [mark], 120, procs[-1]) != mark:
            return 'move_group'
        time.sleep(3)
        rc = subprocess.run([sys.executable, os.path.join(T.HERE, 'sim_teacher.py'), '--episodes', str(a.per_pose),
                             '--out', a.out, '--style', a.style, '--seed', str(a.seed * 1000 + k)], env=env, stdout=open(L['teacher'], 'w'), stderr=subprocess.STDOUT).returncode
        return 'ok' if rc == 0 else f'teacher rc={rc}'
    finally:
        stop(procs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--poses', type=int, default=1, help='배치 수(배치마다 Isaac 재시작)')
    ap.add_argument('--per-pose', type=int, default=3, help='배치당 녹화 회차')
    ap.add_argument('--face', choices=list(FACES), help='이 자세만(z = 서 있음). 없으면 5개 고르게')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--wide', action='store_true', help='smooth: FSM 자리 대신 가용 범위 전부(카메라에 보이는 곳)')
    ap.add_argument('--style', choices=['scripted', 'smooth'], default='scripted', help='sim_teacher 시범 방식(smooth는 --face z)')
    ap.add_argument('--out', default=os.path.expanduser('~/autobot_data/demos_sim'))
    ap.add_argument('--urdf', default=os.path.join(SIM, 'model/waffle.urdf'))
    ap.add_argument('--plan-only', action='store_true', help='배치만 뽑아 출력')
    a = ap.parse_args()
    busy = subprocess.run(['pgrep', '-f', 'sim/run_virtual.py'], capture_output=True, text=True).stdout.split()
    if busy and not a.plan_only:   # 가상 봇은 한 PC에 하나(PTY /tmp/vopencr, ROS domain 공유)
        sys.exit(f'이미 run_virtual 실행 중(pid {" ".join(busy)}): 끄고 다시')
    rng = np.random.default_rng(a.seed)
    arm = T.Arm(open(a.urdf).read())
    axis_x = arm.fk([0, 0, 0, 0], 'link2')[0, 3]
    plan_k = schedule(a.poses, [a.face] if a.face else None)
    logdir = os.path.join(a.out, 'collect_logs', time.strftime('%m%d_%H%M%S')); os.makedirs(logdir, exist_ok=True)
    for k, (face, phi_bin) in enumerate(plan_k):
        try:
            c, R, info = sample_fsm(rng, arm, a.wide) if a.style == 'smooth' else sample(rng, arm, face, axis_x, phi_bin)
        except RuntimeError as e:                    # 이 구간에서 못 잡는 자세: 건너뜀
            print(f'[{k}] 건너뜀: {e}', flush=True); continue
        print(f'[{k}] {info} base ({c[0]:.3f}, {c[1]:+.3f}, {c[2]:.4f})', flush=True)
        if a.plan_only:
            continue
        if os.path.exists(STOP):
            print(f'{STOP} 있음: 중단', flush=True); break
        t0 = time.time(); res = run_pose(k, c, R, a, logdir)
        with open(os.path.join(logdir, 'poses.jsonl'), 'a') as f:
            f.write(json.dumps(dict(k=k, result=res, base_xyz=c.round(4).tolist(), R=R.round(4).tolist(),
                                    s=round(time.time() - t0), **info)) + '\n')
        print(f'    → {res} ({time.time() - t0:.0f} s), 로그 {logdir}', flush=True)


if __name__ == '__main__':
    main()
