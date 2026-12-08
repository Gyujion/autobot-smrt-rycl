#!/usr/bin/env python3
"""adapter.py : SmolVLA 원출력 → 로봇 명령 변환·검사 (ROS 의존 없음, vla_run·dryrun_offline 공용).

어댑터 v0.2 (12/4, v0.1 실물 결과를 본 뒤 정함 → 새 버전):
  - 관절: demo_pick 과 같은 한계(교집합 안쪽 0.03 rad) 밖이면 거부, 1스텝 이동 > 0.1 rad 거부      (v0.1 그대로)
  - 그리퍼: 원출력이 한계 ±0.0015 m 밖이면 거부. 명령은 2값(원출력 < 0.010 → 닫기 -0.001, 아니면 열기 0.0189) (v0.1 그대로)
  - [추가] 작업 영역: FK로 end_effector 높이(base_footprint 기준) < 0.152 m 이면 거부
    근거: can_v1 궤적 전체(action·state, 6 에피소드) 최저 0.1612 m − 여유 약 0.01 (12/4 parquet 확인).
          12/4 practice A·C 회차가 0.133·0.141 m까지 내려감(데이터 밖). replay 시 A c7·C c2에서 거부됨
    누운 캔 데이터가 생기면 새 버전에서 다시 정함

FK: 팀 model/waffle.urdf 값(핸드오프 v7 2-2). can_v1 닫는 자세로 0.164~0.167 m 재현 확인.

단독 실행:
  python adapter.py                         # FK 자체 시험
  python adapter.py --replay ~/autobot_data/vla_runs/vla_1204_*.jsonl   # 기록된 원출력을 v0.2로 다시 검사(전송 없음)
"""
import numpy as np

ADAPTER = 'v0.2'
ARM = ['joint1', 'joint2', 'joint3', 'joint4']
GRIP = 'gripper_left_joint'
NAMES = ARM + [GRIP]
M = 0.03
LIM = {'joint1': (-2.827 + M, 2.827 - M), 'joint2': (-1.791 + M, 1.571 - M),     # demo_pick.py 와 동일
       'joint3': (-1.830 + M, 1.382 - M), 'joint4': (-1.530 + M, 2.180 - M),
       GRIP: (-0.0063, 0.019)}
GRIP_TOL = 0.0015
GRIP_THR, GRIP_OPEN, GRIP_CLOSE = 0.010, 0.0189, -0.001
MAX_STEP = 0.1
EE_Z_MIN = 0.152   # m, base_footprint 기준 end_effector 높이 하한


def _ry(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def fk(q):
    """q = [joint1..4] (rad) → end_effector 위치 [x, y, z] (m, base_footprint 기준)."""
    p = np.array([-0.092 + 0.012, 0.0, 0.010 + 0.091 + 0.017])   # footprint→base_link→link1→joint1
    R = _rz(q[0])
    p = p + R @ [0, 0, 0.0595]; R = R @ _ry(q[1])                # joint2
    p = p + R @ [0.024, 0, 0.128]; R = R @ _ry(q[2])             # joint3
    p = p + R @ [0.124, 0, 0]; R = R @ _ry(q[3])                 # joint4
    return p + R @ [0.126, 0, 0]                                 # end_effector


# 종이팩 시뮬 정책(paper_sim_v1)용 시험 설정. 기본은 위의 캔 v0.2 그대로이고, use_profile()로만 바뀜.
# 높이 하한 = 학습 데이터 action의 손끝 최저(서 있음 0.062, 누움 0.023 m)에서 약간 아래. 그리퍼는 시뮬 정책이 0.0229까지
# 열라고 내므로 범위 검사만 넓히고, 실물 열림 명령은 팀 한계 0.0189 그대로(2값: 원출력 < 0.018 → 닫기)
PROFILES = {'paper-upright': dict(ee_z_min=0.055, grip_hi=0.0225, grip_thr=0.018),
            'paper-lying': dict(ee_z_min=0.020, grip_hi=0.0225, grip_thr=0.018),
            # sim VLA approach dataset (sim_vla_v1, arm only, 4 values): actions go down to ee z 0.0251 m (lying objects
            # from above), so 5 mm below that; the gripper is opened once before and left to the grasp algorithm
            # joint limits = the hard stops (no 0.03 margin): START_POSE has joint3 -1.072 and the data -1.08 (hard stop)
            'approach': dict(ee_z_min=0.020, grip_hi=0.0225, grip_thr=0.018, margin=0.0)}
HARD = {'joint1': (-2.827, 2.827), 'joint2': (-1.791, 1.571), 'joint3': (-1.080, 1.382), 'joint4': (-1.500, 2.042)}


PLANNER = None   # 'approach': sim_vla_plan.Planner for the arm-body collision check (loaded by use_profile)


def adapt_approach(raw, state, max_step=MAX_STEP, margin=0.005):
    """어댑터 v0.3 'approach' (sim_vla_v1 정책, 팔 4개). 동작은 느슨하게, 충돌은 엄격하게:
    - 관절 한계 밖 → 한계 안쪽 margin으로 자름(거부 안 함)
    - 한 칸 이동 > max_step → max_step으로 자름(속도 제한, 거부 안 함). 첫 칸은 측정 관절값 기준
    - 팔 몸체(link3~5, 손목 브래킷, 카메라, 손가락)가 바닥(3 mm) 또는 차체·Pi 카메라에 닿으면 거부.
      각 칸과 칸 사이 중간 자세를 검사(sim_vla_plan 의 URDF 충돌 상자, 교사 궤적 검사와 같은 형상)
    → (cmd [T,4], ok, 거부 사유, 메모)"""
    cmd, reasons, notes, prev = [], [], [], np.asarray(state[:4], float)
    lo = np.array([HARD[n][0] for n in ARM]) + margin
    hi = np.array([HARD[n][1] for n in ARM]) - margin
    n_lim = n_step = 0
    for t, a in enumerate(np.asarray(raw, float)[:, :4]):
        if not np.all(np.isfinite(a)):
            reasons.append(f't{t} NaN/inf'); break
        c = np.clip(a, lo, hi); n_lim += bool(np.any(c != a))
        d = np.clip(c - prev, -max_step, max_step); n_step += bool(np.any(d != c - prev))
        c = prev + d
        for q in (prev + d / 2, c):
            hit = PLANNER.robot_hit(q)
            if hit:
                reasons.append(f't{t} 몸체 충돌: {hit}'); break
        if reasons:
            break
        cmd.append(c); prev = c
    if n_lim:
        notes.append(f'관절 한계로 자름 {n_lim}칸')
    if n_step:
        notes.append(f'속도 제한으로 자름 {n_step}칸')
    return np.array(cmd), not reasons, reasons, notes


def use_profile(task, name=None):
    """명령문으로 시험 설정 선택(종이팩만, name을 주면 그 설정). 바뀐 어댑터 이름을 돌려줌"""
    global EE_Z_MIN, GRIP_THR, ADAPTER
    name = name or ('paper-lying' if 'lying' in task else 'paper-upright')
    p = PROFILES[name]
    EE_Z_MIN, GRIP_THR = p['ee_z_min'], p['grip_thr']
    m = p.get('margin', M)
    LIM.update({n: (lo + m, hi - m) for n, (lo, hi) in HARD.items()})
    if name == 'approach':
        global PLANNER
        import sim_vla_plan
        PLANNER = sim_vla_plan.Planner()
        ADAPTER = 'v0.3-approach'
        return ADAPTER
    LIM[GRIP] = (LIM[GRIP][0], p['grip_hi'])
    ADAPTER = f'v0.2-{name}'
    return ADAPTER


def adapt(raw, state):
    if PLANNER is not None:
        return adapt_approach(raw, state)
    return adapt_v02(raw, state)


def adapt_v02(raw, state):
    """raw [T,5] 원출력, state [5] 측정값 → (cmd [T,5] 변환값, ok, 거부 사유, 메모). 팔만 내는 정책([T,4])은 그리퍼 검사 없음"""
    cmd, reasons, notes, prev = np.array(raw, dtype=np.float64).copy(), [], [], state
    zmin = np.inf
    for t, a in enumerate(raw):
        if not np.all(np.isfinite(a)):
            reasons.append(f't{t} NaN/inf'); break
        for i, n in enumerate(ARM):
            lo, hi = LIM[n]
            if not lo <= a[i] <= hi:
                reasons.append(f't{t} {n}={a[i]:+.4f} 범위({lo:+.3f}~{hi:+.3f}) 밖')
            if abs(a[i] - prev[i]) > MAX_STEP:
                reasons.append(f't{t} {n} 이동 {abs(a[i] - prev[i]):.3f} > {MAX_STEP}')
        z = fk(a[:4])[2]
        zmin = min(zmin, z)
        if z < EE_Z_MIN:
            reasons.append(f't{t} 그리퍼 끝 높이 {z:.3f} m < {EE_Z_MIN}')
        if len(a) < 5:
            prev = a; continue
        lo, hi = LIM[GRIP]
        if not lo - GRIP_TOL <= a[4] <= hi + GRIP_TOL:
            reasons.append(f't{t} {GRIP}={a[4]:+.4f} 범위 밖(허용 ±{GRIP_TOL})')
        cmd[t, 4] = GRIP_CLOSE if a[4] < GRIP_THR else GRIP_OPEN
        prev = a
    if cmd.shape[1] > 4 and cmd[0, 4] != cmd[-1, 4]:
        notes.append(f'그리퍼 전환 {cmd[0, 4]:+.4f}→{cmd[-1, 4]:+.4f}')
    if np.isfinite(zmin):
        notes.append(f'ee_z_min {zmin:.3f}')
    return cmd, not reasons, reasons, notes


def _selftest():
    for q, lo, hi in [([0, 0.824, -0.834, 0.709], 0.160, 0.172), ([0, 0.840, -0.847, 0.713], 0.160, 0.172)]:
        z = fk(q)[2]
        print(f'FK {q} → z {z:.4f} m', 'OK' if lo <= z <= hi else '확인 필요(데이터 0.162~0.170)')
    s = np.array([0, 0.824, -0.834, 0.709, 0.0189])
    low = np.array([[0, 0.90, -0.834, 0.709, 0.0189]])           # joint2를 더 숙임 → 낮아짐
    _, ok, r, n = adapt(low, s)
    print('낮은 자세 거부:', not ok, r[:1], n)


def _replay(paths):
    import glob, json, os
    files = sorted({f for p in paths for f in glob.glob(os.path.expanduser(p))})
    for fp in files:
        for line in open(fp):
            rec = json.loads(line)
            if 'raw_chunk' not in rec:
                continue
            k = len(rec['cmd_exec'])
            _, ok, r, n = adapt(np.array(rec['raw_chunk'])[:k], np.array(rec['state']))
            print(f"{rec['run_id']} c{rec['chunk']}  {rec.get('adapter')} ok={rec['ok']} → {ADAPTER} ok={ok}  "
                  f"{[x for x in n if x.startswith('ee_z')]}" + (f'  {r[0]}' if r else ''))


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('--replay', nargs='*')
    a = ap.parse_args()
    _replay(a.replay) if a.replay else _selftest()
