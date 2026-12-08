#!/usr/bin/env python3
"""adapter_v3.py : SmolVLA 4차원(관절 4, 그리퍼 없음) 원출력 → 팔 명령 변환·검사 (ROS 의존 없음).

어댑터 v1.0-4d (12/8, 학습 결과를 보기 전에 데이터만 보고 정함. 바꾸면 새 버전):
  대상: v3 teleop 데이터(리더-팔로워, `--robot team` 관절 기준, 10 fps), VLA = 접근 전용
  - 관절 범위: teleop_v3_2(말차 4종 293ep, 14,826 frames) state·action 최소/최대 ± 0.10 rad 밖이면 거부
  - 1스텝(0.1 s 분량) 이동: t0는 측정 state 대비 > 0.30 rad, t≥1은 직전 스텝 대비 > 0.20 rad 이면 거부
      근거: 데이터 |Δaction| 최대 0.27(p99.9 0.15), |action−state| 최대 0.27
  - 작업 영역: FK 그리퍼 끝 높이(base_footprint 기준) < 0.030 m 이면 거부 (데이터 최저 0.039)
  - NaN/inf 거부. 그리퍼 값은 다루지 않음(닫기·들기는 스크립트)
  ❗확인 필요: FK는 URDF 기준(adapter.py v0.2와 같음). `--robot team` 보정(joint1 +90°, joint4 −0.733)이
     URDF와 같은 기준인지 미확인 → 높이 한계는 "같은 FK로 계산한 데이터 범위" 기준(상대 검사)으로만 의미가 있음

단독 실행:
  python adapter_v3.py                       # 자체 시험(시작 자세 통과, 범위 밖·급이동 거부)
"""
import numpy as np

ADAPTER = 'v1.0-4d'
ARM = ['joint1', 'joint2', 'joint3', 'joint4']
NAMES = ARM
START_POSE = np.array([0.0, -0.446, -1.072, 1.985])
DATA_REF = 'teleop_v3_2 (293ep, 14826 frames)'
MARGIN = 0.10
_DMIN = np.array([-0.637, -0.969, -1.744, -1.157])   # state·action 최소 (12/8 parquet 확인)
_DMAX = np.array([0.653, 1.505, 1.108, 2.077])       # state·action 최대
LIM = {n: (float(_DMIN[i] - MARGIN), float(_DMAX[i] + MARGIN)) for i, n in enumerate(ARM)}
MAX_STEP0 = 0.30   # t0: 측정 state 대비
MAX_STEP = 0.20    # t≥1: 직전 스텝 대비
EE_Z_MIN = 0.030   # m


def _ry(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def fk(q):
    """q = [joint1..4] (rad) → end_effector [x, y, z] (m, base_footprint 기준). adapter.py v0.2와 같은 식."""
    p = np.array([-0.092 + 0.012, 0.0, 0.010 + 0.091 + 0.017])
    R = _rz(q[0])
    p = p + R @ [0, 0, 0.0595]; R = R @ _ry(q[1])
    p = p + R @ [0.024, 0, 0.128]; R = R @ _ry(q[2])
    p = p + R @ [0.124, 0, 0]; R = R @ _ry(q[3])
    return p + R @ [0.126, 0, 0]


def adapt(raw, state):
    """raw [T,4] 원출력, state [4] 측정값 → (cmd [T,4] 변환값, ok, 거부 사유 목록, 메모 목록).

    변환은 항등(관절 rad 그대로). 검사에 걸리면 cmd를 전송하지 말 것.
    """
    raw = np.asarray(raw, dtype=np.float64)
    reasons, notes = [], []
    if raw.ndim != 2 or raw.shape[1] != 4:
        return raw, False, [f'원출력 모양 {list(raw.shape)} ≠ [T,4]'], notes
    state = np.asarray(state, dtype=np.float64)[:4]
    cmd, prev, zmin = raw.copy(), state, np.inf
    for t, a in enumerate(raw):
        if not np.all(np.isfinite(a)):
            reasons.append(f't{t} NaN/inf'); break
        lim_step = MAX_STEP0 if t == 0 else MAX_STEP
        for i, n in enumerate(ARM):
            lo, hi = LIM[n]
            if not lo <= a[i] <= hi:
                reasons.append(f't{t} {n}={a[i]:+.3f} 범위({lo:+.3f}~{hi:+.3f}) 밖')
            if abs(a[i] - prev[i]) > lim_step:
                reasons.append(f't{t} {n} 이동 {abs(a[i] - prev[i]):.3f} > {lim_step}')
        z = fk(a)[2]
        zmin = min(zmin, z)
        if z < EE_Z_MIN:
            reasons.append(f't{t} 그리퍼 끝 높이 {z:.3f} m < {EE_Z_MIN}')
        prev = a
    if np.isfinite(zmin):
        notes.append(f'ee_z_min {zmin:.3f}')
    if len(raw) and np.all(np.isfinite(raw[-1])):
        notes.append('ee_end ' + ' '.join(f'{v:.3f}' for v in fk(raw[-1])))
    return cmd, not reasons, reasons, notes


def _selftest():
    s = START_POSE.copy()
    _, ok, r, n = adapt(np.tile(s, (5, 1)), s)
    print('시작 자세 유지 통과:', ok, n)
    bad = np.tile(s, (3, 1)); bad[1, 0] = 0.9
    _, ok, r, _ = adapt(bad, s)
    print('joint1 범위 밖 거부:', not ok, r[:2])
    jump = np.tile(s, (3, 1)); jump[2, 1] += 0.25
    _, ok, r, _ = adapt(jump, s)
    print('급이동 거부:', not ok, r[:1])
    _, ok, r, _ = adapt(np.zeros((3, 5)), s)
    print('5차원 거부:', not ok, r)
    print('LIM:', {k: tuple(round(x, 3) for x in v) for k, v in LIM.items()})


if __name__ == '__main__':
    _selftest()
