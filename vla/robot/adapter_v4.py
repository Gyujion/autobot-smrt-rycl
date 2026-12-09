#!/usr/bin/env python3
"""adapter_v4.py : SmolVLA 4차원(관절 4, 그리퍼 없음) 원출력 → ROS 팔 명령 변환·검사 (ROS 의존 없음).

어댑터 v1.2-4d (12/9 11:30) = v1.1-4d + 0) 평활화. smooth=1이면 v1.1-4d와 같음
  v1.2 추가 근거(연습 p06·p08 기록 재계산): 원출력 20스텝 안에 관절 방향 반전 13~31회(스텝 0.03~0.37 rad)
    → 실물 떨림(선 캔 손목 전환 구간), 선 물체 속도 거부(p07). 이동평균 5스텝(앞은 현재 state로 채움)이면
    반전 0~2회, 최대 스텝 0.367→0.121 rad, 20스텝 끝점 차이 ≤ 0.4 cm
  0) 평활화: 원출력 50스텝 전체(team)에 이동평균(창 smooth, 기본 5). 앞쪽은 현재 state(team)로, 끝은 마지막 값으로 채움
     → 이후 검사는 평활화된 값으로. 원출력은 그대로 기록
(아래 1~5는 v1.1-4d, 실물 시험 전에 데이터·URDF만 보고 정함)
  대상: teleop_v4_0 (4개 조 공동 1054회, 68,567 frames, 10 fps, LogiCat `team` 관절 기준) → 실행 pa24(ROS 실제 각도)
  1) 좌표 보정: ROS 실제 = team + OFFSET, OFFSET = [+0.023, −0.014, +0.023, +0.056] rad
       근거: 12/8 pa24 옛 영점 기준 계산. 데이터 시작 평균 [0.001, −0.447, −1.061, 1.987] + OFFSET
             ≈ ROS 시작 자세 [0, −0.46, −1.05, 2.04]로 맞음. ❗다른 조 로봇도 같은 arm_homing 기준인지 확인 필요
       모델 입력 state = ROS 측정 − OFFSET, 원출력(team) + OFFSET = ROS 명령
  2) 관절 범위(ROS 기준): [데이터 최소−0.03, 최대+0.03] + OFFSET 과 [URDF lower+0.02, upper−0.02]의 교집합 밖이면 거부
       데이터(team) state·action 최소 [−0.730, −1.163, −2.134, −1.396] / 최대 [0.819, 1.663, 1.289, 2.190] (12/9 parquet)
       URDF 한계는 실행 중인 로봇의 /robot_description(develop, PR #40)에서 읽음 → 컨트롤러가 실제로 거는 한계와 같음
  3) 속도(실제 실행 시간 기준): 스텝 간 |Δ| / dt_exec > 1.5 rad/s 이면 거부 (dt_exec = 0.1 s / speed)
       근거: 데이터 |Δaction| p99.9 [0.094, 0.151, 0.229, 0.223] rad/0.1 s → 0.5배속 실행 시 최대 약 1.15 rad/s
       t0(첫 스텝)은 측정 state 대비 > 0.45 rad 이면 거부 (데이터 |action−state| p99.9 최대 0.40)
  4) 작업 영역: FK 그리퍼 끝 높이(base_footprint 기준) < 0.030 m 이면 거부 (v1.0과 같음)
  5) NaN/inf 거부. joint3 < −1.40은 거부 아님, 메모만 남김(충돌 검사 밖 구간 → 저속·손 대기)

단독 실행:
  python adapter_v4.py        # 자체 시험(가짜 URDF 한계로)
"""
import re
import xml.etree.ElementTree as ET

import numpy as np

ADAPTER = 'v1.2-4d'
SMOOTH = 5
ARM = ['joint1', 'joint2', 'joint3', 'joint4']
OFFSET = np.array([0.023, -0.014, 0.023, 0.056])           # ROS 실제 − team
START_POSE_ROS = np.array([0.0, -0.46, -1.05, 2.04])       # 시작 자세 = 인식 자세(ROS 실제 각도)
DATA_REF = 'teleop_v4_0 (1054ep, 68567 frames)'
_DMIN = np.array([-0.730, -1.163, -2.134, -1.396])         # team 기준
_DMAX = np.array([0.819, 1.663, 1.289, 2.190])
DATA_MARGIN = 0.03
URDF_MARGIN = 0.02
VMAX = 1.5          # rad/s, 실제 실행 시간 기준
MAX_STEP0 = 0.45    # rad, 첫 스텝 vs 측정 state
EE_Z_MIN = 0.030    # m
J3_WATCH = -1.40    # rad, 충돌 검사 밖 구간(메모)
TASK_RE = re.compile(r'^pick up the (standing|lying) (can|bottle|carton)$')   # 명세 v1.2


def urdf_limits(urdf_xml):
    """URDF 문자열 → {joint: (lower, upper)} (joint1~4)."""
    root = ET.fromstring(urdf_xml)
    out = {}
    for j in root.findall('joint'):
        n, l = j.get('name'), j.find('limit')
        if n in ARM and l is not None:
            out[n] = (float(l.get('lower')), float(l.get('upper')))
    missing = [n for n in ARM if n not in out]
    if missing:
        raise ValueError(f'URDF에 한계 없음: {missing}')
    return out


def make_limits(urdf_lims):
    """데이터 범위(ROS 기준으로 옮김) ∩ URDF 한계(여유 0.02) → {joint: (lo, hi)}."""
    lim = {}
    for i, n in enumerate(ARM):
        dlo, dhi = _DMIN[i] - DATA_MARGIN + OFFSET[i], _DMAX[i] + DATA_MARGIN + OFFSET[i]
        ulo, uhi = urdf_lims[n][0] + URDF_MARGIN, urdf_lims[n][1] - URDF_MARGIN
        lo, hi = max(dlo, ulo), min(dhi, uhi)
        if lo >= hi:
            raise ValueError(f'{n} 허용 범위 없음(데이터 {dlo:.3f}~{dhi:.3f}, URDF {ulo:.3f}~{uhi:.3f})')
        lim[n] = (float(lo), float(hi))
    return lim


def _ry(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def fk(q):
    """q = joint1..4 (rad, ROS 실제) → end_effector [x, y, z] (m, base_footprint). model/waffle.urdf 체인."""
    p = np.array([-0.092 + 0.012, 0.0, 0.010 + 0.091 + 0.017])
    R = _rz(q[0])
    p = p + R @ [0, 0, 0.0595]; R = R @ _ry(q[1])
    p = p + R @ [0.024, 0, 0.128]; R = R @ _ry(q[2])
    p = p + R @ [0.124, 0, 0]; R = R @ _ry(q[3])
    return p + R @ [0.126, 0, 0]


def to_model_state(state_ros, offset=True):
    return np.asarray(state_ros, dtype=np.float64)[:4] - (OFFSET if offset else 0.0)


def adapter_name(smooth):
    return ADAPTER if smooth > 1 else 'v1.1-4d'


def smooth_chunk(raw, state_model, w):
    """raw [T,4](team) 이동평균. 앞은 현재 state(team), 끝은 마지막 값으로 채움 → 길이 T 유지."""
    raw = np.asarray(raw, dtype=np.float64)
    if w <= 1 or raw.ndim != 2 or raw.shape[1] != 4 or len(raw) == 0:
        return raw
    h = w // 2
    x = np.vstack([np.repeat(np.asarray(state_model, dtype=np.float64)[None, :4], h, 0), raw,
                   np.repeat(raw[-1:], h, 0)])
    k = np.ones(w) / w
    return np.stack([np.convolve(x[:, j], k, 'valid') for j in range(4)], 1)[:len(raw)]


def adapt(raw, state_ros, dt_exec, lim, offset=True):
    """raw [T,4] (평활화 뒤) 원출력(team), state_ros [4] 측정값(ROS), dt_exec 실행 스텝 간격(s), lim make_limits 결과
    → (cmd [T,4] ROS 명령, ok, 거부 사유 목록, 메모 목록). 검사에 걸리면 cmd를 전송하지 말 것."""
    raw = np.asarray(raw, dtype=np.float64)
    reasons, notes = [], []
    if raw.ndim != 2 or raw.shape[1] != 4:
        return raw, False, [f'원출력 모양 {list(raw.shape)} ≠ [T,4]'], notes
    cmd = raw + (OFFSET if offset else 0.0)
    prev = np.asarray(state_ros, dtype=np.float64)[:4]
    zmin, vmax_seen, j3min = np.inf, 0.0, np.inf
    for t, a in enumerate(cmd):
        if not np.all(np.isfinite(a)):
            reasons.append(f't{t} NaN/inf'); break
        for i, n in enumerate(ARM):
            lo, hi = lim[n]
            if not lo <= a[i] <= hi:
                reasons.append(f't{t} {n}={a[i]:+.3f} 범위({lo:+.3f}~{hi:+.3f}) 밖')
            d = abs(a[i] - prev[i])
            if t == 0:
                if d > MAX_STEP0:
                    reasons.append(f't0 {n} 측정값 대비 {d:.3f} > {MAX_STEP0} rad')
            else:
                v = d / dt_exec
                vmax_seen = max(vmax_seen, v)
                if v > VMAX:
                    reasons.append(f't{t} {n} 속도 {v:.2f} > {VMAX} rad/s')
        z = fk(a)[2]
        zmin, j3min = min(zmin, z), min(j3min, a[2])
        if z < EE_Z_MIN:
            reasons.append(f't{t} 그리퍼 끝 높이 {z:.3f} m < {EE_Z_MIN}')
        prev = a
    if np.isfinite(zmin):
        notes.append(f'ee_z_min {zmin:.3f}')
        notes.append(f'vmax {vmax_seen:.2f} rad/s')
    if j3min < J3_WATCH:
        notes.append(f'joint3 {j3min:+.3f} < {J3_WATCH} (충돌 검사 밖, 관찰)')
    if len(cmd) and np.all(np.isfinite(cmd[-1])):
        notes.append('ee_end ' + ' '.join(f'{v:.3f}' for v in fk(cmd[-1])))
    return cmd, not reasons, reasons, notes


def tool_dir(q):
    """손끝이 향하는 방향(단위 벡터, base_footprint). FK 마지막 링크의 x축 = Rz(q1)·Ry(q2+q3+q4)·[1,0,0]"""
    sp = q[1] + q[2] + q[3]
    return _rz(q[0]) @ np.array([np.cos(sp), 0.0, -np.sin(sp)])


def retract_path(q, dist, n=6, lim=None, raise_m=0.0):
    """접근 끝 자세 q에서 손끝 반대 방향으로 dist(m) 뒤로, 그리고 바닥 기준 위로 raise_m(m) 옮긴 경로(관절, n점).
    손 기울기(q2+q3+q4)와 q1은 유지(위·뒤 이동은 팔 평면 안이라 q1 그대로 가능).
    q2·q3만 뉴턴법으로 풀고 q4 = 기울기 − q2 − q3. 반환 (경로 [n,4], 최대 위치 오차 m). 못 풀면 ValueError."""
    q = np.asarray(q, dtype=np.float64)
    p0, sp = fk(q), q[1] + q[2] + q[3]
    d = tool_dir(q) * dist - np.array([0.0, 0.0, raise_m])   # 목표 = p0 − d
    dist = 1.0
    path, cur, err_max = [], q.copy(), 0.0
    for k in range(1, n + 1):
        target = p0 - d * dist * k / n
        x = cur[1:3].copy()
        for _ in range(50):
            qq = np.array([q[0], x[0], x[1], sp - x[0] - x[1]])
            e = (fk(qq) - target)[[0, 2]]
            if np.linalg.norm(e) < 1e-5:
                break
            J = np.zeros((2, 2))
            for j in range(2):
                dx = np.zeros(2); dx[j] = 1e-5
                qd = np.array([q[0], x[0] + dx[0], x[1] + dx[1], sp - x[0] - dx[0] - x[1] - dx[1]])
                J[:, j] = ((fk(qd) - target)[[0, 2]] - e) / 1e-5
            x = x - np.linalg.lstsq(J, e, rcond=None)[0]
        cur = np.array([q[0], x[0], x[1], sp - x[0] - x[1]])
        err = float(np.linalg.norm(fk(cur) - target))
        err_max = max(err_max, err)
        if err > 0.002:
            raise ValueError(f'후퇴 IK 실패({k}/{n}점, 오차 {err * 100:.1f} cm)')
        if lim is not None:
            for i, nm in enumerate(ARM):
                lo, hi = lim[nm]
                if not lo <= cur[i] <= hi:
                    raise ValueError(f'후퇴 경로 {nm}={cur[i]:+.3f} 범위({lo:+.3f}~{hi:+.3f}) 밖')
        if fk(cur)[2] < EE_Z_MIN:
            raise ValueError(f'후퇴 경로 손끝 높이 {fk(cur)[2]:.3f} m < {EE_Z_MIN}')
        path.append(cur)
    return np.array(path), err_max


def _selftest():
    fake = {'joint1': (-2.827, 2.827), 'joint2': (-2.1, 1.571), 'joint3': (-1.83, 1.55), 'joint4': (-1.53, 2.18)}
    lim = make_limits(fake)
    print('LIM(가짜 URDF):', {k: tuple(round(x, 3) for x in v) for k, v in lim.items()})
    s = START_POSE_ROS.copy()
    team = s - OFFSET
    _, ok, r, n = adapt(np.tile(team, (5, 1)), s, 0.2, lim)
    print('시작 자세 유지 통과:', ok, r[:1], n)
    bad = np.tile(team, (3, 1)); bad[1, 0] = 1.2
    _, ok, r, _ = adapt(bad, s, 0.2, lim)
    print('joint1 범위 밖 거부:', not ok, r[:1])
    fast = np.tile(team, (3, 1)); fast[2, 1] += 0.35          # 0.35 rad / 0.2 s = 1.75 rad/s
    _, ok, r, _ = adapt(fast, s, 0.2, lim)
    print('속도 초과 거부(0.5배속):', not ok, r[:1])
    slow = np.tile(team, (3, 1)); slow[2, 1] += 0.25          # 1.25 rad/s
    _, ok, r, _ = adapt(slow, s, 0.2, lim)
    print('0.25 rad/스텝 통과(0.5배속):', ok, r[:1])
    _, ok, r, _ = adapt(slow, s, 0.1, lim)
    print('같은 출력 1.0배속 거부:', not ok, r[:1])
    _, ok, r, _ = adapt(np.zeros((3, 5)), s, 0.2, lim)
    print('5차원 거부:', not ok, r)
    rng = np.random.default_rng(0)
    noisy = np.tile(team, (20, 1)) + rng.normal(0, 0.05, (20, 4))
    sm = smooth_chunk(noisy, team, SMOOTH)
    print('평활화 스텝 최대:', np.abs(np.diff(noisy, axis=0)).max().round(3), '→', np.abs(np.diff(sm, axis=0)).max().round(3),
          '길이', sm.shape)
    qa = np.array([0.235, 0.671, 0.17, -0.734])     # p_1209_31 선 병 접근 끝(ROS)
    path, err = retract_path(qa, 0.03, lim=lim)
    print('후퇴 3 cm: 끝 관절', path[-1].round(3).tolist(), '이동', round(float(np.linalg.norm(fk(path[-1]) - fk(qa))) * 100, 2),
          'cm, 손끝 방향 변화', round(float(np.degrees(np.arccos(np.clip(tool_dir(qa) @ tool_dir(path[-1]), -1, 1)))), 2), '도')
    print('명령문 검사:', bool(TASK_RE.match('pick up the lying bottle')), bool(TASK_RE.match('pick up the can')))


if __name__ == '__main__':
    _selftest()
