#!/usr/bin/env python3
"""object_pose.py : 손목 D435 깊이로 바닥 위 물체의 위치·긴 축 각도·크기 구하기 (VLM·학습 없음, 기하 계산)

흐름: 정렬된 깊이(aligned_depth_to_color, mm) + color camera_info + /joint_states
      → 화소를 3D 점으로(카메라 광학 좌표) → 팔 FK로 base_footprint 좌표로 → 바닥 평면 RANSAC
      → 바닥에서 1.2 cm 이상 솟은 점 → 1 cm 격자 연결 성분(물체 덩어리) → 고른 덩어리 PCA
      → 중심 (x, y), 긴 축 각도 yaw, 길이·폭·높이, 누움 여부, 반지름 방향과 어긋남 δ
카메라 위치: model/waffle.urdf 고정 변환(link5 → wrist_bracket → camera_bottom_screw → camera_link → color_optical).
            realsense 공장 외부 보정 대신 URDF 명목값을 씀(오차 수 mm 추정, 확인 필요).
조건: 바닥 평면이 화면에 충분히 보일 것, 물체끼리 2 cm 이상 떨어질 것(붙어 있으면 한 덩어리로 봄).

실행(pa24 Pi, 브링업 켜진 상태, ROS 깨끗한 환경 — 아래 env -i 줄 참고):
  python3 object_pose.py                    # 지금 자세에서 1회 인식 → 결과 출력 + ~/push_runs/pose_*.npz 저장
  python3 object_pose.py --move             # 인식 자세(PERCEIVE)로 3 s 이동 후 인식
  python3 object_pose.py --file pose_*.npz  # 저장한 캡처로 다시 계산(ROS 불필요, 노트북 가능)
실행 환경: Python 3.12 + numpy (ROS 2 Lyrical rclpy는 캡처할 때만). GPU 불필요.
"""
import argparse
import datetime
import json
import os
import time

import numpy as np

POSE_VER = 'v0.11'  # v0.11: 벽 빼기 — 높이 10 cm 넘는 점이 길게(≥ 20 cm) 늘어선 덩어리 = 벽, 직선 맞춰 벽면에서 1 cm 앞까지와 그 너머 점 제거(12/11 auto_1211_161922: 벽에 붙은 캔이 벽과 한 덩어리 → 길이 42·높이 24 cm '세움'), 결과에 wall(선분·법선). v0.10: 합칠 덩어리는 높이 중앙값 ±1.5 cm만. v0.9: v0.9: 범퍼 앞 점만, 손가락 가림으로 갈라진 낮은 덩어리 합침, 누움 = 높이만(partial = 길이 8 cm 미만). v0.8: v0.8: 기본은 압축 토픽만 구독(원본 구독이 Wi‑Fi를 막음), --raw로 원본. v0.7: 카메라 기울기 30° → 27.9°(develop URDF). v0.6: 깊이를 compressedDepth(PNG 16UC1)로도 받음 — develop 브링업은 raw 깊이 6 fps를 Wi‑Fi로 보내면 best effort에서 다 잃음(12/11 auto_1211_110046 깊이 0장), 컬러도 JPEG로 받음. v0.5: 인식 자세 = VLA 시작 자세, 덩어리 격자 2 cm(가림 틈 메움). v0.4: v0.4: 컬러 영상도 저장(확인용), 종료 시 executor 정리(segfault 수정). v0.3: v0.3: 인식 자세 이동 시간을 거리에 맞춤(0.4 rad/s, stow에서 약 5.5 s). v0.2: v0.2: D435 토픽 /camera/wrist/...(develop 브링업)와 /camera/...(예전) 둘 다 받음
ARM = ['joint1', 'joint2', 'joint3', 'joint4']
# 인식 자세 v0.5: VLA 학습 시작 자세(v3 0 -0.446 -1.072 1.985 → 실제 각도)와 같게. develop 한계(j3 ≥ -1.83, j4 ≤ 2.18) 안.
# 카메라 높이 약 0.46 m, 광축이 바닥 x≈0.22 m. 이전 [0, 0, -0.9, 1.7]은 그리퍼가 x 0.13~0.18 바닥을 가려 물체가 둘로 갈라짐(pose_1208_073603)
PERCEIVE = [0.0, -0.46, -1.05, 2.04]
# 카메라 기울기: develop URDF camera_joint 0.4862 rad = 27.9°(PR #41, 실물 그리퍼 윤곽 맞춤). 이전 0.5236(30°, 설계값)은
# 12/11 auto_1211_110511에서 중심 x를 약 2.4 cm 가깝게 계산(자 실측 약 0.169 vs 0.145, 기울기가 작은데 크게 잡으면 가깝게 나옴)
CAM_PITCH = 0.4862
X_MIN = 0.08      # m, base_footprint: 범퍼 앞면 0.069 + 1 cm. 이보다 가까운 점은 물체로 안 봄
LYING_H = 0.08    # m: 꼭대기가 이보다 낮으면 누움(선 물체는 팩·캔·병 모두 10 cm 이상). 길이로 판정하지 않음(가리면 짧아짐)
MERGE_R = 0.10    # m: 누운 물체 덩어리 중심에서 이 안의 다른 낮은 덩어리는 같은 물체(손가락 가림 틈)
J1_XY = np.array([-0.080, 0.0])


# ---------- 기하 ----------
def _rx(t):
    c, s = np.cos(t), np.sin(t); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(t):
    c, s = np.cos(t), np.sin(t); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(t):
    c, s = np.cos(t), np.sin(t); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _T(xyz=(0, 0, 0), R=np.eye(3)):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = xyz; return M


def _rpy(r, p, y):
    return _rz(y) @ _ry(p) @ _rx(r)


def cam_pose(q):
    """q[4] (URDF rad) → base_footprint 기준 color_optical 4×4 변환"""
    M = (_T((0, 0, 0.010)) @ _T((-0.092, 0, 0.091)) @ _T((0.012, 0, 0.017), _rz(q[0])) @ _T((0, 0, 0.0595), _ry(q[1]))
         @ _T((0.024, 0, 0.128), _ry(q[2])) @ _T((0.124, 0, 0), _ry(q[3])))
    return (M @ _T((0.03254423, 0, 0.05809733), _rpy(0, CAM_PITCH, 0)) @ _T((0.0106, 0.0175, 0.0125))
            @ _T((0, 0.015, 0)) @ _T(R=_rpy(-np.pi / 2, 0, -np.pi / 2)))


def ee_pos(q):
    M = (_T((0, 0, 0.010)) @ _T((-0.092, 0, 0.091)) @ _T((0.012, 0, 0.017), _rz(q[0])) @ _T((0, 0, 0.0595), _ry(q[1]))
         @ _T((0.024, 0, 0.128), _ry(q[2])) @ _T((0.124, 0, 0), _ry(q[3])))
    return (M @ _T((0.126, 0, 0)))[:3, 3]


def to_points(depth_mm, K, q, stride=2, max_range=1.2):
    """깊이 영상 → base_footprint 3D 점 [N,3]"""
    h, w = depth_mm.shape
    v, u = np.mgrid[0:h:stride, 0:w:stride]
    z = depth_mm[::stride, ::stride].astype(np.float64) / 1000.0
    ok = (z > 0.15) & (z < max_range)
    u, v, z = u[ok], v[ok], z[ok]
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    pc = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z, np.ones_like(z)], 0)
    return (cam_pose(q) @ pc)[:3].T


def fit_floor(P, rng, iters=300, thr=0.008):
    """z가 낮은 점들로 바닥 평면 z = a x + b y + c (RANSAC) → (a, b, c), 내점 비율"""
    C = P[P[:, 2] < 0.10]
    if len(C) < 200:
        return None, 0.0
    best, best_n = None, 0
    for _ in range(iters):
        S = C[rng.choice(len(C), 3, replace=False)]
        A = np.c_[S[:, :2], np.ones(3)]
        try:
            coef = np.linalg.solve(A, S[:, 2])
        except np.linalg.LinAlgError:
            continue
        if abs(coef[0]) > 0.2 or abs(coef[1]) > 0.2:          # 11° 넘게 기운 면은 바닥 아님
            continue
        n = np.sum(np.abs(C[:, 2] - (C[:, :2] @ coef[:2] + coef[2])) < thr)
        if n > best_n:
            best, best_n = coef, n
    if best is None:
        return None, 0.0
    inl = C[np.abs(C[:, 2] - (C[:, :2] @ best[:2] + best[2])) < thr]
    best = np.linalg.lstsq(np.c_[inl[:, :2], np.ones(len(inl))], inl[:, 2], rcond=None)[0]   # 내점으로 다시 맞춤
    return best, best_n / len(C)


def components(xy, cell=0.01):
    """1 cm 격자 8-이웃 연결 성분 → 점별 라벨"""
    keys = np.floor(xy / cell).astype(np.int64)
    cells = {}
    for i, k in enumerate(map(tuple, keys)):
        cells.setdefault(k, []).append(i)
    lab, cur = -np.ones(len(xy), np.int64), 0
    seen = set()
    for k in cells:
        if k in seen:
            continue
        stack = [k]; seen.add(k)
        while stack:
            c = stack.pop()
            for i in cells[c]:
                lab[i] = cur
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (c[0] + dx, c[1] + dy)
                    if nb in cells and nb not in seen:
                        seen.add(nb); stack.append(nb)
        cur += 1
    return lab


WALL_H = 0.10       # m: 이보다 높은 점이
WALL_LEN = 0.20     # m: 이만큼 길게 늘어서면 벽(선 물체는 폭 10 cm 안팎)
WALL_MARGIN = 0.010  # m: 벽면에서 이만큼 앞까지 벽으로 봄(깊이 잡음)


def find_wall(O, Oh):
    """바닥 위 점 O(x, y, z)·높이 Oh 에서 벽: 높은 점(> WALL_H)의 2 cm 격자 덩어리 중 긴 축 길이 ≥ WALL_LEN 인 것에 직선.
    반환 dict(m 선 위 점, n 로봇 반대쪽 법선, ends 양 끝(xy), dist 로봇 원점~벽면) 또는 None"""
    T = O[Oh > WALL_H, :2]
    if len(T) < 200:
        return None
    lab = components(T, cell=0.02)
    best = None
    for i in np.unique(lab):
        S = T[lab == i]
        if len(S) < 200:
            continue
        m = S.mean(0)
        w, V = np.linalg.eigh(np.cov((S - m).T))
        u = V[:, 1]
        a = (S - m) @ u
        lo, hi = np.percentile(a, [1, 99])
        if hi - lo < WALL_LEN or w[0] > 0.02 ** 2:          # 길고 얇아야(두께 표준편차 2 cm 미만)
            continue
        n = np.array([-u[1], u[0]])
        if (np.zeros(2) - m) @ n > 0:
            n = -n                                            # 로봇 반대쪽
        face = float(np.percentile((S - m) @ n, 5))           # 로봇 쪽 벽면
        m2 = m + n * face
        if best is None or hi - lo > best[0]:
            best = (hi - lo, dict(m=np.round(m2, 4).tolist(), n=np.round(n, 4).tolist(),
                                  ends=np.round([m2 + u * lo, m2 + u * hi], 4).tolist(), dist=round(float(-(np.zeros(2) - m2) @ n), 4)))
    return best[1] if best else None


def estimate(depth_mm, K, q, near=None, min_h=0.012, max_h=0.25, min_pts=60, seed=0):
    """반환 dict: ok, reason, center[x,y], yaw, length, width, height, lying, delta_deg, n_points, floor..."""
    rng = np.random.default_rng(seed)
    P = to_points(depth_mm, K, q)
    out = dict(ver=POSE_VER, q=np.round(q, 4).tolist(), n_all=int(len(P)), ok=False)
    coef, frac = fit_floor(P, rng)
    if coef is None:
        out['reason'] = '바닥 평면 못 찾음(바닥이 화면에 적거나 깊이 없음)'
        return out
    out['floor'] = dict(a=round(float(coef[0]), 4), b=round(float(coef[1]), 4), c=round(float(coef[2]), 4),
                        inlier=round(float(frac), 3))
    h = P[:, 2] - (P[:, :2] @ coef[:2] + coef[2])
    r = np.linalg.norm(P[:, :2] - J1_XY, axis=1)
    ee = ee_pos(q)
    keep = (h > min_h) & (h < max_h) & (r > 0.12) & (r < 0.45) & (np.linalg.norm(P - ee, axis=1) > 0.08) \
        & (P[:, 0] > X_MIN)                      # v0.9: 범퍼 앞만(로봇 몸체·늘어진 파이캠 선 제외, 12/11 auto_1211_120010 x 0.046 높이 22.5 cm)
    O, Oh = P[keep], h[keep]
    wall = find_wall(O, Oh)
    if wall is not None:                                # v0.11: 벽면과 그 너머(반사 포함) 제거
        s_ = (O[:, :2] - np.array(wall['m'])) @ np.array(wall['n'])
        cut = s_ > -WALL_MARGIN
        out['wall'] = dict(wall, removed=int(cut.sum()))
        O, Oh = O[~cut], Oh[~cut]
    out['n_above'] = int(len(O))
    if len(O) < min_pts:
        out['reason'] = f'바닥 위 점 {len(O)}개 < {min_pts}(물체 없음·작업 영역 밖)'
        return out
    lab = components(O[:, :2], cell=0.02)
    ids, cnt = np.unique(lab, return_counts=True)
    cand = [(i, c) for i, c in zip(ids, cnt) if c >= min_pts]
    if not cand:
        out['reason'] = f'덩어리가 모두 {min_pts}점 미만'
        return out
    if near is not None:
        pick = min(cand, key=lambda t: np.linalg.norm(O[lab == t[0], :2].mean(0) - np.asarray(near)))[0]
    else:
        pick = max(cand, key=lambda t: t[1])[0]
    sel = lab == pick
    # v0.9: 그리퍼 손가락이 화면에서 누운 물체를 가려 둘로 갈라짐(12/11 pose_1211_115003·115154) → 가까운 낮은 덩어리 합침
    h0 = np.percentile(Oh[sel], 95)
    if h0 < LYING_H:
        c0 = O[sel, :2].mean(0)
        for i, cn in cand:
            # v0.10: 높이 중앙값이 비슷한(±1.5 cm) 덩어리만 합침 — 손가락 가장자리 깊이 번짐(높이 7 cm 안팎)은 제외(12/11 pose_1211_142832 폭 12 cm 오합침)
            if i != pick and abs(np.median(Oh[lab == i]) - np.median(Oh[sel])) < 0.015 and \
                    np.min(np.linalg.norm(O[lab == i, :2] - c0, axis=1)) < MERGE_R:
                sel |= lab == i
    S, Sh = O[sel, :2], Oh[sel]
    m = S.mean(0)
    w, V = np.linalg.eigh(np.cov((S - m).T))
    major = V[:, 1]
    yaw = float(np.arctan2(major[1], major[0]))
    yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2                          # (-90°, 90°]
    u = np.array([np.cos(yaw), np.sin(yaw)]); n = np.array([-u[1], u[0]])
    a, b = (S - m) @ u, (S - m) @ n
    a_lo, a_hi = np.percentile(a, [2, 98]); b_lo, b_hi = np.percentile(b, [2, 98])
    c = m + u * (a_lo + a_hi) / 2 + n * (b_lo + b_hi) / 2
    length, width, height = float(a_hi - a_lo), float(b_hi - b_lo), float(np.percentile(Sh, 95))
    rhat = (c - J1_XY) / np.linalg.norm(c - J1_XY)
    delta = float(np.degrees(np.arccos(min(1.0, abs(u @ rhat)))))
    out.update(ok=True, reason='', center=np.round(c, 4).tolist(), yaw=round(yaw, 4), yaw_deg=round(np.degrees(yaw), 1),
               length=round(length, 4), width=round(width, 4), height=round(height, 4),
               lying=bool(height < LYING_H), partial=bool(height < LYING_H and length < 0.08), delta_deg=round(delta, 1),
               n_points=int(len(S)), n_clusters=len(cand))
    return out


# ---------- ROS 캡처 ----------
def capture(node_ctx, n_frames=5, timeout=5.0):
    """node_ctx: Capture 노드. 깊이 n장 중앙값, K, q 반환"""
    return node_ctx.grab(n_frames, timeout)


def make_capture_node(raw=False):
    """raw=False(기본): 압축 토픽만 구독(노트북·Wi‑Fi). raw=True: 원본 Image도 구독(Pi에서 직접 실행할 때)"""
    import threading
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState

    class Capture(Node):
        def __init__(self):
            super().__init__('object_pose')
            self.lock = threading.Lock()
            self.depths, self.K, self.js, self.t_js, self.color = [], None, {}, 0.0, None
            self.n_raw, self.n_dz, self.dz_err = 0, 0, ''   # 받은 깊이 메시지 수·압축 풀기 실패 사유(진단용)
            for ns in ('/camera/wrist', '/camera'):        # develop 브링업 / 예전 waffle_mpx 브링업
                self.create_subscription(CameraInfo, f'{ns}/color/camera_info', self.cb_k, qos_profile_sensor_data)
                if raw:   # 원본 깊이 600 KB·컬러 900 KB/장: Wi‑Fi로 구독하면 압축 토픽까지 막힘(12/11 auto_1211_111123: 5 s 동안 0장)
                    self.create_subscription(Image, f'{ns}/aligned_depth_to_color/image_raw', self.cb_d, qos_profile_sensor_data)
                    self.create_subscription(Image, f'{ns}/color/image_raw', self.cb_c, qos_profile_sensor_data)
                # Wi‑Fi로는 압축 토픽이 현실적(팀 recycling_localizer와 같은 compressedDepth)
                self.create_subscription(CompressedImage, f'{ns}/aligned_depth_to_color/image_raw/compressedDepth',
                                         self.cb_dz, qos_profile_sensor_data)
                self.create_subscription(CompressedImage, f'{ns}/color/image_raw/compressed', self.cb_cz,
                                         qos_profile_sensor_data)
            self.create_subscription(JointState, '/joint_states', self.cb_js, 10)

        def cb_d(self, m):
            self.n_raw += 1
            if m.encoding not in ('16UC1', 'mono16'):
                return
            d = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.step // 2)[:, :m.width].copy()
            with self.lock:
                self.depths.append(d); self.depths = self.depths[-10:]

        def cb_dz(self, m):
            # compressedDepth: 12 바이트 헤더(형식·양자화 파라미터) 뒤에 16UC1 PNG(mm, 무손실)
            self.n_dz += 1
            try:
                if not m.format.startswith('16UC1') or 'png' not in m.format:
                    self.dz_err = f'format {m.format!r}'; return
                import cv2
                buf = bytes(m.data)
                i = buf.find(b'\x89PNG')               # 헤더 길이가 배포판마다 달라도 PNG 시작부터 풂
                d = cv2.imdecode(np.frombuffer(buf[i if i >= 0 else 12:], np.uint8), cv2.IMREAD_UNCHANGED)
                if d is None or d.dtype != np.uint16:
                    self.dz_err = f'decode {None if d is None else d.dtype} (PNG 위치 {i}, {len(buf)} B, {m.format!r})'; return
            except Exception as e:                      # 콜백 예외는 spin 스레드를 조용히 죽이므로 잡아서 사유로 남김
                self.dz_err = f'{type(e).__name__}: {e}'; return
            with self.lock:
                self.depths.append(d); self.depths = self.depths[-10:]

        def cb_cz(self, m):
            import cv2
            img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                self.color = img[..., ::-1].copy()   # BGR → RGB

        def cb_c(self, m):
            if m.encoding in ('rgb8', 'bgr8'):
                img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
                self.color = img[..., ::-1].copy() if m.encoding == 'bgr8' else img.copy()

        def cb_k(self, m):
            self.K = list(m.k)

        def cb_js(self, m):
            with self.lock:
                for n, p in zip(m.name, m.position):
                    self.js[n] = p
                self.t_js = time.time()

        def grab(self, n, timeout):
            with self.lock:
                self.depths = []
            t0 = time.time()
            while time.time() - t0 < timeout:
                with self.lock:
                    ok = len(self.depths) >= n and self.K is not None and all(k in self.js for k in ARM)
                if ok:
                    break
                time.sleep(0.05)
            with self.lock:
                if len(self.depths) < 1 or self.K is None:
                    raise RuntimeError(f'깊이 {len(self.depths)}장·camera_info {self.K is not None} (토픽 확인: '
                                       f'raw 받음 {self.n_raw}, compressedDepth 받음 {self.n_dz}, 실패 사유 {self.dz_err or "없음"})')
                D = np.stack(self.depths[-n:]).astype(np.float64)
                q = np.array([self.js[k] for k in ARM])
            D[D == 0] = np.nan
            med = np.nan_to_num(np.nanmedian(D, axis=0), nan=0.0).astype(np.uint16)
            return med, np.array(self.K), q

    rclpy.init()
    node = Capture()
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor(); ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True); th.start()
    node._ex, node._th = ex, th
    return node


def close_node(node):
    """executor를 먼저 멈춘 뒤 노드·rclpy 정리(그냥 끄면 spin 스레드에서 segfault)"""
    import rclpy
    try:
        node._ex.shutdown(timeout_sec=1.0)
        node._th.join(timeout=2.0)
    except Exception:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def move_arm(node, q, sec=None):
    """sec 없으면 현재 자세와의 최대 관절 차이 / 0.4 rad/s (최소 3 s)"""
    if sec is None:
        try:
            cur = np.array([node.js[k] for k in ARM])
            sec = max(3.0, float(np.abs(np.asarray(q) - cur).max()) / 0.4)
        except (KeyError, AttributeError):
            sec = 6.0
    from rclpy.action import ActionClient
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    cl = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    if not cl.wait_for_server(timeout_sec=10):
        raise RuntimeError('arm 액션 서버 없음')
    g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = ARM
    pt = JointTrajectoryPoint(); pt.positions = [float(v) for v in q]
    pt.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9)); g.trajectory.points.append(pt)
    f = cl.send_goal_async(g)
    t0 = time.time()
    while not f.done():
        if time.time() - t0 > 5: raise RuntimeError('goal 응답 없음')
        time.sleep(0.02)
    gh = f.result()
    if not gh.accepted: raise RuntimeError('goal 거부')
    rf = gh.get_result_async(); t0 = time.time()
    while not rf.done():
        if time.time() - t0 > sec + 5: gh.cancel_goal_async(); raise RuntimeError('goal 시간 초과')
        time.sleep(0.02)
    time.sleep(0.5)                                     # 흔들림 가라앉힘


def save_capture(out_dir, depth, K, q, res, color=None):
    os.makedirs(out_dir, exist_ok=True)
    tag = f"pose_{datetime.datetime.now():%m%d_%H%M%S}"
    extra = {} if color is None else {'color': color}
    np.savez_compressed(os.path.join(out_dir, tag + '.npz'), depth=depth, K=K, q=q, **extra)
    with open(os.path.join(out_dir, 'object_pose.jsonl'), 'a') as f:
        f.write(json.dumps(dict(id=tag, **res), ensure_ascii=False) + '\n')
    return tag


def show(res):
    if not res['ok']:
        print('인식 실패:', res['reason'], {k: res.get(k) for k in ('n_all', 'n_above', 'floor')})
        return
    print(f"물체 중심 x {res['center'][0]:.3f} y {res['center'][1]:+.3f} m | 긴 축 {res['yaw_deg']:+.1f}° "
          f"(반지름 방향과 δ {res['delta_deg']:.1f}°) | 길이 {res['length'] * 100:.1f} 폭 {res['width'] * 100:.1f} "
          f"높이 {res['height'] * 100:.1f} cm | {'누움' if res['lying'] else '세움'} | 점 {res['n_points']} 덩어리 {res['n_clusters']} "
          f"| 바닥 c {res['floor']['c'] * 100:+.1f} cm")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--move', action='store_true', help=f'인식 자세 {PERCEIVE}로 이동 후 인식')
    ap.add_argument('--file', help='저장한 pose_*.npz로 다시 계산')
    ap.add_argument('--near', type=float, nargs=2, help='이 x y에 가까운 덩어리 선택(기본: 가장 큰 것)')
    ap.add_argument('--out', default=os.path.expanduser('~/push_runs'))
    ap.add_argument('--raw', action='store_true', help='원본 Image 토픽도 구독(Pi에서 직접 실행할 때만)')
    a = ap.parse_args()
    if a.file:
        d = np.load(os.path.expanduser(a.file))
        res = estimate(d['depth'], d['K'], d['q'], near=a.near)
        show(res); print(json.dumps(res, ensure_ascii=False))
        return
    node = make_capture_node(raw=a.raw)
    try:
        if a.move:
            move_arm(node, PERCEIVE)
        depth, K, q = node.grab(5, 5.0)
        res = estimate(depth, K, q, near=a.near)
        tag = save_capture(a.out, depth, K, q, res, node.color)
        show(res)
        print('저장:', os.path.join(a.out, tag + '.npz'))
    finally:
        close_node(node)


if __name__ == '__main__':
    main()
