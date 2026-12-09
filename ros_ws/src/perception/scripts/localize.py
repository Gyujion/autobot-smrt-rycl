#!/usr/bin/env python3
"""ROS 없이 사용하는 recycling_localizer의 기하 처리: 깊이 영상 -> 바닥 위 물체(SESSION_HANDOFF 5).

    python3 localize.py        # 서 있는 물체와 누운 물체가 있는 가상 바닥으로 자가 검증

저장 위치: autobot-smrt-rycl/ros_ws/src/perception/scripts/localize.py.
1. 깊이 -> 카메라 광학 좌표계의 점. 영상에서 고정된 그리퍼 손가락 픽셀은 제외한다.
2. 영상 시각의 카메라 변환으로 base_footprint 좌표계(x 전방, z 위쪽)로 변환한다.
3. 관심 영역(ROI)을 로봇 둘레 바닥(ROI_R 안)으로 제한하고 로봇 몸체(BODY)는 뺀다. SCAN 은 joint1 을 돌려 옆 · 뒤도 본다.
4. RANSAC으로 바닥 평면 추정(5 mm 이내 점을 내부점으로 처리).
   법선이 z축에서 10도 이내이고 높이가 z = 0에서 3 cm 이내인 경우만 채택한다.
   물체의 옆면이나 누운 종이팩의 윗면은 바닥으로 처리하지 않는다.
5. 바닥 평면 위 CUT보다 높은 점을 추출한다.
6. 위에서 본 2 cm 격자의 8방향 연결성으로 군집화하고 작은 군집은 잡음으로 제외한다.
7. 군집마다 (x, y) 평균, 첫 주성분 방향의 yaw(-90~90도), 평면 위 최고 높이(10 cm 초과면 서 있음),
   바닥 투영 크기를 계산한다.
"""
import math

import numpy as np

CUT = 0.01          # 바닥 평면 위 높이(m)(빈 바닥에서도 점이 남으면 0.015~0.02로 높임)
CELL = 0.02         # 단위 m, 군집화 격자 크기
MIN_POINTS = 30     # 군집별 기준
STANDING = 0.10     # 단위 m: 최고점이 이 높이보다 높으면 서 있는 물체로 판단
ROI_R = 1.10        # 단위 m: base_footprint 원점에서 이 거리 안의 바닥만
Z_RANGE = (-0.05, 0.35)  # base_footprint 기준 z 범위(m)
# 로봇 몸체(Nav2 footprint x -0.21~0.08, |y| 0.16) + 2 cm: 몸체 · 바퀴 · 팔(joint1 어느 각이든 그리퍼는 이 안)을 물체로 안 봄.
# 앞 경계 0.10 = 예전 ROI 의 x 하한
BODY = (-0.23, 0.10, 0.18)  # x 하한, x 상한, |y| 상한(m)


EDGE_PX = 8          # 영상 가장자리에서 이 픽셀 안의 점: 물체가 화면 밖으로 잘렸을 수 있음(크기를 믿지 않음)


def points_from_depth(depth_m, k, step=4, mask=None, edges=False):
    """깊이 영상(단위 m, 0은 측정값 없음)을 카메라 광학 좌표계의 (N, 3) 점으로 변환.
    step 간격으로 픽셀을 추출. mask는 bool 영상이며 True인 픽셀(그리퍼 손가락)은 제외.
    edges=True 면 (점, 가장자리 EDGE_PX 안의 점인지 bool 배열)."""
    h, w = depth_m.shape
    v, u = np.mgrid[0:h:step, 0:w:step]
    z = depth_m[::step, ::step]
    ok = (z > 0.1) & np.isfinite(z)
    if mask is not None:
        ok &= ~mask[::step, ::step]
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    z, u, v = z[ok], u[ok], v[ok]
    p = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z))
    if not edges:
        return p
    return p, (u < EDGE_PX) | (u >= w - EDGE_PX) | (v < EDGE_PX) | (v >= h - EDGE_PX)


def transform(points, rotation, translation):
    return points @ np.asarray(rotation).T + np.asarray(translation)


def ransac_floor(p, iterations=200, tol=0.005, rng=np.random.default_rng(0)):
    """tol 이내 점이 가장 많은 평면 n.p + d = 0의 (법선, d). 법선은 위쪽이며 바닥 후보가 없으면 None."""
    if len(p) < 50:
        return None
    best, best_n = None, 0
    for _ in range(iterations):
        a, b, c = p[rng.choice(len(p), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n = n / norm
        if n[2] < 0:
            n = -n
        if n[2] < math.cos(math.radians(10)):  # 수평이 아닌 평면은 물체의 옆면으로 간주
            continue
        d = -n @ a
        if abs(d) > 0.03:  # z = 0에서 3 cm 이상 벗어나면 바닥이 아니라 누운 종이팩의 윗면으로 간주
            continue
        count = int(np.sum(np.abs(p @ n + d) < tol))
        if count > best_n:
            best, best_n = (n, d), count
    return best


def clusters(p, height):
    """위에서 본 CELL 크기 점유 격자의 8방향 연결성으로 묶은 점 인덱스 목록."""
    keys = np.floor(p[:, :2] / CELL).astype(int)
    cells = {}
    for i, k in enumerate(map(tuple, keys)):
        cells.setdefault(k, []).append(i)
    seen, out = set(), []
    for start in cells:
        if start in seen:
            continue
        stack, group = [start], []
        seen.add(start)
        while stack:
            c = stack.pop()
            group += cells[c]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (c[0] + dx, c[1] + dy)
                    if nb in cells and nb not in seen:
                        seen.add(nb)
                        stack.append(nb)
        if len(group) >= MIN_POINTS:
            out.append(np.array(group))
    return out


def objects(p_base, edge=None):
    """base_footprint의 점에서 물체 추출: x, y, yaw, top, standing, size(긴 변) · width(짧은 변)(m), points, edge(영상
    가장자리에 걸림 = 잘렸을 수 있어 크기를 못 믿음)를 담은 딕셔너리. edge 는 points_from_depth(edges=True)의 두 번째 값."""
    x, y, z = p_base.T
    body = (x > BODY[0]) & (x < BODY[1]) & (np.abs(y) < BODY[2])
    keep = (np.hypot(x, y) < ROI_R) & ~body & (z > Z_RANGE[0]) & (z < Z_RANGE[1])
    p = p_base[keep]
    edge = np.zeros(len(p), bool) if edge is None else np.asarray(edge)[keep]
    floor = ransac_floor(p)
    if floor is None:
        return []
    n, d = floor
    above = p @ n + d
    obj, h, obj_edge = p[above > CUT], above[above > CUT], edge[above > CUT]
    out = []
    for idx in clusters(obj, h):
        q, top = obj[idx], float(h[idx].max())
        xy = q[:, :2] - q[:, :2].mean(axis=0)
        w, v = np.linalg.eigh(np.cov(xy.T)) if len(q) > 2 else (np.zeros(2), np.eye(2))
        axis = v[:, np.argmax(w)]
        yaw = math.atan2(axis[1], axis[0])
        yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2  # 그리퍼가 대칭이므로 -90~90도로 표현
        extent = xy @ v
        size = float(max(np.ptp(extent[:, 0]), np.ptp(extent[:, 1])))
        width = float(min(np.ptp(extent[:, 0]), np.ptp(extent[:, 1])))
        out.append(dict(x=float(q[:, 0].mean()), y=float(q[:, 1].mean()), yaw=yaw, top=top,
                        standing=top > STANDING, size=size, width=width, points=len(q), edge=bool(obj_edge[idx].any())))
    return out


def is_obstacle(o):
    """동적 장애물 상자(205 × 205 × 70 mm, 경기에서는 세워서만 나옴)와 벽: 높고(15 cm 초과) 긴 변 19 cm 초과.
    12-09 bag: 기준 12 cm 는 밀려서 세워진 PET(높이 17 cm, 길이 14 cm)를 상자로 봄. 상자를 비스듬히 · 잘려서 보면
    19 cm 보다 작게 나와 빠져나감 -> recycling_localizer 가 잘리지 않고 본 상자 자리를 기억, 마지막은 VLM box."""
    return o['top'] > 0.15 and o['size'] > 0.19


if __name__ == '__main__':
    rng = np.random.default_rng(1)
    floor = np.column_stack((rng.uniform(0.15, 1.0, 20000), rng.uniform(-0.4, 0.4, 20000), rng.normal(0, 0.002, 20000)))
    can = np.column_stack((rng.normal(0.40, 0.015, 800), rng.normal(0.10, 0.015, 800), rng.uniform(0.0, 0.12, 800)))
    # y = x 방향(45도)으로 누운 병: 길이 20 cm, 높이 6.5 cm
    t = rng.uniform(-0.10, 0.10, 800)
    bottle = np.column_stack((0.60 + t * 0.707, -0.15 + t * 0.707, rng.uniform(0.0, 0.065, 800)))
    box = np.column_stack((rng.uniform(0.80, 0.85, 1500), rng.uniform(0.15, 0.35, 1500), rng.uniform(0.0, 0.205, 1500)))
    found = sorted(objects(np.vstack((floor, can, bottle, box))), key=lambda o: o['x'])
    assert len(found) == 3, found
    c, b, x = found
    assert abs(c['x'] - 0.40) < 0.02 and abs(c['y'] - 0.10) < 0.02 and c['standing'] and not is_obstacle(c), c
    assert abs(b['x'] - 0.60) < 0.02 and not b['standing'] and abs(math.degrees(b['yaw']) - 45) < 8, b
    assert is_obstacle(x), x
    # 누운 병(20 x 6.5)과 밀려서 선 PET(높이 17, 길이 14: 12-09 bag)는 상자가 아님
    assert not is_obstacle(b), b
    assert not is_obstacle(dict(top=0.17, size=0.14, width=0.04))
    # 가장자리 표시: 가장자리 점이 하나라도 있는 군집만 edge
    pts = np.vstack((floor, can, bottle))
    e = np.zeros(len(pts), bool)
    e[len(floor):len(floor) + 5] = True  # 캔의 점 몇 개
    o = sorted(objects(pts, e), key=lambda o: o['x'])
    assert o[0]['edge'] and not o[1]['edge'], o
    # 로봇 옆 · 뒤 바닥(joint1 을 돌린 SCAN)의 물체는 찾고, 몸체 안(그리퍼 · 팔 받침)의 점은 무시
    side = np.column_stack((rng.uniform(-1.0, 1.0, 30000), rng.uniform(-1.0, 1.0, 30000), rng.normal(0, 0.002, 30000)))
    back = np.column_stack((rng.normal(-0.50, 0.015, 800), rng.normal(0.30, 0.015, 800), rng.uniform(0.0, 0.12, 800)))
    arm = np.column_stack((rng.uniform(-0.12, -0.04, 800), rng.uniform(-0.05, 0.05, 800), rng.uniform(0.05, 0.30, 800)))
    found = objects(np.vstack((side, back, arm)))
    assert len(found) == 1 and abs(found[0]['x'] + 0.50) < 0.02 and abs(found[0]['y'] - 0.30) < 0.02, found
    # 깊이 -> 점: 주점에서 거리 1 m인 픽셀은 (0, 0, 1)
    k = [500.0, 0, 320, 0, 500.0, 240, 0, 0, 1]
    dm = np.full((480, 640), 1.0)
    pts = points_from_depth(dm, k, step=80)
    assert np.allclose(pts[np.argmin(np.abs(pts[:, 0]) + np.abs(pts[:, 1]))], [0, 0, 1])
    pts, e = points_from_depth(dm, k, step=80, edges=True)
    assert len(e) == len(pts) and e[0] and not e.all()  # 첫 픽셀 (0, 0) 은 가장자리
    print(f"localize: OK (can at ({c['x']:.2f}, {c['y']:.2f}) standing, bottle yaw {math.degrees(b['yaw']):.0f} deg, "
          f"box flagged as the obstacle)")
