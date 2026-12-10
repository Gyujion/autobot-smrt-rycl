#!/usr/bin/env python3
"""explore(12-10): 손목 카메라로 '본 바닥'을 칠하고, 다음에 갈 자리(새로 볼 바닥 ÷ 이동 거리 최대)를 고름. ROS 없이 numpy 만.

    python3 explore.py [map.yaml]      # map_6 에서 home 둘러보기 + 다음 시점 반복으로 95 % 까지 가는 자가 검증

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/scripts/explore.py. mission_fsm.py 의 탐색(--explore unseen)이 씀.
- 바닥: 지도에서 빈 칸이고 벽에서 WALL_MARGIN 넘게, 수거함 칸(x > BIN_ZONE_X) 밖. 물체가 놓일 수 있는 곳.
- 카메라 시야: base_footprint 앞 사다리꼴(가까운 끝 x · 반폭, 먼 끝 x · 반폭, URDF FK), joint1 은 팔 받침(base 뒤 0.08 m)
  둘레로 돎. 벽 뒤는 안 보임(지도 벽 칸을 지나는 선분은 막힘).
- 가림: 지도 벽 + 움직이는 장애물(set_dynamic: Nav2 가 LiDAR 로 본 장애물 칸, 예: 장애물 상자). 상자 뒤 바닥은 보수적으로 다 가린 것으로
  쳐서 '안 봄'으로 남음(상자 20.5 cm · 카메라 0.45 m 면 실제로는 일부만 가리지만 놓치는 쪽이 더 나쁨).
- 간 자리(visit)는 다시 고르지 않음: 상자 때문에 기대만큼 못 봤어도 같은 자리를 되풀이하지 않고 옆 · 반대편 자리로.
- 후보 자리: 바닥 격자 VIEW_STEP 마다, 벽에서 CLEAR 넘게(제자리 회전 0.264 m + 여유), 방향 HEADINGS 개. 자리마다 보이는
  바닥 칸을 지도 받을 때 한 번 미리 계산(next_view 는 안 본 칸 수만 셈).
"""
import math
import sys

import numpy as np

WALL_MARGIN = 0.05   # m: 벽 바로 붙은 칸은 물체 자리로 안 셈(localizer wall_clearance 0.06 과 비슷)
BIN_ZONE_X = 1.85    # m: 수거함 칸(localizer bin_zone_x)
CLEAR = 0.32         # m: 후보 자리의 벽까지 최소 거리(제자리 회전 0.264 + 여유)
VIEW_STEP = 0.15     # m: 후보 자리 간격
HEADINGS = 8
ARM_PIVOT = 0.08     # m: joint1 축이 base_footprint 뒤로 이만큼


class Explorer:
    def __init__(self, occ, free, resolution, origin, view):
        """occ / free: (H, W) bool, 행 0 = y 가 가장 작은 줄(ROS OccupancyGrid 순서). view = (x0, w0, x1, w1) 순찰 자세 시야."""
        from scipy.ndimage import distance_transform_edt
        self.occ, self.res, self.ox, self.oy, self.view = occ, resolution, origin[0], origin[1], view
        h, w = occ.shape
        jj, ii = np.mgrid[0:h, 0:w]
        self.X, self.Y = self.ox + (ii + 0.5) * resolution, self.oy + (jj + 0.5) * resolution
        wall = distance_transform_edt(~occ) * resolution
        self.floor = free & (wall > WALL_MARGIN) & (self.X < BIN_ZONE_X)
        self.seen = np.zeros_like(self.floor)
        self.dyn = np.zeros_like(occ)  # 움직이는 장애물(LiDAR) 칸: 가림막으로만 씀
        self.visited = set()  # 간 자리(views 인덱스)
        self.views = []  # (x, y, yaw, 보이는 바닥 칸의 평탄 인덱스): 지도 벽만으로 미리 계산
        ok = free & (wall > CLEAR) & (self.X < BIN_ZONE_X)
        step = max(1, int(round(VIEW_STEP / resolution)))
        for j in range(0, h, step):
            for i in range(0, w, step):
                if ok[j, i]:
                    for k in range(HEADINGS):
                        yaw = -math.pi + 2 * math.pi * k / HEADINGS
                        idx = self.visible(self.X[j, i], self.Y[j, i], yaw, dynamic=False)
                        if len(idx):
                            self.views.append((float(self.X[j, i]), float(self.Y[j, i]), yaw, idx))

    def cell(self, x, y):
        return int((y - self.oy) / self.res), int((x - self.ox) / self.res)

    def set_dynamic(self, cells):
        """움직이는 장애물 칸(bool, 지도와 같은 격자). 지도 벽은 이미 occ."""
        self.dyn = cells & ~self.occ

    def reset(self):
        self.seen[:] = False
        self.dyn[:] = False
        self.visited.clear()

    def visible(self, x, y, yaw, j1=0.0, view=None, dynamic=True):
        """로봇 (x, y, yaw), joint1 j1 에서 보이는 바닥 칸의 평탄 인덱스(지도 벽 + dynamic 이면 움직이는 장애물 가림 반영)."""
        x0, w0, x1, w1 = view or self.view
        th = yaw + j1
        px = x - ARM_PIVOT * math.cos(yaw) + ARM_PIVOT * math.cos(th)  # 팔 받침 축 둘레로 돈 카메라 기준점
        py = y - ARM_PIVOT * math.sin(yaw) + ARM_PIVOT * math.sin(th)
        dx, dy = self.X - px, self.Y - py
        fx, fy = math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy
        cand = self.floor & (fx > x0) & (fx < x1) & (np.abs(fy) < w0 + (fx - x0) / (x1 - x0) * (w1 - w0))
        jj, ii = np.nonzero(cand)
        if not len(jj):
            return np.zeros(0, int)
        tx, ty = self.X[jj, ii], self.Y[jj, ii]
        n = int(math.ceil(x1 / self.res)) + 1  # 선분 위 표본 수(가장 먼 칸까지 칸 하나 간격)
        t = np.linspace(0.0, 1.0, n, endpoint=False)[1:]
        sx = px + (tx[:, None] - px) * t[None, :]
        sy = py + (ty[:, None] - py) * t[None, :]
        sj = np.clip(((sy - self.oy) / self.res).astype(int), 0, self.occ.shape[0] - 1)
        si = np.clip(((sx - self.ox) / self.res).astype(int), 0, self.occ.shape[1] - 1)
        block = (self.occ | self.dyn) if dynamic else self.occ
        clear = ~block[sj, si].any(axis=1)
        return (jj[clear] * self.occ.shape[1] + ii[clear]).astype(int)

    def mark(self, x, y, yaw, j1=0.0, view=None):
        """지금 보이는 바닥을 본 것으로. 새로 본 칸 수."""
        idx = self.visible(x, y, yaw, j1, view)
        flat = self.seen.reshape(-1)
        new = int((~flat[idx]).sum())
        flat[idx] = True
        return new

    def ratio(self):
        return float(self.seen[self.floor].mean()) if self.floor.any() else 1.0

    def next_view(self, x, y, min_gain=30, travel_cost=0.5):
        """(x, y) 에서 갈 다음 자리 (x, y, yaw, 새로 볼 칸 수, 인덱스): 새로 볼 칸 ÷ (직선 거리 + travel_cost) 최대.
        간 자리 · 새로 볼 칸이 min_gain 미만인 자리는 빼고, 없으면 None."""
        flat, best, score = self.seen.reshape(-1), None, 0.0
        for k, (vx, vy, yaw, idx) in enumerate(self.views):
            if k in self.visited:
                continue
            gain = int((~flat[idx]).sum())
            if gain < min_gain:
                continue
            s = gain / (math.hypot(vx - x, vy - y) + travel_cost)
            if s > score:
                best, score = (vx, vy, yaw, gain, k), s
        return best

    def visit(self, k):
        self.visited.add(k)

    def seen_grid(self):
        """OccupancyGrid 용 data: 본 바닥 0, 안 본 바닥 50, 바닥 아님 -1."""
        out = np.full(self.floor.shape, -1, np.int8)
        out[self.floor] = 50
        out[self.floor & self.seen] = 0
        return out.reshape(-1).tolist()


def load_map(path):
    import yaml
    from pathlib import Path
    import cv2
    m = yaml.safe_load(open(path))
    img = cv2.imread(str(Path(path).parent / m['image']), cv2.IMREAD_GRAYSCALE)[::-1]  # 행 0 = 아래(y 최소)
    return img < 100, img > 250, m['resolution'], m['origin'][:2]


if __name__ == '__main__':
    import time
    path = sys.argv[1] if len(sys.argv) > 1 else __file__.rsplit('/', 3)[0] + '/navigation/maps/map_6_arena.yaml'
    occ, free, res, origin = load_map(path)
    t = time.time()
    e = Explorer(occ, free, res, origin, (0.15, 0.36, 0.94, 0.74))
    print(f'{len(e.views)} candidate views precomputed in {time.time() - t:.1f} s, floor {e.floor.sum()} cells')
    x, y, yaw = 0.55, 0.55, 0.0
    for a in (-150, -100, -50, 0, 50, 100, 150):  # home 에서 팔로 둘러보기
        e.mark(x, y, yaw, math.radians(a))
    print(f'home sweep: {e.ratio() * 100:.1f} %')
    assert 0.5 < e.ratio() < 0.75, e.ratio()
    dist, steps = 0.0, 0
    while e.ratio() < 0.95 and steps < 12:
        v = e.next_view(x, y)
        assert v, 'no view left before 95 %'
        nx, ny, nyaw, gain, k = v
        e.visit(k)
        d = math.hypot(nx - x, ny - y)
        hd = math.atan2(ny - y, nx - x)
        for s in np.arange(0.0, d, 0.08):  # 가는 동안(진행 방향을 봄)
            e.mark(x + s * math.cos(hd), y + s * math.sin(hd), hd)
        e.mark(nx, ny, nyaw)
        dist, steps, (x, y) = dist + d, steps + 1, (nx, ny)
        print(f'  view {steps}: ({nx:.2f}, {ny:.2f}, {math.degrees(nyaw):4.0f} deg) gain {gain:4d} -> seen {e.ratio() * 100:.1f} %')
    assert e.ratio() >= 0.95, e.ratio()
    print(f'explore: OK ({steps} views, {dist:.2f} m driven, {e.ratio() * 100:.1f} % of the floor seen)')
    # 장애물 상자(20 x 20 cm, (1.00, 0.55))가 home 앞을 막으면: 상자 뒤 바닥은 home 에서 안 본 것으로 남고, 다른 자리로 가서 봄
    e.reset()
    box = (np.abs(e.X - 1.00) < 0.10) & (np.abs(e.Y - 0.55) < 0.10)
    behind = e.floor & (e.X > 1.15) & (e.X < 1.40) & (np.abs(e.Y - 0.55) < 0.06)
    e.mark(0.55, 0.55, 0.0)
    assert e.seen[behind].all(), 'without the box that floor is in plain view from home'
    e.reset()
    e.set_dynamic(box)
    e.mark(0.55, 0.55, 0.0)
    assert not e.seen[behind].any(), 'saw through the box'
    x, y, k = 0.55, 0.55, 0
    while not e.seen[behind].all() and k < 15:
        v = e.next_view(x, y)
        assert v, 'no view behind the box'
        x, y, yaw, gain, i = v
        e.visit(i)
        e.mark(x, y, yaw)
        k += 1
    print(f'explore box: floor behind the box seen after {k} more views (from ({x:.2f}, {y:.2f}))')
