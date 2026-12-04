#!/usr/bin/env python3
"""recycling_localizer's geometry, without ROS: depth image -> objects on the floor (SESSION_HANDOFF 5).

    python3 localize.py        # self-check on a synthetic floor with a standing and a lying object

Goes to autobot-smrt-rycl: ros_ws/src/perception/scripts/localize.py.
1. depth -> points (camera optical frame), skipping the gripper fingers' pixels (fixed in the image)
2. -> base_footprint (x ahead, z up) with the camera's transform at the image's time
3. ROI: the floor in front of the robot
4. RANSAC floor plane (inliers within 5 mm), accepted only if its normal is within 10 deg of z and its height within
   3 cm of z = 0 (an object's side or a lying carton's top is not the floor)
5. points more than CUT above that plane
6. clusters on a 2 cm grid seen from above (8-connected); small ones are noise
7. per cluster: (x, y) mean, yaw of the first principal axis (-90..90 deg), top height above the plane (> 10 cm:
   standing), footprint size
"""
import math

import numpy as np

CUT = 0.01          # m above the floor plane (raise to 0.015-0.02 if an empty floor leaves points)
CELL = 0.02         # m, clustering grid
MIN_POINTS = 30     # per cluster
STANDING = 0.10     # m: top above this = standing
ROI = (0.10, 1.10, -0.50, 0.50, -0.05, 0.35)  # x, y, z ranges in base_footprint (m)


def points_from_depth(depth_m, k, step=4, mask=None):
    """(N, 3) points in the camera optical frame from a depth image in metres (0 = no return); every step-th pixel;
    mask: bool image, True = skip (gripper fingers)."""
    h, w = depth_m.shape
    v, u = np.mgrid[0:h:step, 0:w:step]
    z = depth_m[::step, ::step]
    ok = (z > 0.1) & np.isfinite(z)
    if mask is not None:
        ok &= ~mask[::step, ::step]
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    z, u, v = z[ok], u[ok], v[ok]
    return np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z))


def transform(points, rotation, translation):
    return points @ np.asarray(rotation).T + np.asarray(translation)


def ransac_floor(p, iterations=200, tol=0.005, rng=np.random.default_rng(0)):
    """(normal, d) of the plane n.p + d = 0 with the most points within tol, n pointing up; None if no floor-like plane."""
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
        if n[2] < math.cos(math.radians(10)):  # not level: an object's side
            continue
        d = -n @ a
        if abs(d) > 0.03:  # 3 cm off z = 0: a lying carton's top, not the floor
            continue
        count = int(np.sum(np.abs(p @ n + d) < tol))
        if count > best_n:
            best, best_n = (n, d), count
    return best


def clusters(p, height):
    """Lists of point indices, grouped by 8-connected occupied CELL squares (seen from above)."""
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


def objects(p_base):
    """Objects from points in base_footprint: dicts x, y, yaw, top, standing, size (m), points."""
    x0, x1, y0, y1, z0, z1 = ROI
    p = p_base[(p_base[:, 0] > x0) & (p_base[:, 0] < x1) & (p_base[:, 1] > y0) & (p_base[:, 1] < y1)
               & (p_base[:, 2] > z0) & (p_base[:, 2] < z1)]
    floor = ransac_floor(p)
    if floor is None:
        return []
    n, d = floor
    above = p @ n + d
    obj, h = p[above > CUT], above[above > CUT]
    out = []
    for idx in clusters(obj, h):
        q, top = obj[idx], float(h[idx].max())
        xy = q[:, :2] - q[:, :2].mean(axis=0)
        w, v = np.linalg.eigh(np.cov(xy.T)) if len(q) > 2 else (np.zeros(2), np.eye(2))
        axis = v[:, np.argmax(w)]
        yaw = math.atan2(axis[1], axis[0])
        yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2  # the gripper is symmetric: -90..90 deg
        extent = xy @ v
        size = float(max(np.ptp(extent[:, 0]), np.ptp(extent[:, 1])))
        out.append(dict(x=float(q[:, 0].mean()), y=float(q[:, 1].mean()), yaw=yaw, top=top,
                        standing=top > STANDING, size=size, points=len(q)))
    return out


def is_obstacle(o):
    """The dynamic obstacle box (205 x 205 x 70 mm, standing 205 mm tall) and walls: tall and wide, not a recyclable."""
    return o['top'] > 0.15 and o['size'] > 0.12


if __name__ == '__main__':
    rng = np.random.default_rng(1)
    floor = np.column_stack((rng.uniform(0.15, 1.0, 20000), rng.uniform(-0.4, 0.4, 20000), rng.normal(0, 0.002, 20000)))
    can = np.column_stack((rng.normal(0.40, 0.015, 800), rng.normal(0.10, 0.015, 800), rng.uniform(0.0, 0.12, 800)))
    # a lying bottle along y = x (45 deg), 20 cm long, 6.5 cm tall
    t = rng.uniform(-0.10, 0.10, 800)
    bottle = np.column_stack((0.60 + t * 0.707, -0.15 + t * 0.707, rng.uniform(0.0, 0.065, 800)))
    box = np.column_stack((rng.uniform(0.80, 0.85, 1500), rng.uniform(0.15, 0.35, 1500), rng.uniform(0.0, 0.205, 1500)))
    found = sorted(objects(np.vstack((floor, can, bottle, box))), key=lambda o: o['x'])
    assert len(found) == 3, found
    c, b, x = found
    assert abs(c['x'] - 0.40) < 0.02 and abs(c['y'] - 0.10) < 0.02 and c['standing'] and not is_obstacle(c), c
    assert abs(b['x'] - 0.60) < 0.02 and not b['standing'] and abs(math.degrees(b['yaw']) - 45) < 8, b
    assert is_obstacle(x), x
    # depth -> points: a pixel at the principal point 1 m away is (0, 0, 1)
    k = [500.0, 0, 320, 0, 500.0, 240, 0, 0, 1]
    dm = np.full((480, 640), 1.0)
    pts = points_from_depth(dm, k, step=80)
    assert np.allclose(pts[np.argmin(np.abs(pts[:, 0]) + np.abs(pts[:, 1]))], [0, 0, 1])
    print(f"localize: OK (can at ({c['x']:.2f}, {c['y']:.2f}) standing, bottle yaw {math.degrees(b['yaw']):.0f} deg, "
          f"box flagged as the obstacle)")
