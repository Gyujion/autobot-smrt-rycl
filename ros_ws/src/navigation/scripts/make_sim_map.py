#!/usr/bin/env python3
"""Nav2 map of an Isaac scene, cut from its USD at the LiDAR height (no SLAM): sim_scene.pgm + sim_scene.yaml.

    $ISAAC_SIM_PYTHON ros_ws/src/navigation/scripts/make_sim_map.py [sim/scene.usda] [--out maps/sim_scene] [--png p.png]

Goes to autobot-smrt-rycl: ros_ws/src/navigation/scripts/make_sim_map.py. Needs pxr (the Isaac Python). Every visible
render mesh is cut by the plane z = LiDAR height (the robot's base_scan, what the RTX LiDAR sees), except the robot and
the pickup objects (placed at random, like make_arena_map.py leaves them out). Free = the cells reached from the robot's
start without crossing a wall; outside stays unknown. The grid matches maps/arena (origin (-0.1, -0.1), 2.6 x 2.2 m), and
the map frame is the Isaac world frame, which the scene keeps equal to the drawing's: the robot starts at (0.55, 0.55)
facing +X, the same pose as nav2_params.yaml amcl initial_pose and config/waypoints.yaml.
"""
import argparse
import math
from collections import deque
from pathlib import Path

import numpy as np
from pxr import Gf, Usd, UsdGeom

SKIP = ('Robot', 'Environment', 'coke', 'carton', 'bottle', 'matcha', 'choco')  # /World children not on the map
ORIGIN, SIZE = (-0.1, -0.1), (2.6, 2.2)      # m, same grid as maps/arena
FREE, OCC, UNKNOWN = 254, 0, 205


def triangles(prim, xf):
    mesh = UsdGeom.Mesh(prim)
    pts = np.array([xf.Transform(Gf.Vec3d(*p)) for p in mesh.GetPointsAttr().Get()])
    counts, idx = mesh.GetFaceVertexCountsAttr().Get(), mesh.GetFaceVertexIndicesAttr().Get()
    i = 0
    for n in counts:
        for k in range(1, n - 1):            # fan
            yield pts[idx[i]], pts[idx[i + k]], pts[idx[i + k + 1]]
        i += n


def cut(tri, z):
    """Segment where the plane z crosses the triangle, or None."""
    a = [p for p in tri]
    hits = []
    for p, q in ((a[0], a[1]), (a[1], a[2]), (a[2], a[0])):
        if (p[2] - z) * (q[2] - z) < 0:
            t = (z - p[2]) / (q[2] - p[2])
            hits.append(p[:2] + t * (q[:2] - p[:2]))
    return hits if len(hits) == 2 else None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    here = Path(__file__).resolve().parents[1]
    ap.add_argument('scene', nargs='?', default=str(here.parents[2] / 'sim' / 'scene.usda'))
    ap.add_argument('--out', default=str(here / 'maps' / 'sim_scene'), help='path without extension')
    ap.add_argument('--res', type=float, default=0.02, help='m per cell (team maps use 0.02)')
    ap.add_argument('--png', default='', help='also write a preview png (needs Pillow)')
    args = ap.parse_args()

    stage = Usd.Stage.Open(args.scene)
    cache = UsdGeom.XformCache()
    scan = cache.GetLocalToWorldTransform(stage.GetPrimAtPath('/World/Robot/Geometry/base_footprint/base_scan'))
    robot = cache.GetLocalToWorldTransform(stage.GetPrimAtPath('/World/Robot'))
    z = scan.ExtractTranslation()[2]
    sx, sy = robot.ExtractTranslation()[:2]
    yaw = math.atan2(robot.TransformDir(Gf.Vec3d(1, 0, 0))[1], robot.TransformDir(Gf.Vec3d(1, 0, 0))[0])

    w, h = int(round(SIZE[0] / args.res)), int(round(SIZE[1] / args.res))
    grid = np.full((h, w), UNKNOWN, np.uint8)  # row 0 = bottom (flipped when written)
    hit = set()
    for prim in stage.Traverse():
        top = str(prim.GetPath()).split('/')[2] if prim.GetPath().pathElementCount > 1 else ''
        if not prim.IsA(UsdGeom.Mesh) or top.startswith(SKIP):
            continue
        img = UsdGeom.Imageable(prim)
        if img.ComputePurpose() not in ('default', 'render') or img.ComputeVisibility() == 'invisible':
            continue
        for tri in triangles(prim, cache.GetLocalToWorldTransform(prim)):
            seg = cut(tri, z)
            if seg is None:
                continue
            hit.add(top)
            (ax, ay), (bx, by) = seg
            for t in np.linspace(0, 1, int(math.hypot(bx - ax, by - ay) / (args.res / 4)) + 2):
                c, r = int((ax + t * (bx - ax) - ORIGIN[0]) / args.res), int((ay + t * (by - ay) - ORIGIN[1]) / args.res)
                if 0 <= c < w and 0 <= r < h:
                    grid[r, c] = OCC

    # free = flood fill from the start; a leak (open wall) would fill the whole grid
    start = (int((sy - ORIGIN[1]) / args.res), int((sx - ORIGIN[0]) / args.res))
    assert grid[start] != OCC, 'robot start is inside a wall'
    todo = deque([start])
    grid[start] = FREE
    while todo:
        r, c = todo.popleft()
        for rr, cc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if 0 <= rr < h and 0 <= cc < w and grid[rr, cc] == UNKNOWN:
                grid[rr, cc] = FREE
                todo.append((rr, cc))
    edge = np.concatenate([grid[0], grid[-1], grid[:, 0], grid[:, -1]])
    assert not (edge == FREE).any(), 'free space reaches the map edge: the walls are open at this height'

    out = Path(args.out)
    image = np.flipud(grid)                  # pgm row 0 = top = largest y
    with open(out.with_suffix('.pgm'), 'wb') as f:
        f.write(f'P5\n# {Path(args.scene).name} cut at LiDAR z {z:.3f} m; {args.res} m/pixel\n{w} {h}\n255\n'.encode())
        f.write(image.tobytes())
    out.with_suffix('.yaml').write_text(
        f'image: {out.with_suffix(".pgm").name}\n'
        f'resolution: {args.res}\n'
        f'origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n')
    print(f'{out}.pgm/.yaml: {w} x {h} cells, LiDAR z {z:.3f} m, walls from {sorted(hit)}')
    print(f'start ({sx:.3f}, {sy:.3f}) yaw {yaw:.3f} rad')

    if args.png:
        from PIL import Image, ImageDraw
        rgb = Image.fromarray(image).convert('RGB').resize((w * 3, h * 3), Image.NEAREST)
        cx, cy = start[1] * 3, (h - 1 - start[0]) * 3
        ImageDraw.Draw(rgb).polygon([(cx - 8, cy - 8), (cx + 10, cy), (cx - 8, cy + 8)], fill=(40, 140, 70))
        rgb.save(args.png)
        print(f'preview: {args.png}')


if __name__ == '__main__':
    main()
