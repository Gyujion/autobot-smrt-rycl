"""Place the scene's can, PET and carton at random free spots of the arena: writes sim/random_objects.usda (scene.usda with
the three objects moved, still lying, random yaw) and prints the matching mission fake_objects string.

    python3 sim/random_objects.py [--seed N]
    $ISAAC_SIM_PYTHON sim/run_virtual.py random_objects   (by name: a .usda path is also handed to Kit, which then
                                                         does not load the scene)
    ros2 launch waffle_mission mission.launch.py fake:=ai use_sim_time:=true fake_objects:="<printed string>"

A spot is free when it is WALL_GAP from every wall of the Nav2 map (maps/arena.yaml, the same arena as the scene),
west of BIN_X (the bin staging spots are at x 1.65-1.70), START_GAP from the robot start mark and OBJECT_GAP from the
other objects.
"""
import argparse
import math
import random
from pathlib import Path

from PIL import Image

HERE = Path(__file__).resolve().parent
MAP = HERE.parent / 'ros_ws/src/navigation/maps/arena.pgm'
RES, ORIGIN = 0.02, (-0.1, -0.1)  # maps/arena.yaml
WALL_GAP, OBJECT_GAP, START_GAP, START, BIN_X = 0.25, 0.45, 0.45, (0.55, 0.55), 1.35
# prim, mission category, z and lying orientation (w, x, y, z) from scene.usda
OBJECTS = [('coke_0', 'can', 0.025, (0.62031305, 0.62031305, 0.33942854, 0.33942854)),
           ('bottle_01', 'pet', 0.03, (0.657501, 0.26017794, -0.6575008, 0.260178)),
           ('carton', 'carton', 0.02, (0.70710677, -0.70710677, 0.0, 0.0))]


def yawed(q, yaw):
    """World yaw rotation applied to q (w, x, y, z)."""
    cw, sz = math.cos(yaw / 2), math.sin(yaw / 2)
    w, x, y, z = q
    return (cw * w - sz * z, cw * x - sz * y, cw * y + sz * x, cw * z + sz * w)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--seed', type=int, help='same seed, same layout')
    args = ap.parse_args()
    rng = random.Random(args.seed)
    im = Image.open(MAP)
    w, h = im.size
    px = im.load()
    walls = [(ORIGIN[0] + (i + 0.5) * RES, ORIGIN[1] + (h - j - 0.5) * RES)
             for j in range(h) for i in range(w) if px[i, j] < 100]
    free = [(ORIGIN[0] + (i + 0.5) * RES, ORIGIN[1] + (h - j - 0.5) * RES)
            for j in range(h) for i in range(w) if px[i, j] > 250]
    free = [p for p in free if p[0] < BIN_X and math.dist(p, START) >= START_GAP
            and all(math.dist(p, q) >= WALL_GAP for q in walls)]
    placed = []
    for _ in OBJECTS:
        spots = [p for p in free if all(math.dist(p, q) >= OBJECT_GAP for q in placed)]
        if not spots:
            raise SystemExit('no free spot left: try another --seed')
        placed.append(rng.choice(spots))
    lines = ['#usda 1.0', '(', '    defaultPrim = "World"',
             f'    doc = "scene.usda with the can, PET and carton at random spots (sim/random_objects.py, seed {args.seed})"',
             # stage metadata is not inherited from a sublayer: without the time range the timeline does not run
             # (no physics, the virtual OpenCR never powers on)
             '    endTimeCode = 1000000', '    metersPerUnit = 1', '    startTimeCode = 0', '    subLayers = [',
             '        @./scene.usda@', '    ]', '    timeCodesPerSecond = 30', '    upAxis = "Z"', ')', '',
             'over "World"', '{']
    fake = []
    for (prim, cat, z, q), (x, y) in zip(OBJECTS, placed):
        qw, qx, qy, qz = yawed(q, rng.uniform(-math.pi, math.pi))
        lines += [f'    over "{prim}"', '    {', f'        double3 xformOp:translate = ({x:.3f}, {y:.3f}, {z})',
                  f'        quatf xformOp:orient = ({qw:.6f}, {qx:.6f}, {qy:.6f}, {qz:.6f})', '    }', '']
        fake.append(f'{cat} {x:.3f} {y:.3f}')
    lines += ['}', '']
    (HERE / 'random_objects.usda').write_text('\n'.join(lines))
    print(', '.join(fake))


if __name__ == '__main__':
    main()
