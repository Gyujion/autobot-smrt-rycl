#!/usr/bin/env python3
"""Draw the Nav2 map of the Project 3 closed maze from its drawing (no SLAM): arena.pgm + arena.yaml.

    python3 make_arena_map.py [--out maps/arena] [--res 0.02] [--png preview.png]

Goes to autobot-smrt-rycl: ros_ws/src/navigation/scripts/make_arena_map.py. Coordinates are the drawing's (mm,
origin = lower left corner of the tape outline), and the map frame is the same: map (x, y) in m = drawing (x, y) / 1000,
so the start mark is (0.55, 0.55) and the yaml origin is the drawing origin minus the margin.
Drawn: the 4 outer walls (12 panels), the inner walls I1 and I2, the 14 pillars and the 3 bins. The pickup spots are
not drawn: their objects are placed at random. Trinary pgm like clean_map.py: inside the walls free, walls and bins
occupied, outside unknown.
"""
import argparse
from pathlib import Path

import numpy as np

# drawing, mm
X0, X1, Y0, Y1 = 75, 2325, 45, 1955         # outer wall centre lines
WALL, PILLAR = 20, 30                       # panel thickness, pillar side
INNER = [((1575, Y0), (1575, 460)),         # I1: from the south wall up
         ((820, Y1), (820, 1545))]          # I2: from the north wall down
PILLARS = [(x, y) for x in (X0, X1) for y in (Y0, 800, 1200, Y1)] + \
          [(x, y) for x in (820, 1575) for y in (Y0, Y1)] + [(1575, 460), (820, 1545)]
BINS = {'can': (2105, 378, 2300, 622), 'pet': (2105, 878, 2300, 1122), 'paper': (2105, 1378, 2300, 1622)}
START = (550, 550)
MARGIN = 100                                # mm of unknown around the tape outline
FREE, OCC, UNKNOWN = 254, 0, 205


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--out', default='arena', help='path without extension')
    ap.add_argument('--res', type=float, default=0.02, help='m per cell (team maps use 0.02)')
    ap.add_argument('--png', default='', help='also write a preview png (needs Pillow)')
    args = ap.parse_args()

    res = args.res * 1000                    # mm per cell
    w = int(round((2400 + 2 * MARGIN) / res))
    h = int(round((2000 + 2 * MARGIN) / res))
    grid = np.full((h, w), UNKNOWN, np.uint8)  # row 0 = bottom (flipped when written)

    def cells(x, y):
        return int(round((x + MARGIN) / res)), int(round((y + MARGIN) / res))

    def box(xa, ya, xb, yb, value):
        ca, ra = cells(min(xa, xb), min(ya, yb))
        cb, rb = cells(max(xa, xb), max(ya, yb))
        grid[ra:max(rb, ra + 1), ca:max(cb, ca + 1)] = value

    box(X0, Y0, X1, Y1, FREE)
    t = WALL / 2
    for (xa, ya), (xb, yb) in [((X0, Y0), (X1, Y0)), ((X0, Y1), (X1, Y1)), ((X0, Y0), (X0, Y1)),
                               ((X1, Y0), (X1, Y1)), *INNER]:
        box(xa - t, ya - t, xb + t, yb + t, OCC)
    for x, y in PILLARS:
        box(x - PILLAR / 2, y - PILLAR / 2, x + PILLAR / 2, y + PILLAR / 2, OCC)
    for xa, ya, xb, yb in BINS.values():
        box(xa, ya, xb, yb, OCC)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    image = np.flipud(grid)                  # pgm row 0 = top = largest y
    with open(out.with_suffix('.pgm'), 'wb') as f:
        f.write(f'P5\n# Project 3 maze drawn from the layout; {args.res} m/pixel\n{w} {h}\n255\n'.encode())
        f.write(image.tobytes())
    out.with_suffix('.yaml').write_text(
        f'image: {out.with_suffix(".pgm").name}\n'
        f'resolution: {args.res}\n'
        f'origin: [{-MARGIN / 1000}, {-MARGIN / 1000}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n')
    print(f'{out}.pgm/.yaml: {w} x {h} cells, start ({START[0] / 1000}, {START[1] / 1000}) m')

    if args.png:
        from PIL import Image, ImageDraw
        rgb = Image.fromarray(image).convert('RGB').resize((w * 3, h * 3), Image.NEAREST)
        d = ImageDraw.Draw(rgb)
        sc, sr = cells(*START)
        cx, cy = sc * 3, (h - 1 - sr) * 3
        d.polygon([(cx - 8, cy - 8), (cx + 10, cy), (cx - 8, cy + 8)], fill=(40, 140, 70))
        rgb.save(args.png)
        print(f'preview: {args.png}')


if __name__ == '__main__':
    main()
