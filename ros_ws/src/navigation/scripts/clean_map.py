#!/usr/bin/env python3
"""Clean a Cartographer map (pbstream_to_ros_map grayscale pgm) into a trinary map with thin, closed walls.

    python3 clean_map.py maps/map_4.yaml [--occ 0.55] [--width 2] [--gap 8] [--align]
writes maps/<name>_clean.pgm/.yaml next to it.

--align first turns the map about the map frame origin (the robot's start) so the walls run along x and y: the angle
that gives the sharpest wall histograms along both axes. The map frame turns with it, so poses saved in the old frame
no longer fit.

Steps: cells above --occ are walls; a 3x3 closing joins small gaps; the free space is the region the walls enclose
(the component of non-wall cells that holds the most free cells and does not touch the image border); only walls
touching that region are kept, so ghost lines and ray streaks outside it go; walls are thinned to their centre line
and drawn --width cells wide; wall pieces closer than --gap cells are joined by a straight line (a partition's end at a
wall corner the LiDAR rarely sees stays faint); enclosed non-wall cells are free, everything else unknown.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy import ndimage


def wall_angle(p, occ):
    """Angle (rad) to turn the map by so its walls are axis-aligned: projections of the wall cells peak hardest."""
    i, j = np.nonzero(p > occ)
    pts = np.c_[j, -i].astype(float)
    best = max(np.radians(np.arange(-45, 45, 0.05)), key=lambda a: sum(
        (np.bincount(np.round(c - c.min()).astype(int)) ** 2).sum()
        for c in (pts @ [np.cos(a), np.sin(a)], pts @ [-np.sin(a), np.cos(a)])))
    return best


def turn(p, meta, angle):
    """p turned by angle about the map frame origin, on a canvas that holds all of it; meta's origin updated."""
    r, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h, w = p.shape
    c, s = np.cos(angle), np.sin(angle)
    corners = np.array([[ox, oy], [ox + w * r, oy], [ox, oy + h * r], [ox + w * r, oy + h * r]]) @ [[c, s], [-s, c]]
    nox, noy = corners.min(0)
    nw, nh = np.ceil((corners.max(0) - corners.min(0)) / r).astype(int)
    # new pixel (j', i') -> new world -> old world (turned back) -> old pixel (j, i), all affine
    to_world = np.array([[r, 0, nox + 0.5 * r], [0, -r, noy + (nh - 0.5) * r], [0, 0, 1]])
    back = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    to_pixel = np.array([[1 / r, 0, -ox / r - 0.5], [0, -1 / r, h + oy / r - 0.5], [0, 0, 1]])
    m = (to_pixel @ back @ to_world)[:2]
    out = cv2.warpAffine(p.astype(np.float32), m, (int(nw), int(nh)), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0.5)
    meta['origin'] = [float(nox), float(noy), 0.0]
    return out


def bridge(wall, gap, width):
    """Join wall pieces whose closest cells are at most gap cells apart with a straight line, width cells wide."""
    labels, n = ndimage.label(wall, np.ones((3, 3)))
    pieces = [np.argwhere(labels == k) for k in range(1, n + 1)]
    out = wall.astype(np.uint8)
    for a in range(n):
        for b in range(a + 1, n):
            d = np.linalg.norm(pieces[a][:, None] - pieces[b][None], axis=2)
            i, j = np.unravel_index(d.argmin(), d.shape)
            if d[i, j] <= gap:
                (y0, x0), (y1, x1) = pieces[a][i], pieces[b][j]
                cv2.line(out, (int(x0), int(y0)), (int(x1), int(y1)), 1, width)
    return out > 0


def clean(p, occ, width, gap):
    """p: occupancy probability (0-1) per cell. Returns a trinary image (0 wall, 254 free, 205 unknown)."""
    wall = ndimage.binary_closing(p > occ, np.ones((3, 3)), border_value=0)
    labels, n = ndimage.label(~wall)
    border = set(np.unique(np.r_[labels[0], labels[-1], labels[:, 0], labels[:, -1]]))
    free_count = ndimage.sum(p < 0.25, labels, range(1, n + 1))
    inner = [i + 1 for i in np.argsort(free_count)[::-1] if i + 1 not in border]
    if not inner:
        raise SystemExit('walls do not enclose the free space (a gap): lower --occ or map the gap again')
    room = labels == inner[0]
    wall &= ndimage.binary_dilation(room, np.ones((3, 3)), iterations=2)
    centre = cv2.ximgproc.thinning(wall.astype(np.uint8) * 255) > 0
    wall = ndimage.binary_dilation(centre, np.ones((width, width))) if width > 1 else centre
    wall = bridge(wall, gap, width)
    enclosed = ndimage.binary_fill_holes(wall | room)
    out = np.full(p.shape, 205, np.uint8)
    out[enclosed] = 254
    out[wall] = 0
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('yaml')
    ap.add_argument('--occ', type=float, default=0.55)
    ap.add_argument('--width', type=int, default=2, help='wall width in cells')
    ap.add_argument('--gap', type=int, default=8, help='join wall pieces up to this many cells apart')
    ap.add_argument('--align', action='store_true', help='turn the map so the walls run along x and y')
    a = ap.parse_args()
    src = Path(a.yaml)
    meta = yaml.safe_load(src.read_text())
    img = cv2.imread(str(src.parent / meta['image']), cv2.IMREAD_GRAYSCALE)
    p = (255 - img.astype(float)) / 255  # map_server trinary/scale reading, negate 0
    if a.align:
        angle = wall_angle(p, 0.65)
        p = turn(p, meta, -angle)  # walls lie at angle: turn them back to the axes
        print(f'turned {-np.degrees(angle):+.2f} deg about the map origin')
    out = clean(p, a.occ, a.width, a.gap)
    name = src.stem + '_clean'
    cv2.imwrite(str(src.parent / f'{name}.pgm'), out)
    meta.update(image=f'{name}.pgm', mode='trinary', occupied_thresh=0.65, free_thresh=0.196)
    (src.parent / f'{name}.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))
    print(f'{name}: wall {(out == 0).sum()}, free {(out == 254).sum()}, unknown {(out == 205).sum()} cells')


if __name__ == '__main__':
    main()
