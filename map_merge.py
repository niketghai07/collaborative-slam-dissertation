#!/usr/bin/env python3
"""
Merges two saved occupancy grid maps into one, using the measured offset
between the two starting positions.

To merge two maps use the below command: 

python3 map_merge.py merge mapA mapB --dx 2.30 --dy -2.02 --dyaw 82
	
Search for the offset that fits best, to check the measured one:

	python3 map_merge.py search mapA mapB

Compare two maps and report how closely they agree:
    
	python3 map_merge.py compare merged groundtruth --align

Map names are given without extension. Both <name>.pgm and <name>.yaml
must be present.
"""

import argparse
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image

OCCUPIED = 0
FREE = 254
UNKNOWN = 205


def load_map(name):
    for ext in ('.pgm', '.yaml'):
        if not os.path.exists(name + ext):
            sys.exit(f'cannot find {name}{ext}')

    with open(name + '.yaml') as f:
        meta = yaml.safe_load(f)

    grid = np.array(Image.open(name + '.pgm').convert('L'))
    return grid, meta['resolution'], meta['origin']


def to_points(grid, res, origin):
    """
    Convert a grid of cells into real-world coordinates in metres"""
    h, w = grid.shape
    rows, cols = np.mgrid[0:h, 0:w]

    x = origin[0] + cols * res
    y = origin[1] + (h - 1 - rows) * res

    occ = grid == OCCUPIED
    free = grid == FREE

    return (np.stack([x[occ], y[occ]], axis=1),
            np.stack([x[free], y[free]], axis=1))


def move(points, dx, dy, dyaw):
    """Rotate the points by dyaw degrees, then shift them by dx and dy."""
    if len(points) == 0:
        return points

    t = math.radians(dyaw)
    rotation = np.array([[math.cos(t), -math.sin(t)],
                         [math.sin(t), math.cos(t)]])

    return points @ rotation.T + np.array([dx, dy])


def to_grid(layers, res):
    """
    Draw the points back onto a single grid. Free space is drawn first and
    obstacles on top, so where the two maps disagree the obstacle wins.
    """
    allpts = np.vstack([p for occ, free in layers
                        for p in (occ, free) if len(p)])

    minx, miny = allpts.min(axis=0) - res * 2
    maxx, maxy = allpts.max(axis=0) + res * 2

    w = int(math.ceil((maxx - minx) / res)) + 1
    h = int(math.ceil((maxy - miny) / res)) + 1
    grid = np.full((h, w), UNKNOWN, dtype=np.uint8)

    def index(points):
        c = np.round((points[:, 0] - minx) / res).astype(int)
        r = (h - 1) - np.round((points[:, 1] - miny) / res).astype(int)
        ok = (c >= 0) & (c < w) & (r >= 0) & (r < h)
        return r[ok], c[ok]

    for occ, free in layers:
        if len(free):
            r, c = index(free)
            grid[r, c] = FREE

    for occ, free in layers:
        if len(occ):
            r, c = index(occ)
            grid[r, c] = OCCUPIED

    return grid, (minx, miny)


def save_map(grid, origin, res, name):
    Image.fromarray(grid, mode='L').save(name + '.pgm')

    meta = {
        'image': os.path.basename(name) + '.pgm',
        'mode': 'trinary',
        'resolution': res,
        'origin': [float(origin[0]), float(origin[1]), 0.0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.25,
    }
    with open(name + '.yaml', 'w') as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)

    print(f'wrote {name}.pgm and {name}.yaml')


def nearby(points, res, spread=1):
    """
    Build a set of cell coordinates, widened by a cell or more.

    The widening matters. Two runs never put an obstacle in exactly the same
    cell, so asking for an exact match would make two perfectly good maps
    look completely different.
    """
    cells = set()
    base = np.round(points / res).astype(int)
    for dx in range(-spread, spread + 1):
        for dy in range(-spread, spread + 1):
            cells.update(map(tuple, base + np.array([dx, dy])))
    return cells


def hit_rate(points, cells, res):
    """What fraction of the points land on a cell in the given set."""
    if len(points) == 0:
        return 0.0
    keys = np.round(points / res).astype(int)
    return sum(1 for k in map(tuple, keys) if k in cells) / len(keys)


def search(occ_a, occ_b, res):
    """
    Try a wide range of shifts and rotations and report the one that lines
    the two maps up best. Comparing this against the offset taken from the
    robot shows how far the robot's own estimate had drifted.
    """
    target = nearby(occ_a, res)

    def sweep(cx, cy, cyaw, span_xy, step_xy, span_yaw, step_yaw):
        best = (-1.0, None)
        for yaw in np.arange(cyaw - span_yaw, cyaw + span_yaw + 1e-9, step_yaw):
            t = math.radians(yaw)
            rotation = np.array([[math.cos(t), -math.sin(t)],
                                 [math.sin(t), math.cos(t)]])
            rotated = occ_b @ rotation.T
            for dx in np.arange(cx - span_xy, cx + span_xy + 1e-9, step_xy):
                for dy in np.arange(cy - span_xy, cy + span_xy + 1e-9, step_xy):
                    score = hit_rate(rotated + np.array([dx, dy]), target, res)
                    if score > best[0]:
                        best = (score, (dx, dy, yaw))
        return best

    print('coarse pass')
    score, tf = sweep(0, 0, 0, 3.5, 0.5, 180, 15)
    print(f'  {score:.3f}  dx={tf[0]:+.2f} dy={tf[1]:+.2f} dyaw={tf[2]:+.0f}')

    print('refining')
    score, tf = sweep(tf[0], tf[1], tf[2], 0.6, 0.1, 15, 3)
    print(f'  {score:.3f}  dx={tf[0]:+.2f} dy={tf[1]:+.2f} dyaw={tf[2]:+.0f}')

    print('final pass')
    score, tf = sweep(tf[0], tf[1], tf[2], 0.15, 0.025, 4, 1)
    print(f'  {score:.3f}  dx={tf[0]:+.3f} dy={tf[1]:+.3f} dyaw={tf[2]:+.0f}')

    return score, tf


def compare(occ_a, occ_b, res, align=False):
    """
    Report how closely two maps agree, counted in both directions and at
    three allowances.

    With align set, the second map is first lined up with the first. This
    removes the drift each run carries in its own right, so that what is
    left is disagreement about the shape of the room rather than about
    where the room sits.
    """
    if align:
        print('lining the two maps up first')
        _, (dx, dy, dyaw) = search(occ_a, occ_b, res)
        print(f'  offset removed: {math.hypot(dx, dy):.2f} m, {dyaw:+.0f} deg\n')
        occ_b = move(occ_b, dx, dy, dyaw)

    cells_a = set(map(tuple, np.round(occ_a / res).astype(int)))
    cells_b = set(map(tuple, np.round(occ_b / res).astype(int)))

    print(f'{"allowance":>10}{"first in second":>18}{"second in first":>18}{"overall":>10}')

    for spread, label in ((1, '5 cm'), (2, '10 cm'), (3, '15 cm')):
        wide_a = nearby(occ_a, res, spread)
        wide_b = nearby(occ_b, res, spread)

        one_way = len(cells_a & wide_b) / len(cells_a)
        other_way = len(cells_b & wide_a) / len(cells_b)
        overall = 2 * one_way * other_way / (one_way + other_way)

        print(f'{label:>10}{one_way:>17.1%}{other_way:>18.1%}{overall:>10.1%}')


def count_cells(grid, res, name):
    """Print how many cells of each kind a map holds."""
    occ = int((grid == OCCUPIED).sum())
    free = int((grid == FREE).sum())
    unknown = int((grid == UNKNOWN).sum())
    total = grid.size

    print(f'{name}: {grid.shape[1]} x {grid.shape[0]} = {total} cells')
    print(f'  obstacles   {occ}')
    print(f'  clear floor {free}  ({free * res * res:.1f} m2)')
    print(f'  never seen  {unknown}  ({100 * unknown / total:.0f}%)')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['merge', 'search', 'compare'])
    parser.add_argument('map_a')
    parser.add_argument('map_b')
    parser.add_argument('--dx', type=float, default=0.0)
    parser.add_argument('--dy', type=float, default=0.0)
    parser.add_argument('--dyaw', type=float, default=0.0)
    parser.add_argument('--out', default='merged')
    parser.add_argument('--align', action='store_true',
                        help='for compare: line the maps up before counting')
    args = parser.parse_args()

    grid_a, res, origin_a = load_map(args.map_a)
    grid_b, res_b, origin_b = load_map(args.map_b)

    if abs(res - res_b) > 1e-6:
        sys.exit('the two maps have different cell sizes')

    occ_a, free_a = to_points(grid_a, res, origin_a)
    occ_b, free_b = to_points(grid_b, res, origin_b)

    count_cells(grid_a, res, args.map_a)
    count_cells(grid_b, res, args.map_b)
    print()

    if args.mode == 'search':
        search(occ_a, occ_b, res)

    elif args.mode == 'compare':
        compare(occ_a, occ_b, res, align=args.align)

    else:
        print(f'applying dx={args.dx:+.3f} dy={args.dy:+.3f} dyaw={args.dyaw:+.0f}')

        moved_occ = move(occ_b, args.dx, args.dy, args.dyaw)
        moved_free = move(free_b, args.dx, args.dy, args.dyaw)

        grid, origin = to_grid([(occ_a, free_a), (moved_occ, moved_free)], res)
        save_map(grid, origin, res, args.out)

        before = len(set(map(tuple, np.round(occ_a / res).astype(int))))
        after = int((grid == OCCUPIED).sum())
        print(f'obstacles: {before} -> {after}  ({after / before:.2f}x)')


if __name__ == '__main__':
    main()
