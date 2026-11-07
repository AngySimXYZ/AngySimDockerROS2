#!/usr/bin/env python3
# Copyright 2026 Alejandro Daniel José Gómez Flórez.
# Licensed under the MIT License.
"""
An occupancy map, for nav2_map_server, from an AngySim scenario's walls.

The simulator's world frame is the map frame: the noisy pose and the goal
are published in `map`, so a map drawn from the scenario's own geometry lines
up with them exactly, with no mapping run. Every `static_obstacle` is drawn,
the shapes the scenario loader knows:

    rectangle, mode "segment"   centred on start → end, as long as it, `thickness` wide
    rectangle, mode "center"    `length` along `yaw`, `thickness` across
    circle                      `position`, `radius`

What is not an obstacle is free, outside the walls included: AMCL's lidar
model reads only the obstacles, and the robot never leaves the arena.

    scenario_to_map.py robot-waver-docking.json maps/robot_waver_docking
    scenario_to_map.py robot-waver-docking.json maps/robot_waver_docking --resolution 0.02

writes maps/robot_waver_docking.pgm and maps/robot_waver_docking.yaml.
"""

import argparse
import json
import math
from pathlib import Path

FREE = 254
OCCUPIED = 0


def rectangle(spec):
    """(centre x, centre y, length, thickness, yaw) of a rectangle obstacle."""
    if spec['mode'] == 'segment':
        (x1, y1), (x2, y2) = (spec['start']['x'], spec['start']['y']), (spec['end']['x'], spec['end']['y'])
        return (x1 + x2) / 2, (y1 + y2) / 2, math.hypot(x2 - x1, y2 - y1), spec['thickness'], math.atan2(y2 - y1, x2 - x1)
    if spec['mode'] == 'center':
        return spec['center']['x'], spec['center']['y'], spec['length'], spec['thickness'], spec['yaw']
    raise ValueError(f"rectangle mode {spec['mode']!r} is not one the scenario loader knows")


def obstacles(scenario):
    """Each static obstacle as a test: (bounds, contains(x, y))."""
    shapes = []
    for entity in scenario.get('entities', []):
        if entity.get('kind') != 'static_obstacle':
            continue
        if entity.get('shape') == 'circle':
            cx, cy, r = entity['position']['x'], entity['position']['y'], entity['radius']
            shapes.append(((cx - r, cy - r, cx + r, cy + r),
                           lambda x, y, cx=cx, cy=cy, r=r: (x - cx) ** 2 + (y - cy) ** 2 <= r * r))
        elif entity.get('shape') == 'rectangle':
            cx, cy, length, thickness, yaw = rectangle(entity['rectangle'])
            c, s = math.cos(yaw), math.sin(yaw)
            half_l, half_t = length / 2, thickness / 2
            corners = [(cx + c * u - s * v, cy + s * u + c * v) for u in (-half_l, half_l) for v in (-half_t, half_t)]
            bounds = (min(p[0] for p in corners), min(p[1] for p in corners),
                      max(p[0] for p in corners), max(p[1] for p in corners))

            def inside(x, y, cx=cx, cy=cy, c=c, s=s, half_l=half_l, half_t=half_t):
                u = (x - cx) * c + (y - cy) * s
                v = -(x - cx) * s + (y - cy) * c
                return abs(u) <= half_l and abs(v) <= half_t
            shapes.append((bounds, inside))
        else:
            raise ValueError(f"static obstacle {entity.get('id')!r}: shape {entity.get('shape')!r} is not drawn")
    if not shapes:
        raise ValueError('the scenario has no static obstacles to draw')
    return shapes


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('scenario', type=Path, help='the scenario JSON')
    parser.add_argument('output', type=Path, help='output path without extension')
    parser.add_argument('--resolution', type=float, default=0.025, help='metres per cell (default 0.025)')
    parser.add_argument('--margin', type=float, default=0.5, help='free border around the obstacles, m (default 0.5)')
    args = parser.parse_args()

    shapes = obstacles(json.loads(args.scenario.read_text()))
    res = args.resolution
    x_min = min(b[0] for b, _ in shapes) - args.margin
    y_min = min(b[1] for b, _ in shapes) - args.margin
    x_max = max(b[2] for b, _ in shapes) + args.margin
    y_max = max(b[3] for b, _ in shapes) + args.margin
    # Whole cells, the origin snapped to the grid so walls on round numbers stay on cell edges.
    x_min, y_min = math.floor(x_min / res) * res, math.floor(y_min / res) * res
    width, height = math.ceil((x_max - x_min) / res), math.ceil((y_max - y_min) / res)

    cells = bytearray([FREE]) * (width * height)
    for (bx0, by0, bx1, by1), inside in shapes:
        for row in range(max(0, int((by0 - y_min) / res) - 1), min(height, int((by1 - y_min) / res) + 2)):
            y = y_min + (row + 0.5) * res
            for col in range(max(0, int((bx0 - x_min) / res) - 1), min(width, int((bx1 - x_min) / res) + 2)):
                if inside(x_min + (col + 0.5) * res, y):
                    # The PGM's first row is the map's top, the largest y.
                    cells[(height - 1 - row) * width + col] = OCCUPIED

    args.output.parent.mkdir(parents=True, exist_ok=True)
    pgm = args.output.with_suffix('.pgm')
    pgm.write_bytes(f'P5\n# {args.scenario.name}\n{width} {height}\n255\n'.encode() + bytes(cells))
    args.output.with_suffix('.yaml').write_text(
        f'# Drawn by scenario_to_map.py from {args.scenario.name}; the simulator\'s world frame is map.\n'
        f'image: {pgm.name}\n'
        'mode: trinary\n'
        f'resolution: {res}\n'
        f'origin: [{x_min:.4f}, {y_min:.4f}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n'
    )
    print(f'{pgm} ({width} x {height} cells of {res} m, origin {x_min:.3f}, {y_min:.3f})')


if __name__ == '__main__':
    main()
