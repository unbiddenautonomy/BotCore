#!/usr/bin/env python3
"""
Turn an Apple RoomPlan scan (USDZ) into a draft home file for bb_sim.

    pip install usd-core numpy
    python3 tools/roomplan_to_home.py RoomMap.usdz draft_home.yaml

RoomPlan stores every wall, door, window and piece of furniture as a box. This script
squares the plan to its main walls, moves it so every coordinate is positive, and writes:

- walls as centre lines, with the open doors cut out of them;
- furniture as boxes with their height bands;
- doors and windows as comments, so you can decide which are open.

The output is a draft. RoomPlan misses glass, draws floating furniture as solid to the
floor and cuts long pieces short, so check it against photos of the room and correct it
by hand. bb_sim/homes/bedroom_suite.yaml is a corrected file, with notes on what changed.
"""
import math
import sys
import tempfile
import zipfile

import numpy as np
from pxr import Gf, Usd, UsdGeom

MARGIN = 0.5  # m of floor kept round the scan after moving it to positive coordinates


def meshes(usdz):
    """Return {name: (points (N, 3) as x, y, height)} for every mesh, Y-up turned Z-up."""
    folder = tempfile.mkdtemp()
    with zipfile.ZipFile(usdz) as archive:
        archive.extractall(folder)
        root = next(n for n in archive.namelist() if n.endswith('.usda') and '/' not in n)
    stage = Usd.Stage.Open(f'{folder}/{root}')
    shapes = {}
    for prim in stage.Traverse():
        if prim.GetTypeName() != 'Mesh':
            continue
        transform = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        raw = UsdGeom.Mesh(prim).GetPointsAttr().Get()
        points = [transform.Transform(Gf.Vec3d(p)) for p in raw]
        # USD here is Y up with Z towards the viewer: the floor plan is (x, -z).
        shapes[prim.GetName()] = np.array([[p[0], -p[2], p[1]] for p in points])
    return shapes


def min_rect(points):
    """Return the smallest rectangle round 2D points: centre, (long, short), long side angle."""
    hull = points[convex_hull(points)]
    best = None
    for i in range(len(hull)):
        edge = hull[(i + 1) % len(hull)] - hull[i]
        angle = math.atan2(edge[1], edge[0])
        c, s = math.cos(angle), math.sin(angle)
        local = hull @ np.array([[c, -s], [s, c]])
        lo, hi = local.min(axis=0), local.max(axis=0)
        area = np.prod(hi - lo)
        if best is None or area < best[0]:
            mid = (lo + hi) / 2.0
            centre = np.array([[c, -s], [s, c]]) @ mid
            size = hi - lo
            if size[1] > size[0]:
                size, angle = size[::-1], angle + math.pi / 2.0
            best = (area, centre, size, angle)
    return best[1], best[2], best[3]


def convex_hull(points):
    """Return the indices of the convex hull of 2D points, counter-clockwise (monotone chain)."""
    order = sorted(range(len(points)), key=lambda i: (points[i][0], points[i][1]))

    def cross(o, a, b):
        return ((points[a][0] - points[o][0]) * (points[b][1] - points[o][1]) -
                (points[a][1] - points[o][1]) * (points[b][0] - points[o][0]))
    lower, upper = [], []
    for i in order:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], i) <= 0:
            lower.pop()
        lower.append(i)
    for i in reversed(order):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], i) <= 0:
            upper.pop()
        upper.append(i)
    return lower[:-1] + upper[:-1]


def main(usdz, out):
    shapes = meshes(usdz)
    walls = {n: p for n, p in shapes.items() if n.startswith('Wall')}
    # The floor is where the walls stand: RoomPlan's floor mesh dips below it.
    floor = min(p[:, 2].min() for p in walls.values())
    # Square the plan to the longest wall.
    longest = max(walls.values(), key=lambda p: min_rect(p[:, :2])[1][0])
    turn = -(min_rect(longest[:, :2])[2] % (math.pi / 2.0))
    if turn < -math.pi / 4.0:
        turn += math.pi / 2.0
    c, s = math.cos(turn), math.sin(turn)
    for name, pts in shapes.items():
        pts[:, :2] = pts[:, :2] @ np.array([[c, s], [-s, c]])
        pts[:, 2] -= floor
    low = np.min([p[:, :2].min(axis=0) for p in shapes.values()], axis=0) - MARGIN
    for pts in shapes.values():
        pts[:, :2] -= low

    lines = ['# Draft home from a RoomPlan scan: check it against photos before use.',
             f'name: {out.rsplit("/", 1)[-1].rsplit(".", 1)[0]}', 'start_pose: [1.0, 1.0, 0.0]',
             'wall_height: %.2f' % max(p[:, 2].max() for n, p in walls.items()),
             'wall_thickness: 0.1', 'walls:']
    for name in sorted(walls, key=lambda n: int(n[4:])):
        centre, size, angle = min_rect(walls[name][:, :2])
        d = np.array([math.cos(angle), math.sin(angle)]) * size[0] / 2.0
        a, b = centre - d, centre + d
        lines.append(f'  - [{a[0]:.2f}, {a[1]:.2f}, {b[0]:.2f}, {b[1]:.2f}]'
                     f'   # {name}, {size[1]:.2f} m thick')
    lines.append('# Openings (cut the open ones out of their walls by hand):')
    for name in sorted(n for n in shapes if n.startswith(('Door', 'Window'))):
        centre, size, angle = min_rect(shapes[name][:, :2])
        z = shapes[name][:, 2]
        lines.append(f'#   {name}: centre [{centre[0]:.2f}, {centre[1]:.2f}], width {size[0]:.2f},'
                     f' z [{z.min():.2f}, {z.max():.2f}]')
    lines.append('boxes:')
    skip = ('Wall', 'Door', 'Window', 'Floor')
    for name in sorted(n for n in shapes if not n.startswith(skip)):
        centre, size, angle = min_rect(shapes[name][:, :2])
        z = shapes[name][:, 2]
        lines.append(f'  - {{name: {name}, centre: [{centre[0]:.2f}, {centre[1]:.2f}],'
                     f' size: [{size[0]:.2f}, {size[1]:.2f}], yaw: {angle:.3f},'
                     f' z: [{max(0.0, z.min()):.2f}, {z.max():.2f}]}}')
    lines += ['places: {}', '']
    with open(out, 'w') as stream:
        stream.write('\n'.join(lines))


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
