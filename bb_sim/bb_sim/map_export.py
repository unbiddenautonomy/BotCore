"""
Write a home as Nav2 map files: the map the lidar would build, and a keep-out mask.

The map holds what is present at the lidar's height, as a SLAM map of the home
would. Given the robot's height too, it also holds the overhangs: furniture whose
underside is above the lidar but below the top of the robot, such as a table top,
which the robot's saved map has marked by hand. The mask marks each keep-out zone
of the home as occupied, for Nav2's KeepoutFilter. Both are a PGM image with a YAML
file, as nav2_map_server reads.

Usage: ros2 run bb_sim map_export <home.yaml> <output_dir> [lidar_height]
"""
import math
import os
import sys

from bb_sim.home import box_corners, Home
import numpy as np
import yaml

RESOLUTION = 0.05  # m per cell
BORDER = 1.0       # m of free floor round the home's walls


def grid_frame(home, resolution=RESOLUTION, border=BORDER):
    """Return (origin_x, origin_y, width, height) of a grid that covers the home."""
    xs = [v for wall in home.walls for v in (wall[0], wall[2])] or [0.0]
    ys = [v for wall in home.walls for v in (wall[1], wall[3])] or [0.0]
    origin_x, origin_y = min(xs) - border, min(ys) - border
    width = int(math.ceil((max(xs) + border - origin_x) / resolution))
    height = int(math.ceil((max(ys) + border - origin_y) / resolution))
    return origin_x, origin_y, width, height


def occupancy(home, height, resolution=RESOLUTION, border=BORDER):
    """Return a boolean (rows, cols) grid, row 0 at the bottom, of what is present at a height."""
    origin_x, origin_y, width, rows = grid_frame(home, resolution, border)
    grid = np.zeros((rows, width), dtype=bool)
    for x1, y1, x2, y2 in home.segments_at(height):
        steps = max(1, int(math.ceil(math.hypot(x2 - x1, y2 - y1) / (resolution / 2.0))))
        t = np.linspace(0.0, 1.0, steps + 1)
        cols = ((x1 + t * (x2 - x1) - origin_x) / resolution).astype(int)
        rws = ((y1 + t * (y2 - y1) - origin_y) / resolution).astype(int)
        keep = (cols >= 0) & (cols < width) & (rws >= 0) & (rws < rows)
        grid[rws[keep], cols[keep]] = True
    return grid


def overhangs(home, low, high, resolution=RESOLUTION, border=BORDER):
    """Return a boolean grid, like occupancy(), true under every box with low < bottom <= high."""
    origin_x, origin_y, width, rows = grid_frame(home, resolution, border)
    xs = origin_x + (np.arange(width) + 0.5) * resolution
    ys = origin_y + (np.arange(rows) + 0.5) * resolution
    px, py = np.meshgrid(xs, ys)
    grid = np.zeros((rows, width), dtype=bool)
    for box in home.boxes:
        if low < float(box['z'][0]) <= high:
            grid |= inside_polygon(px, py, box_corners(box))
    return grid


def keepout_mask(home, resolution=RESOLUTION, border=BORDER):
    """Return a boolean grid, like occupancy(), true inside every keep-out zone."""
    origin_x, origin_y, width, rows = grid_frame(home, resolution, border)
    xs = origin_x + (np.arange(width) + 0.5) * resolution
    ys = origin_y + (np.arange(rows) + 0.5) * resolution
    px, py = np.meshgrid(xs, ys)
    mask = np.zeros((rows, width), dtype=bool)
    for zone in home.keepout:
        mask |= inside_polygon(px, py, zone['polygon'])
    return mask


def inside_polygon(px, py, polygon):
    """Even-odd test of grid points against a polygon given as [[x, y], ...]."""
    inside = np.zeros(px.shape, dtype=bool)
    count = len(polygon)
    for i in range(count):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % count]
        crosses = (y1 > py) != (y2 > py)
        with np.errstate(divide='ignore', invalid='ignore'):
            at_x = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (px < at_x)
    return inside


def write_map(directory, name, grid, home, resolution=RESOLUTION, border=BORDER):
    """Write <name>.pgm and <name>.yaml. Occupied cells are black. Return the YAML path."""
    origin_x, origin_y, _, _ = grid_frame(home, resolution, border)
    image = np.where(grid, 0, 254).astype(np.uint8)[::-1]  # PGM rows run top down.
    os.makedirs(directory, exist_ok=True)
    pgm = os.path.join(directory, name + '.pgm')
    with open(pgm, 'wb') as stream:
        stream.write(f'P5\n{image.shape[1]} {image.shape[0]}\n255\n'.encode())
        stream.write(image.tobytes())
    path = os.path.join(directory, name + '.yaml')
    with open(path, 'w') as stream:
        yaml.safe_dump({
            'image': name + '.pgm', 'mode': 'trinary', 'resolution': resolution,
            'origin': [origin_x, origin_y, 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.25}, stream)
    return path


def export(home, directory, lidar_height, robot_height=None):
    """Write map.yaml and keepout.yaml for a home, with overhangs if robot_height. Return paths."""
    grid = occupancy(home, lidar_height)
    if robot_height is not None:
        grid |= overhangs(home, lidar_height, robot_height)
    return (write_map(directory, 'map', grid, home),
            write_map(directory, 'keepout', keepout_mask(home), home))


def main():
    if len(sys.argv) not in (3, 4):
        print(__doc__)
        sys.exit(1)
    height = float(sys.argv[3]) if len(sys.argv) == 4 else 0.27
    for path in export(Home.load(sys.argv[1]), sys.argv[2], height):
        print(path)
