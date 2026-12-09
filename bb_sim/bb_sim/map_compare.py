"""
Compare a SLAM map with the map the lidar should see in a simulated home, and draw both.

A SLAM map is an occupancy grid (as nav_msgs/OccupancyGrid data: -1 unknown, 0 to 100
occupied) in the SLAM map frame, which starts where the robot started. The true map is
map_export.occupancy() of the home at the lidar's height, in the home's frame.
"""
import math
import struct
import zlib

from bb_sim import map_export, raycast
from bb_sim.home import box_corners
import numpy as np

MATCH = 0.10  # m: a wall cell counts as found when the other map has one this close


def cells_in_home(grid, resolution, origin, start_pose, occupied=50):
    """Return (N, 2) home-frame centres of a SLAM grid's occupied cells."""
    rows, cols = np.nonzero(grid > occupied)
    x = origin[0] + (cols + 0.5) * resolution
    y = origin[1] + (rows + 0.5) * resolution
    sx, sy, syaw = start_pose
    c, s = math.cos(syaw), math.sin(syaw)
    return np.stack([sx + c * x - s * y, sy + s * x + c * y], axis=1)


def truth_cells(home, lidar_height, resolution=map_export.RESOLUTION):
    """Return (N, 2) home-frame centres of the cells the lidar should see as occupied."""
    origin_x, origin_y, _, _ = map_export.grid_frame(home, resolution)
    rows, cols = np.nonzero(map_export.occupancy(home, lidar_height, resolution))
    return np.stack([origin_x + (cols + 0.5) * resolution,
                     origin_y + (rows + 0.5) * resolution], axis=1)


def nearest(points, others, chunk=2000):
    """Distance from each point to the nearest of others."""
    if len(others) == 0:
        return np.full(len(points), np.inf)
    out = np.empty(len(points))
    for i in range(0, len(points), chunk):
        part = points[i:i + chunk]
        d2 = ((part[:, None, :] - others[None, :, :]) ** 2).sum(axis=2)
        out[i:i + chunk] = np.sqrt(d2.min(axis=1))
    return out


def compare(slam_points, true_points, match=MATCH):
    """
    Return a dict of scores.

    precision: share of the SLAM map's wall cells within match of a true wall: low when
    SLAM draws walls in the wrong place (drift, a bad loop closure).
    coverage: share of the true wall cells within match of a SLAM wall: low where the
    robot never saw a surface, such as the far side of furniture.
    """
    to_truth = nearest(slam_points, true_points)
    to_slam = nearest(true_points, slam_points)
    return {
        'slam_cells': int(len(slam_points)),
        'true_cells': int(len(true_points)),
        'precision': float((to_truth <= match).mean()) if len(slam_points) else 0.0,
        'coverage': float((to_slam <= match).mean()) if len(true_points) else 0.0,
        'median_error_m': float(np.median(to_truth)) if len(slam_points) else math.inf,
    }


def overlay(home, slam, true_points, path, resolution=map_export.RESOLUTION, scale=4):
    """
    Draw the SLAM map on the home's grid: an RGB (rows, cols, 3) array, row 0 at the top.

    slam: (grid, resolution, origin, start_pose) of the SLAM map. Free cells are white,
    unknown grey, occupied black. True walls the SLAM map missed are red, and the robot's
    path is blue.
    """
    origin_x, origin_y, width, rows = map_export.grid_frame(home, resolution)
    image = np.full((rows, width, 3), 205, dtype=np.uint8)
    grid, slam_resolution, slam_origin, start_pose = slam

    def to_cells(points):
        cols = ((points[:, 0] - origin_x) / resolution).astype(int)
        rws = ((points[:, 1] - origin_y) / resolution).astype(int)
        keep = (cols >= 0) & (cols < width) & (rws >= 0) & (rws < rows)
        return rws[keep], cols[keep]

    free = cells_in_home(np.where(grid == 0, 100, 0), slam_resolution, slam_origin, start_pose)
    image[to_cells(free)] = (255, 255, 255)
    occupied = cells_in_home(grid, slam_resolution, slam_origin, start_pose)
    missed = true_points[nearest(true_points, occupied) > MATCH]
    image[to_cells(missed)] = (220, 40, 40)
    image[to_cells(occupied)] = (0, 0, 0)
    if len(path):
        image[to_cells(np.asarray(path, dtype=float))] = (40, 90, 230)
    image = image[::-1]
    return np.repeat(np.repeat(image, scale, axis=0), scale, axis=1)


def write_png(path, image):
    """Write an RGB uint8 array as a PNG, with no imaging library."""
    rows, cols, _ = image.shape
    raw = b''.join(b'\x00' + image[r].tobytes() for r in range(rows))

    def chunk(kind, data):
        body = kind + data
        return struct.pack('>I', len(data)) + body + struct.pack('>I', zlib.crc32(body))
    with open(path, 'wb') as stream:
        stream.write(b'\x89PNG\r\n\x1a\n')
        stream.write(chunk(b'IHDR', struct.pack('>IIBBBBB', cols, rows, 8, 2, 0, 0, 0)))
        stream.write(chunk(b'IDAT', zlib.compress(raw, 9)))
        stream.write(chunk(b'IEND', b''))


def visible_cells(home, lidar_height, poses, lidar_x, fov, points=360, every=0.2):
    """
    Return the true wall cells (as truth_cells) that the lidar hit from a path.

    poses: (x, y, yaw) of base_link along the path. Like slam_toolbox, it takes a scan
    every `every` metres of travel only.
    """
    segments = home.segments_at(lidar_height)
    step = 2.0 * math.pi / points
    angles = -fov / 2.0 + np.arange(int(round(fov / step)) + 1) * step
    truth = truth_cells(home, lidar_height)
    seen = np.zeros(len(truth), dtype=bool)
    last = None
    for x, y, yaw in poses:
        if last is not None and math.dist(last, (x, y)) < every:
            continue
        last = (x, y)
        origin = (x + lidar_x * math.cos(yaw), y + lidar_x * math.sin(yaw))
        ranges = raycast.cast(origin, angles + yaw, segments, 12.0)
        hit = np.isfinite(ranges)
        hits = np.stack([origin[0] + ranges[hit] * np.cos(angles[hit] + yaw),
                         origin[1] + ranges[hit] * np.sin(angles[hit] + yaw)], axis=1)
        if len(hits):
            seen |= nearest(truth, hits) <= map_export.RESOLUTION
    return truth[seen]


def by_area(areas, slam_points, true_points, match=MATCH):
    """Return {area: compare()} for the cells inside each area's polygon."""
    out = {}
    for name, polygon in areas.items():
        def inside(cells):
            if len(cells) == 0:
                return cells
            return cells[map_export.inside_polygon(cells[:, 0], cells[:, 1], polygon)]
        out[name] = compare(inside(slam_points), inside(true_points), match)
    return out


def to_frame(frame, pose):
    """Return a pose (x, y, yaw) given in the map, in the frame of another pose."""
    fx, fy, fyaw = frame
    dx, dy = pose[0] - fx, pose[1] - fy
    c, s = math.cos(fyaw), math.sin(fyaw)
    return (c * dx + s * dy, -s * dx + c * dy, math.remainder(pose[2] - fyaw, 2.0 * math.pi))


def draw_points(image, home, points, colour, resolution=map_export.RESOLUTION):
    """Colour the cells of home-frame points on an image made by overlay()."""
    origin_x, origin_y, width, rows = map_export.grid_frame(home, resolution)
    scale = image.shape[0] // rows
    cols = ((points[:, 0] - origin_x) / resolution).astype(int)
    rws = ((points[:, 1] - origin_y) / resolution).astype(int)
    keep = (cols >= 0) & (cols < width) & (rws >= 0) & (rws < rows)
    for r, c in zip(rows - 1 - rws[keep], cols[keep]):
        image[r * scale:(r + 1) * scale, c * scale:(c + 1) * scale] = colour
    return image


def add_overhangs(grid, resolution, origin, start_pose, home, low, high):
    """
    Return a copy of a SLAM grid with the overhangs drawn in as occupied.

    An overhang is a shape whose underside is above the lidar (low) but within the robot's
    height (high), such as a bed or a wall-hung TV bench: the lidar sees under it, so the
    SLAM map leaves it out, but the base must keep clear of it. On the robot they are
    marked once on the saved map; here they come from the home.
    """
    out = grid.copy()
    rows, cols = np.indices(grid.shape)
    x = origin[0] + (cols + 0.5) * resolution
    y = origin[1] + (rows + 0.5) * resolution
    for box in home.boxes:
        bottom = float(box['z'][0])
        if not low < bottom <= high:
            continue
        corners = [to_frame(start_pose, (cx, cy, 0.0))[:2] for cx, cy in box_corners(box)]
        out[inside_box(x, y, corners)] = 100
    return out


def inside_box(x, y, corners):
    """Return true where points lie inside a convex outline (corners in either winding)."""
    signs = []
    for i in range(len(corners)):
        (ax, ay), (bx, by) = corners[i], corners[(i + 1) % len(corners)]
        signs.append((bx - ax) * (y - ay) - (by - ay) * (x - ax) >= 0)
    signs = np.array(signs)
    return signs.all(axis=0) | (~signs).all(axis=0)
