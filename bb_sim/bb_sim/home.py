"""Load a home description and turn it into wall segments at a given height."""
import math
import os

import numpy as np
import yaml


def read_home(path):
    """
    Read a home file, following `extends:`.

    A home that extends another (a path relative to its own file) adds its boxes and
    keep-out zones to the base's, adds or replaces places, and replaces any other key.
    That keeps a variant, such as the same room with clutter on the floor, to its changes.
    """
    with open(path) as stream:
        data = yaml.safe_load(stream) or {}
    if 'extends' not in data:
        return data
    merged = read_home(os.path.join(os.path.dirname(os.path.abspath(path)), data['extends']))
    for key, value in data.items():
        if key == 'extends':
            continue
        if key in ('boxes', 'keepout'):
            merged[key] = list(merged.get(key, [])) + list(value)
        elif key == 'places':
            merged[key] = {**merged.get(key, {}), **value}
        else:
            merged[key] = value
    return merged


class Home:
    """A floor plan whose shapes each occupy a height band."""

    def __init__(self, data):
        self.name = data.get('name', 'home')
        self.start_pose = tuple(float(v) for v in data.get('start_pose', (0.0, 0.0, 0.0)))
        self.wall_height = float(data.get('wall_height', 2.5))
        self.wall_thickness = float(data.get('wall_thickness', 0.1))
        self.walls = [tuple(float(v) for v in wall) for wall in data.get('walls', [])]
        self.boxes = list(data.get('boxes', []))
        self.places = {
            name: tuple(float(v) for v in pose)
            for name, pose in data.get('places', {}).items()}
        self.keepout = [
            {'name': zone.get('name', f'zone_{i}'),
             'polygon': [tuple(float(v) for v in point) for point in zone['polygon']]}
            for i, zone in enumerate(data.get('keepout', []))]
        self.approaches = {
            name: tuple(float(v) for v in pose)
            for name, pose in data.get('approaches', {}).items()}

    @classmethod
    def load(cls, path):
        return cls(read_home(path))

    def segments_at(self, height):
        """Return an (N, 4) array of x1, y1, x2, y2 for everything present at a height."""
        segments = []
        if 0.0 <= height <= self.wall_height:
            segments.extend(self.walls)
        for box in self.boxes:
            bottom, top = box['z']
            if bottom <= height <= top:
                segments.extend(box_edges(box))
        return np.array(segments, dtype=float).reshape(-1, 4)

    def prisms(self):
        """
        Return every shape in 3D, for raycast.cone3d.

        segments: (N, 4) vertical faces as x1, y1, x2, y2, with bands: (N, 2) bottom, top.
        boxes: (M, 8) cx, cy, cos(yaw), sin(yaw), half x, half y, bottom, top.
        """
        segments, bands, boxes = [], [], []
        for wall in self.walls:
            segments.append(wall)
            bands.append((0.0, self.wall_height))
        for box in self.boxes:
            bottom, top = (float(v) for v in box['z'])
            for edge in box_edges(box):
                segments.append(edge)
                bands.append((bottom, top))
            yaw = float(box.get('yaw', 0.0))
            boxes.append((
                float(box['centre'][0]), float(box['centre'][1]), math.cos(yaw), math.sin(yaw),
                box['size'][0] / 2.0, box['size'][1] / 2.0, bottom, top))
        return (np.array(segments, dtype=float).reshape(-1, 4),
                np.array(bands, dtype=float).reshape(-1, 2),
                np.array(boxes, dtype=float).reshape(-1, 8))

    def outlines(self):
        """Return (name, corners) for every shape, walls as two-point outlines."""
        shapes = [(f'wall_{i}', [wall[:2], wall[2:]]) for i, wall in enumerate(self.walls)]
        shapes.extend((box['name'], box_corners(box)) for box in self.boxes)
        return shapes

    def clearance(self, polygon):
        """
        Return the gap from a floor polygon to the nearest shape at any height, and its name.

        The polygon stands for the robot from the floor to the top of the mast, so a
        table top over the deck counts as touching. A gap of 0 means touching or overlapping.
        """
        best, nearest = math.inf, ''
        for name, outline in self.outlines():
            gap = polygon_gap(polygon, outline)
            if gap < best:
                best, nearest = gap, name
        return best, nearest

    def standoff(self, target, heading, length, width, gap, step=0.005):
        """Return the pose facing heading, backed off from target until gap clear of all shapes."""
        distance = 0.0
        while distance < 20.0:
            pose = (target[0] - distance * math.cos(heading),
                    target[1] - distance * math.sin(heading), heading)
            if self.clearance(footprint(pose, length, width))[0] >= gap:
                return pose
            distance += step
        raise ValueError(f'no clear standoff from {target}')


def box_corners(box):
    """Return the four corners of a box, in order round its outline."""
    cx, cy = box['centre']
    half_x, half_y = box['size'][0] / 2.0, box['size'][1] / 2.0
    cos_yaw, sin_yaw = math.cos(box.get('yaw', 0.0)), math.sin(box.get('yaw', 0.0))
    corners = []
    for dx, dy in ((-half_x, -half_y), (half_x, -half_y), (half_x, half_y), (-half_x, half_y)):
        corners.append((cx + dx * cos_yaw - dy * sin_yaw, cy + dx * sin_yaw + dy * cos_yaw))
    return corners


def box_edges(box):
    """Return the four edges of a box as x1, y1, x2, y2."""
    corners = box_corners(box)
    return [corners[i] + corners[(i + 1) % 4] for i in range(4)]


def footprint(pose, length, width, margin=0.0):
    """Return the corners of a rectangle centred on a pose (x, y, yaw)."""
    x, y, yaw = pose
    half_x, half_y = length / 2.0 + margin, width / 2.0 + margin
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return [(x + dx * cos_yaw - dy * sin_yaw, y + dx * sin_yaw + dy * cos_yaw)
            for dx, dy in ((half_x, half_y), (-half_x, half_y),
                           (-half_x, -half_y), (half_x, -half_y))]


def polygon_gap(a, b):
    """Return the distance between two convex outlines (a 2-point outline is a segment)."""
    edges_a, edges_b = _edges(a), _edges(b)
    for p, q in edges_a:
        for r, s in edges_b:
            if _segments_cross(p, q, r, s):
                return 0.0
    if (len(a) > 2 and any(_inside(point, a) for point in b)) or (
            len(b) > 2 and any(_inside(point, b) for point in a)):
        return 0.0
    return min(
        min(_point_segment(p, r, s) for p in a for r, s in edges_b),
        min(_point_segment(p, r, s) for p in b for r, s in edges_a))


def _edges(outline):
    if len(outline) == 2:
        return [(outline[0], outline[1])]
    return [(outline[i], outline[(i + 1) % len(outline)]) for i in range(len(outline))]


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _segments_cross(p, q, r, s):
    d1, d2 = _cross(r, s, p), _cross(r, s, q)
    d3, d4 = _cross(p, q, r), _cross(p, q, s)
    return ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0))


def _inside(point, outline):
    signs = [_cross(outline[i], outline[(i + 1) % len(outline)], point) >= 0
             for i in range(len(outline))]
    return all(signs) or not any(signs)


def _point_segment(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    length2 = ax * ax + ay * ay
    t = 0.0
    if length2 > 0:
        t = max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / length2))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)
