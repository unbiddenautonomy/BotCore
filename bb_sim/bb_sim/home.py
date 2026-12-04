"""Load a home description and turn it into wall segments at a given height."""
import math

import numpy as np
import yaml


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

    @classmethod
    def load(cls, path):
        with open(path) as stream:
            return cls(yaml.safe_load(stream))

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
