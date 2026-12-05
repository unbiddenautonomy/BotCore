"""
Remember what the forward range sensors have seen, so a near obstacle stays seen.

The range sensors are rows of narrow cones. Between two rows there is a band
that neither sees up close: a chair seat between rows is seen from 0.4 m away
and lost again as the base nears it. The memory keeps each sighting, in the
odom frame, until the same row of sensors looks through that spot from far
enough away to see it, until it is far behind the base, or until it is old.

Pure numpy, no ROS. range_memory.py is the node around it.
"""
import math

import numpy as np


class RangeMemory:
    """Obstacle points in the odom frame, each tagged with the sensor row that saw it."""

    def __init__(self, fov, max_range, blind_range, arc_step=math.radians(2.0),
                 keep_radius=3.0, max_age=60.0, see_through_margin=0.05, cell=0.02):
        self.fov = fov
        self.max_range = max_range
        self.blind_range = blind_range
        self.arc_step = arc_step
        self.keep_radius = keep_radius
        self.max_age = max_age
        self.margin = see_through_margin
        self.cell = cell
        # Columns: x, y, z, row, time.
        self.points = np.zeros((0, 5))

    def update(self, readings, robot_xy, now):
        """
        Add new sightings and clear what is seen to be free.

        readings: list of (x, y, yaw, height, row, distance) for each sensor in the
        odom frame. distance is inf, or outside min..max range, when nothing is seen.
        """
        self._clear(readings)
        fresh = [self._arc(x, y, yaw, height, row, distance, now)
                 for x, y, yaw, height, row, distance in readings
                 if math.isfinite(distance) and distance <= self.max_range]
        if fresh:
            self.points = np.vstack([self.points, *fresh])
        self._forget(robot_xy, now)
        self._merge()

    def obstacles(self):
        """Return an (N, 3) array of x, y, z in the odom frame."""
        return self.points[:, :3].copy()

    def _arc(self, x, y, yaw, height, row, distance, now):
        count = max(2, int(round(self.fov / self.arc_step)) + 1)
        bearings = yaw + np.linspace(-self.fov / 2.0, self.fov / 2.0, count)
        arc = np.empty((count, 5))
        arc[:, 0] = x + distance * np.cos(bearings)
        arc[:, 1] = y + distance * np.sin(bearings)
        arc[:, 2] = height
        arc[:, 3] = row
        arc[:, 4] = now
        return arc

    def _clear(self, readings):
        """Drop points that a sensor of the same row now sees past, from beyond its blind range."""
        if not len(self.points):
            return
        keep = np.ones(len(self.points), dtype=bool)
        for x, y, yaw, _height, row, distance in readings:
            seen_to = min(distance, self.max_range) if math.isfinite(distance) else self.max_range
            dx, dy = self.points[:, 0] - x, self.points[:, 1] - y
            reach = np.hypot(dx, dy)
            bearing = np.abs(np.angle(np.exp(1j * (np.arctan2(dy, dx) - yaw))))
            seen_free = (
                (self.points[:, 3] == row)
                & (bearing <= self.fov / 2.0)
                & (reach > self.blind_range)
                & (reach < seen_to - self.margin))
            keep &= ~seen_free
        self.points = self.points[keep]

    def _merge(self):
        """Keep one point per grid cell and row, the newest, so the memory stays small."""
        if not len(self.points):
            return
        newest_first = self.points[::-1]
        keys = np.column_stack([
            np.round(newest_first[:, 0] / self.cell), np.round(newest_first[:, 1] / self.cell),
            newest_first[:, 3]])
        _, first = np.unique(keys, axis=0, return_index=True)
        self.points = newest_first[np.sort(first)][::-1]

    def _forget(self, robot_xy, now):
        if not len(self.points):
            return
        near = np.hypot(self.points[:, 0] - robot_xy[0],
                        self.points[:, 1] - robot_xy[1]) <= self.keep_radius
        young = now - self.points[:, 4] <= self.max_age
        self.points = self.points[near & young]


def blind_range(row_spacing, fov):
    """Return how far a cone must spread to cover the gap halfway to the next row."""
    return (row_spacing / 2.0) / math.tan(fov / 2.0)
