"""Simulated lidar scans for the offline tests, from bb_sim's homes."""
import math
from pathlib import Path

from bb_bench import scan_match
from bb_bench.odometry_calibration import compose
from bb_sim import raycast
from bb_sim.home import Home
import numpy as np

HOMES = Path(__file__).resolve().parents[2] / 'bb_sim' / 'homes'
FOV = math.radians(240.0)
STEP = 2.0 * math.pi / 360
ANGLES = -FOV / 2.0 + np.arange(int(round(FOV / STEP)) + 1) * STEP
MAX_RANGE = 12.0


class Lidar:
    """A lidar at mount (x, y, yaw) on a base, in a home, with range noise."""

    def __init__(self, home, mount=(0.24, 0.0, 0.0), noise=0.01, height=0.15, seed=1):
        self.home = Home.load(HOMES / home)
        self.segments = self.home.segments_at(height)
        self.mount = mount
        self.noise = noise
        self.rng = np.random.default_rng(seed)

    def ranges(self, base_pose):
        x, y, yaw = compose(base_pose, self.mount)
        ranges = raycast.cast((x, y), ANGLES + yaw, self.segments, MAX_RANGE)
        return ranges + self.rng.normal(0.0, self.noise, ranges.shape)

    def points(self, base_pose, scans=10):
        """Return the median of several scans as points, as the bench takes them."""
        median = scan_match.median_ranges([self.ranges(base_pose) for _ in range(scans)])
        return scan_match.to_points(median, ANGLES[0], STEP, 0.05, MAX_RANGE)
