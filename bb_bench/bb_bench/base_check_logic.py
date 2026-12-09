"""
The base acceptance checks' sums and pass marks, with no ROS.

Limits come from robot.yaml where it has them, and from docs/contracts.md otherwise:
- speed and turn: the drive controller caps them at limits.base_max_speed and
  base_max_turn. Measured with the wheels, a peak may overshoot the cap by PEAK_SLACK, and
  must reach REACH of it, or the motors cannot keep up with the cap;
- silence: a skill's command stream that stops must bring the base to rest within
  SKILL_LAPSE + REST_LIMIT. The arbiter counts a skill command for SKILL_LAPSE, then sends
  zero, and from zero the contract's 0.5 s for an open hand applies;
- safety stop: from the safety bridge's first stop state to rest, REST_LIMIT too;
- obstacle stop: driving at a wall, the collision monitor must stop the footprint between
  GAP_MIN and GAP_MAX from it (its margin is 6 cm).
"""
import math

import numpy as np

PEAK_SLACK = 0.05
REACH = 0.9
REST_LIMIT = 0.5      # s
SKILL_LAPSE = 0.25    # s the arbiter counts a skill command for (docs/contracts.md)
GAP_MIN = 0.03        # m
GAP_MAX = 0.15        # m
REST_SPEED = 0.01     # m/s, or rad/s for turns, that counts as at rest


def to_base(points, mount):
    """Return lidar points in the base frame, for a lidar at mount (x, y, yaw)."""
    x, y, yaw = mount
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + np.array([x, y])


def front_gap(points, length, width):
    """Return the free distance ahead of the footprint's front edge, inf with nothing ahead."""
    ahead = points[(np.abs(points[:, 1]) <= width / 2.0) & (points[:, 0] > 0.0)]
    return float(ahead[:, 0].min() - length / 2.0) if len(ahead) else math.inf


def turn_clearance(points, length, width):
    """Return how much room is left round the footprint as it turns on the spot."""
    if not len(points):
        return math.inf
    return float(np.hypot(points[:, 0], points[:, 1]).min() - math.hypot(length, width) / 2.0)


def peak(log, column):
    return max((abs(row[column]) for row in log), default=0.0)


def time_to_reach(log, column, level, since):
    """Return seconds from since until |value| first reaches level, or None."""
    for row in log:
        if row[0] >= since and abs(row[column]) >= level:
            return row[0] - since
    return None


def time_to_rest(log, since, column=1, threshold=REST_SPEED):
    """Return seconds from since until the value first drops below threshold, or None."""
    for row in log:
        if row[0] >= since and abs(row[column]) < threshold:
            return max(0.0, row[0] - since)
    return None


def limit_check(name, peaks, cap, reach_seconds):
    """Mark peak speeds (one per direction tried) against a cap. reach_seconds may hold None."""
    slowest = None if None in reach_seconds else max(reach_seconds)
    return {
        'check': name,
        'cap': cap,
        'peaks': [round(p, 4) for p in peaks],
        'reached_cap_in_s': None if slowest is None else round(slowest, 2),
        'pass': max(peaks) <= cap * (1.0 + PEAK_SLACK) and min(peaks) >= cap * REACH,
    }


def rest_check(name, seconds, limit=REST_LIMIT):
    return {
        'check': name,
        'to_rest_s': None if seconds is None else round(seconds, 3),
        'limit_s': limit,
        'pass': seconds is not None and seconds <= limit,
    }


def gap_check(gap):
    return {
        'check': 'obstacle stop gap',
        'gap_m': None if math.isinf(gap) else round(gap, 3),
        'limits_m': [GAP_MIN, GAP_MAX],
        'pass': GAP_MIN <= gap <= GAP_MAX,
    }
