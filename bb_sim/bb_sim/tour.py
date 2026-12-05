"""Follow a home's tour: the waypoints, and the steering that room_tour and its test share."""
import math

import yaml

SPEED = 0.15          # m/s, the base's cap without a head camera
TURN = 0.5            # rad/s at most
AIM = 0.12            # rad: turn on the spot until the heading is this close
REACHED = 0.08        # m
STUCK_AFTER = 30.0    # s with no progress towards a waypoint before it is skipped


def wrap(angle):
    return math.remainder(angle, 2.0 * math.pi)


def command(pose, target):
    """Return (linear, angular) towards a target: turn on the spot, then drive and steer."""
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    distance = math.hypot(dx, dy)
    error = wrap(math.atan2(dy, dx) - pose[2])
    if abs(error) > AIM:
        turn = max(-TURN, min(TURN, 1.5 * error))
        return 0.0, math.copysign(max(abs(turn), 0.15), turn)
    return min(SPEED, 0.5 * distance + 0.03), max(-0.4, min(0.4, 2.0 * error))


def load_tour(path):
    """Return the tour waypoints of a home file as (x, y) tuples."""
    with open(path) as stream:
        return [tuple(float(v) for v in point) for point in yaml.safe_load(stream)['tour']]
