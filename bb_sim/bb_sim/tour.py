"""Follow a home's tour: the waypoints, and the steering that room_tour and its test share."""
import math

import yaml

SPEED = 0.15          # m/s, the base's cap without a head camera
BACK_SPEED = 0.08     # m/s when backing to a waypoint
TURN = 0.5            # rad/s at most
AIM = 0.12            # rad: turn on the spot until the heading is this close
REACHED = 0.08        # m
STUCK_AFTER = 30.0    # s with no progress towards a waypoint before it is skipped


def wrap(angle):
    return math.remainder(angle, 2.0 * math.pi)


def command(pose, target, reverse=False):
    """
    Return (linear, angular) towards a target: turn on the spot, then drive and steer.

    With reverse, the robot backs to the target: its rear turns to face it.
    """
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    distance = math.hypot(dx, dy)
    facing = pose[2] + (math.pi if reverse else 0.0)
    error = wrap(math.atan2(dy, dx) - facing)
    if abs(error) > AIM:
        turn = max(-TURN, min(TURN, 1.5 * error))
        return 0.0, math.copysign(max(abs(turn), 0.15), turn)
    speed = min(BACK_SPEED if reverse else SPEED, 0.5 * distance + 0.03)
    return (-speed if reverse else speed), max(-0.4, min(0.4, 2.0 * error))


def load_tour(path):
    """
    Return the tour of a home file as (x, y, reverse) tuples.

    A waypoint is [x, y], or [x, y, back] for one the robot backs to, such as out of a
    dead end too narrow to turn in.
    """
    with open(path) as stream:
        points = yaml.safe_load(stream)['tour']
    return [(float(p[0]), float(p[1]), len(p) > 2 and p[2] == 'back') for p in points]
