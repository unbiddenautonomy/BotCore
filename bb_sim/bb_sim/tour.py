"""Follow a home's tour: the waypoints, and the steering that room_tour and its test share."""
import math

from bb_sim.home import read_home

SPEED = 0.15          # m/s, the base's cap without a head camera
BACK_SPEED = 0.08     # m/s when backing to a waypoint
TURN = 0.5            # rad/s at most
AIM = 0.12            # rad: turn on the spot until the heading is this close
REACHED = 0.08        # m
LOOKAHEAD = 0.3       # m: steer at the point this far along the leg past the robot
STUCK_AFTER = 30.0    # s with no progress towards a waypoint before it is skipped


def wrap(angle):
    return math.remainder(angle, 2.0 * math.pi)


def carrot(pose, start, target):
    """Return the point LOOKAHEAD along the leg from start to target, past the robot."""
    length = math.dist(start, target)
    if length < 1e-6:
        return tuple(target)
    ux, uy = (target[0] - start[0]) / length, (target[1] - start[1]) / length
    along = (pose[0] - start[0]) * ux + (pose[1] - start[1]) * uy + LOOKAHEAD
    if along >= length:
        return tuple(target)
    along = max(along, 0.0)
    return (start[0] + ux * along, start[1] + uy * along)


def command(pose, target, reverse=False, start=None):
    """
    Return (linear, angular) towards a target: turn on the spot, then drive and steer.

    With start, the robot follows the straight leg from start to the target, so it does not
    carry the few centimetres by which it missed the last waypoint through a narrow door.
    With reverse, the robot backs to the target: its rear turns to face it.
    """
    aim = target if start is None else carrot(pose, start, target)
    dx, dy = aim[0] - pose[0], aim[1] - pose[1]
    distance = math.dist(pose[:2], target)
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
    points = read_home(path)['tour']
    return [(float(p[0]), float(p[1]), len(p) > 2 and p[2] == 'back') for p in points]
