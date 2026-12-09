"""
Wheel odometry against the lidar: how far and how much the base really moved. No ROS.

The base drives a fixed sequence, stopping between moves. For each move the wheels say
how it moved (odometry) and scan matching says how the lidar moved. From all the moves:

- distance_ratio: true distance over odometry's, on the straight moves;
- turn_ratio: true turn over odometry's, on the turns on the spot;
- wheel_radius and wheel_track that would have made the odometry right: the radius
  scales distance, and the track scales turns inversely (turn = radius * wheel angle
  difference / track);
- lidar_yaw: how far the lidar's forward axis is turned from the base's, from the
  direction the straight moves take in the lidar's frame;
- lidar_offset: the lidar's distance from the point the base turns about, from the arc
  the lidar travels on each turn. It should match hypot(lidar_x, lidar_y) of robot.yaml;
- mirrored_turns: turns the lidar saw going the other way from the wheels. Any at all
  mean the scan is mirrored (robot.yaml's lidar_driver.inverted is wrong), or both
  wheels run backwards (base_drive's left_reversed and right_reversed).

A pose or move is (x, y, yaw).
"""
from dataclasses import dataclass, field
import math
import statistics

# One trial: forward, a half turn in two quarters, forward again (back to the start), and
# a half turn back the other way. Each entry is (kind, amount in m or rad).
SEQUENCE = (('straight', 1.0), ('turn', math.pi / 2), ('turn', math.pi / 2),
            ('straight', 1.0), ('turn', -math.pi / 2), ('turn', -math.pi / 2))


@dataclass
class Move:
    kind: str               # 'straight' or 'turn'
    odom: tuple             # base motion from the wheels, in the base frame at the start
    lidar: tuple            # lidar motion from scan matching, in the lidar frame at the start
    trial: int = 0
    match: dict = field(default_factory=dict)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.remainder(a[2] + b[2], 2.0 * math.pi))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def relative(a, b):
    """Return b in a's frame: the move from pose a to pose b."""
    return compose(inverse(a), b)


def base_to_lidar(move, mount):
    """Return a base move as the lidar sees it, for a lidar at mount (x, y, yaw) on the base."""
    return compose(compose(inverse(mount), move), mount)


def lidar_to_base(move, mount):
    return compose(compose(mount, move), inverse(mount))


def lidar_yaw(moves):
    """Return the lidar's yaw on the base from the straight moves, or 0.0 with none."""
    sines, cosines = 0.0, 0.0
    for move in moves:
        if move.kind != 'straight':
            continue
        forward = 1.0 if move.odom[0] >= 0.0 else -1.0
        heading = math.atan2(forward * move.lidar[1], forward * move.lidar[0])
        length = math.hypot(move.lidar[0], move.lidar[1])
        sines -= length * math.sin(heading)
        cosines += length * math.cos(heading)
    return math.atan2(sines, cosines) if sines or cosines else 0.0


def ratios(moves, mount):
    """Return (distance_ratio, turn_ratio) over the moves, None where a kind is missing."""
    straight = [(lidar_to_base(m.lidar, mount), m.odom) for m in moves if m.kind == 'straight']
    turns = [(m.lidar, m.odom) for m in moves if m.kind == 'turn']
    distance = (sum(math.hypot(t[0], t[1]) for t, _ in straight)
                / sum(math.hypot(o[0], o[1]) for _, o in straight)) if straight else None
    turn = (sum(abs(t[2]) for t, _ in turns)
            / sum(abs(o[2]) for _, o in turns)) if turns else None
    return distance, turn


def lidar_offset(moves):
    """Return the lidar's mean distance from the turning point, from the turns' arcs."""
    offsets = [math.hypot(m.lidar[0], m.lidar[1]) / (2.0 * abs(math.sin(m.lidar[2] / 2.0)))
               for m in moves if m.kind == 'turn' and abs(m.lidar[2]) > 0.3]
    return statistics.fmean(offsets) if offsets else None


def solve(moves, wheel_radius, wheel_track, lidar_x, lidar_y=0.0):
    """Return the calibration from the moves, with each trial's ratios for their spread."""
    yaw = lidar_yaw(moves)
    mount = (lidar_x, lidar_y, yaw)
    distance_ratio, turn_ratio = ratios(moves, mount)
    trials = sorted({m.trial for m in moves})
    per_trial = [ratios([m for m in moves if m.trial == t], mount) for t in trials]
    # A scan that turns the other way from the wheels is mirrored: lidar_driver.inverted.
    mirrored = sum(1 for m in moves if m.kind == 'turn' and m.lidar[2] * m.odom[2] < 0.0)
    result = {
        'moves': len(moves),
        'mirrored_turns': mirrored,
        'trials': len(trials),
        'distance_ratio': distance_ratio,
        'turn_ratio': turn_ratio,
        'distance_ratio_by_trial': [d for d, _ in per_trial],
        'turn_ratio_by_trial': [t for _, t in per_trial],
        'lidar_yaw_rad': yaw,
        'lidar_offset_m': lidar_offset(moves),
        'wheel_radius': {'was': wheel_radius},
        'wheel_track': {'was': wheel_track},
    }
    for key in ('distance_ratio', 'turn_ratio'):
        values = [v for v in result[f'{key}_by_trial'] if v is not None]
        # Standard error of the mean over trials, as a guide to how many trials are enough.
        result[f'{key}_spread'] = (statistics.stdev(values) / math.sqrt(len(values))
                                   if len(values) > 1 else None)
    if distance_ratio is not None:
        result['wheel_radius']['now'] = wheel_radius * distance_ratio
    if distance_ratio is not None and turn_ratio is not None:
        result['wheel_track']['now'] = wheel_track * distance_ratio / turn_ratio
    return result
