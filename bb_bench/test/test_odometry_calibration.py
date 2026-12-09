"""The calibration finds wheel and lidar errors from simulated moves, end to end."""
import math

from bb_bench import odometry_calibration as calibration
from bb_bench import scan_match
from bb_bench.odometry_calibration import compose, Move, relative
import pytest
from scans import Lidar

RADIUS, TRACK, LIDAR_X = 0.05, 0.40, 0.24


def run(lidar, scale_error, turn_error, trials=2):
    """Drive the calibration sequence: the wheels over-read distance and turns."""
    pose = lidar.home.start_pose
    moves = []
    for trial in range(trials):
        for kind, amount in calibration.SEQUENCE:
            odom = (amount, 0.0, 0.0) if kind == 'straight' else (0.0, 0.0, amount)
            true = ((amount / (1.0 + scale_error), 0.0, 0.0) if kind == 'straight'
                    else (0.0, 0.0, amount / (1.0 + turn_error)))
            end = compose(pose, true)
            guess = calibration.base_to_lidar(odom, (LIDAR_X, 0.0, 0.0))
            found, info = scan_match.match(lidar.points(pose), lidar.points(end), guess)
            moves.append(Move(kind, odom, found, trial, info))
            pose = end
    return moves


def test_lidar_and_base_moves_convert_both_ways():
    mount, move = (0.24, 0.03, 0.2), (0.4, -0.1, 0.7)
    there = calibration.base_to_lidar(move, mount)
    assert calibration.lidar_to_base(there, mount) == pytest.approx(move, abs=1e-12)
    assert relative((1.0, 2.0, 0.5), compose((1.0, 2.0, 0.5), move)) == \
        pytest.approx(move, abs=1e-12)


def test_wheels_that_over_read_by_2_and_4_percent():
    lidar = Lidar('bench_floor.yaml')
    result = calibration.solve(run(lidar, 0.02, 0.04), RADIUS, TRACK, LIDAR_X)
    assert result['distance_ratio'] == pytest.approx(1 / 1.02, abs=0.002)
    assert result['turn_ratio'] == pytest.approx(1 / 1.04, abs=0.002)
    assert result['wheel_radius']['now'] == pytest.approx(RADIUS / 1.02, rel=0.002)
    assert result['wheel_track']['now'] == pytest.approx(TRACK * 1.04 / 1.02, rel=0.004)
    assert abs(result['lidar_yaw_rad']) < math.radians(0.3)
    assert result['lidar_offset_m'] == pytest.approx(LIDAR_X, abs=0.01)
    assert result['mirrored_turns'] == 0


def test_a_mirrored_scan_turns_the_wrong_way():
    moves = [Move('turn', (0.0, 0.0, 1.57), (0.3, 0.3, -1.57)),
             Move('straight', (1.0, 0.0, 0.0), (1.0, 0.0, 0.0))]
    assert calibration.solve(moves, RADIUS, TRACK, LIDAR_X)['mirrored_turns'] == 1


def test_a_lidar_turned_on_its_mount_shows_up():
    lidar = Lidar('bench_floor.yaml', mount=(LIDAR_X, 0.0, math.radians(3.0)))
    result = calibration.solve(run(lidar, 0.0, 0.0, trials=1), RADIUS, TRACK, LIDAR_X)
    assert math.degrees(result['lidar_yaw_rad']) == pytest.approx(3.0, abs=0.3)
    assert result['distance_ratio'] == pytest.approx(1.0, abs=0.002)
    assert result['turn_ratio'] == pytest.approx(1.0, abs=0.002)
