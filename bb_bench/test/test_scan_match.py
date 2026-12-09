"""Scan matching recovers how the lidar moved, to a few millimetres, in simulated rooms."""
import math

from bb_bench import scan_match
from bb_bench.odometry_calibration import compose, relative
import numpy as np
import pytest
from scans import Lidar

MOVES = [(1.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2), (0.0, 0.0, -math.pi / 2),
         (0.3, -0.05, 0.4)]


@pytest.mark.parametrize('home,start', [
    ('bench_floor.yaml', (1.2, 2.0, 0.0)),
    ('bedroom_suite.yaml', (3.0, 5.6, math.pi / 2)),
])
@pytest.mark.parametrize('move', MOVES)
def test_match_recovers_the_lidar_motion(home, start, move):
    lidar = Lidar(home)
    end = compose(start, move)
    truth = relative(compose(start, lidar.mount), compose(end, lidar.mount))
    # Wheels that are 4 % out, and a few centimetres off sideways.
    guess = (truth[0] * 1.04 + 0.02, truth[1] - 0.02, truth[2] * 1.04)
    found, info = scan_match.match(lidar.points(start), lidar.points(end), guess)
    assert math.dist(found[:2], truth[:2]) < 0.003
    assert abs(math.remainder(found[2] - truth[2], 2.0 * math.pi)) < math.radians(0.15)
    assert info['rms_m'] < 0.01 and info['pairs'] > 80


def test_points_leave_out_missing_and_out_of_range_beams():
    points = scan_match.to_points([1.0, math.inf, 0.01, 2.0, math.nan], 0.0, math.pi / 2,
                                  0.05, 10.0)
    assert np.allclose(points, [[1.0, 0.0], [0.0, -2.0]])


def test_median_of_scans_ignores_a_dropped_beam():
    assert scan_match.median_ranges([[1.0, math.inf], [1.2, 2.0], [1.1, 2.2]]) == \
        pytest.approx([1.1, 2.1])


def test_too_few_points_is_an_error_not_a_guess():
    few = np.array([[1.0, y] for y in np.linspace(-0.1, 0.1, 10)])
    with pytest.raises(ValueError):
        scan_match.match(few, few)
