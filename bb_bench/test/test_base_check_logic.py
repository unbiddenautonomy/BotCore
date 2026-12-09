"""The base checks' sums and marks."""
import math

from bb_bench import base_check_logic as logic
import numpy as np
import pytest


def test_front_gap_counts_only_what_is_in_the_footprint_s_way():
    points = np.array([[1.0, 0.0], [0.5, 0.3], [-1.0, 0.0], [2.0, -0.2]])
    assert logic.front_gap(points, 0.56, 0.48) == pytest.approx(1.0 - 0.28)
    assert math.isinf(logic.front_gap(np.array([[1.0, 1.0]]), 0.56, 0.48))


def test_lidar_points_move_to_the_base_frame():
    points = np.array([[1.0, 0.0]])
    assert np.allclose(logic.to_base(points, (0.24, 0.0, math.pi / 2)), [[0.24, 1.0]])


def test_turn_clearance_is_from_the_footprint_corners():
    points = np.array([[0.0, 0.5]])
    assert logic.turn_clearance(points, 0.56, 0.48) == pytest.approx(0.5 - math.hypot(0.28, 0.24))


def test_times_from_a_speed_log():
    log = [(0.0, 0.0, 0.0), (0.5, 0.10, 0.0), (1.0, 0.15, 0.0), (2.0, 0.15, 0.0),
           (2.2, 0.05, 0.0), (2.4, 0.0, 0.0)]
    assert logic.time_to_reach(log, 1, 0.135, 0.0) == pytest.approx(1.0)
    assert logic.time_to_rest(log, 2.0) == pytest.approx(0.4)
    assert logic.time_to_rest(log[:4], 2.0) is None
    assert logic.peak(log, 1) == pytest.approx(0.15)


def test_marks():
    assert logic.limit_check('speed', [0.15], 0.15, [1.0])['pass']
    assert not logic.limit_check('speed', [0.2], 0.15, [1.0])['pass']   # past the cap
    assert not logic.limit_check('speed', [0.1], 0.15, [None])['pass']  # never got there
    assert not logic.limit_check('turn', [0.6, 0.4], 0.6, [1.0, None])['pass']
    assert logic.rest_check('silence', 0.3)['pass']
    assert not logic.rest_check('silence', 0.7)['pass']
    assert not logic.rest_check('silence', None)['pass']
    assert logic.rest_check('silence', 0.7, 0.75)['pass']
    assert not logic.rest_check('silence', 0.8, 0.75)['pass']
    assert logic.gap_check(0.07)['pass']
    assert not logic.gap_check(0.0)['pass'] and not logic.gap_check(0.4)['pass']
