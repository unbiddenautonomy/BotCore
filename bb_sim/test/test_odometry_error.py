"""The simulator's wheel odometry error: the true motion differs from what odometry says."""
import math

from bb_sim.home_sim import true_motion
import pytest


def drive(steps, scale=0.0, turn=0.0):
    truth, odom = (1.0, 2.0, math.pi / 2.0), (0.0, 0.0, 0.0)
    for step in steps:
        after = (odom[0] + step[0] * math.cos(odom[2]), odom[1] + step[0] * math.sin(odom[2]),
                 odom[2] + step[1])
        truth = true_motion(truth, odom, after, scale, turn, (0.0, 0.0, 0.0))
        odom = after
    return truth


def test_no_error_follows_odometry_in_the_map():
    truth = drive([(0.01, 0.0)] * 100)
    assert truth == pytest.approx((1.0, 3.0, math.pi / 2.0))


def test_wheels_that_over_read_distance_fall_short():
    truth = drive([(0.01, 0.0)] * 100, scale=0.02)
    assert truth[1] - 2.0 == pytest.approx(1.0 / 1.02)


def test_wheels_that_over_read_turns_turn_less():
    truth = drive([(0.0, 0.01)] * 157, turn=0.05)
    assert truth[2] - math.pi / 2.0 == pytest.approx(1.57 / 1.05)
