"""
The arm's reach and stow pose, on the body in robot.yaml.

The floor reach check answers the hardware plan's question before the rails are
cut: with the carriage at the bottom, the hand reaches the floor ahead of the
deck edge. scripts/reach.py prints the full table.
"""
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import reach  # noqa: E402

ROBOT = yaml.safe_load(reach.kinematics.ROBOT_YAML.read_text())


@pytest.fixture(scope='module')
def check():
    return reach.ReachCheck()


@pytest.mark.parametrize('gap', [0.04, 0.08, 0.12])
def test_hand_reaches_the_floor_ahead_of_the_deck_edge(check, gap):
    front = ROBOT['geometry']['footprint_length'] / 2
    target = (front + gap, 0.0, reach.FLOOR_TCP_HEIGHT)
    q = check.solve(target, lift=0.0)
    assert q is not None, f'no clear, downward reach to the floor {gap} m past the deck edge'
    assert check.clearance(q) > 0.0


@pytest.mark.parametrize('lift', [0.0, 'top'])
def test_stow_keeps_every_arm_part_inside_the_footprint(check, lift):
    lift = ROBOT['geometry']['lift_travel'] if lift == 'top' else lift
    stow = ROBOT['arm_poses']['stow']
    assert check.stowed_inside_footprint(stow, lift) <= 0.0
    lower = [check.model.limits(j)[0] for j in reach.ARM_JOINTS]
    upper = [check.model.limits(j)[1] for j in reach.ARM_JOINTS]
    assert np.all(np.array(stow) >= lower) and np.all(np.array(stow) <= upper)
    poses = check.model.link_poses({**dict(zip(reach.ARM_JOINTS, stow)), 'lift_joint': lift})
    geo = ROBOT['geometry']
    for frame in ('tcp', 'wrist_camera_link', 'wrist_camera_mount_link'):
        x, y, _ = poses[frame][:3, 3]
        assert abs(x) < geo['footprint_length'] / 2 and abs(y) < geo['footprint_width'] / 2


def test_stow_is_clear_of_the_deck_and_the_mast(check):
    geo = ROBOT['geometry']
    stow = ROBOT['arm_poses']['stow']
    poses = check.model.link_poses({**dict(zip(reach.ARM_JOINTS, stow)), 'lift_joint': 0.0})
    points = np.vstack([check.model.collision_points(link, poses[link])
                        for link in check.arm_links])
    assert points[:, 2].min() > geo['deck_height']
    mast = check.model.link_poses({})['mast_link'][:3, 3]
    near_mast = (np.abs(points[:, 0] - mast[0]) < 0.02 + reach.MARGIN) & \
        (np.abs(points[:, 1] - mast[1]) < 0.02 + reach.MARGIN)
    assert not near_mast.any()


def test_lift_limits_come_from_robot_yaml(check):
    joint = check.model.joints['lift_joint']
    assert check.model.limits('lift_joint') == (0.0, ROBOT['geometry']['lift_travel'])
    limit = joint.find('limit')
    assert float(limit.get('effort')) == ROBOT['limits']['lift_max_force']
    assert float(limit.get('velocity')) == ROBOT['limits']['lift_max_speed']
