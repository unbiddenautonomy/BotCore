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


def _arm_path(routine):
    """The arm poses a routine passes through, from stow and back to stow."""
    stow = ROBOT['arm_poses']['stow']
    return [stow] + [step['arm'] for step in routine if 'arm' in step] + [stow]


@pytest.mark.parametrize('name', sorted(ROBOT['routines']))
def test_routine_steps_are_well_formed(check, name):
    routine = ROBOT['routines'][name]
    assert routine, f'routine {name} is empty'
    lower = np.array([check.model.limits(j)[0] for j in reach.ARM_JOINTS])
    upper = np.array([check.model.limits(j)[1] for j in reach.ARM_JOINTS])
    for step in routine:
        assert len(step) == 1 and set(step) <= {'arm', 'turn', 'hold'}, step
        if 'arm' in step:
            q = np.array(step['arm'], dtype=float)
            assert q.shape == (5,) and np.all(q >= lower) and np.all(q <= upper), step
        elif 'turn' in step:
            assert abs(float(step['turn'])) <= 3.2, step
        else:
            assert 0.0 < float(step['hold']) <= 10.0, step


@pytest.mark.parametrize('lift', [0.0, 'top'])
@pytest.mark.parametrize('name', sorted(ROBOT['routines']))
def test_routine_keeps_the_arm_inside_the_footprint_all_the_way(check, name, lift):
    """Joint-space moves between the poses, as the trajectory controller makes them."""
    geo = ROBOT['geometry']
    lift = geo['lift_travel'] if lift == 'top' else lift
    mast = check.model.link_poses({})['mast_link'][:3, 3]
    path = _arm_path(ROBOT['routines'][name])
    for start, end in zip(path, path[1:]):
        start, end = np.array(start, dtype=float), np.array(end, dtype=float)
        for s in np.linspace(0.0, 1.0, 21):
            q = start + s * (end - start)
            assert check.stowed_inside_footprint(q, lift) <= 0.0, (name, list(q))
            poses = check.model.link_poses({**dict(zip(reach.ARM_JOINTS, q)), 'lift_joint': lift})
            points = np.vstack([check.model.collision_points(link, poses[link])
                                for link in check.arm_links])
            assert points[:, 2].min() > geo['deck_height'] + lift, (name, list(q))
            near_mast = (np.abs(points[:, 0] - mast[0]) < 0.02 + reach.MARGIN) & \
                (np.abs(points[:, 1] - mast[1]) < 0.02 + reach.MARGIN)
            assert not near_mast.any(), (name, list(q))
