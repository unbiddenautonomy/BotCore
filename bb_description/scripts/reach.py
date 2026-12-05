#!/usr/bin/env python3
"""
Floor reach check for the SO-101 on the lift carriage.

The question from the hardware plan, asked before the rails are cut: with the
carriage at the bottom, can the hand reach the floor over the deck edge, and
beside the base? A floor point counts as reached when the tool point is at
FLOOR_TCP_HEIGHT above it, the gripper points down within MAX_TILT of vertical,
and no arm part is inside the chassis or below the floor.

    python3 scripts/reach.py                     # the body in config/robot.yaml
    python3 scripts/reach.py --sweep             # also try other mount positions

The CI test in test/test_reach.py runs the same check on robot.yaml.
"""
import argparse
import copy
from pathlib import Path
import sys
import tempfile

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import kinematics  # noqa: E402

ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
SOLVE_JOINTS = ARM_JOINTS[:4]   # wrist roll does not move the tool point
FLOOR_TCP_HEIGHT = 0.02         # m. The middle of a small object lying on the floor.
MAX_TILT = np.radians(30.0)     # Gripper axis from straight down.
MARGIN = 0.01                   # m. Clearance kept from the chassis.
TOLERANCE = 0.005               # m. Tool point error accepted as reached.
# Links that sit on the carriage and may touch it; they are not checked against the chassis.
MOUNT_LINKS = {'lift_carriage_link', 'arm_base_link'}


def gripper_axis(pose):
    """Unit vector the gripper points along, in base_link (the tcp frame's z axis)."""
    return pose[:3, 2]


class ReachCheck:

    def __init__(self, robot_yaml=kinematics.ROBOT_YAML):
        self.cfg = yaml.safe_load(Path(robot_yaml).read_text())
        self.model = kinematics.Model(kinematics.build(robot_yaml=robot_yaml))
        self.lower = np.array([self.model.limits(j)[0] for j in SOLVE_JOINTS])
        self.upper = np.array([self.model.limits(j)[1] for j in SOLVE_JOINTS])
        geo = self.cfg['geometry']
        self.chassis_min = np.array([
            -geo['footprint_length'] / 2, -geo['footprint_width'] / 2, 0.0]) - MARGIN
        self.chassis_max = np.array([
            geo['footprint_length'] / 2, geo['footprint_width'] / 2,
            geo['deck_height']]) + MARGIN
        self.arm_links = sorted(self.model.subtree('arm_base_link') - MOUNT_LINKS)
        self._grids = {}

    def positions(self, q, lift=0.0):
        out = dict(zip(SOLVE_JOINTS, q))
        out['lift_joint'] = lift
        return out

    def _error(self, q, target, lift):
        pose = self.model.link_poses(self.positions(q, lift))['tcp']
        position = pose[:3, 3] - target
        axis = gripper_axis(pose)
        tilt = np.arccos(np.clip(-axis[2], -1.0, 1.0))
        return np.append(position, 0.05 * max(0.0, tilt - MAX_TILT * 0.8))

    def _grid(self, pan, lift):
        """Tool poses over a 5 degree grid of the three pitch joints, at one pan angle."""
        key = (round(pan, 3), round(lift, 3))
        if key not in self._grids:
            steps = [np.arange(lo, hi + 1e-9, np.radians(5.0))
                     for lo, hi in zip(self.lower[1:], self.upper[1:])]
            grid = np.array(np.meshgrid(*steps, indexing='ij')).reshape(3, -1).T
            values = {'shoulder_pan': np.full(len(grid), pan), 'shoulder_lift': grid[:, 0],
                      'elbow_flex': grid[:, 1], 'wrist_flex': grid[:, 2],
                      'lift_joint': np.full(len(grid), lift)}
            poses = self.model.chain_poses('tcp', values)
            self._grids[key] = (np.column_stack([values['shoulder_pan'], grid]), poses)
        return self._grids[key]

    def solve(self, target, lift=0.0, seeds=8):
        """Return joint values that put the tool point on target, pointing down, or None."""
        target = np.asarray(target, dtype=float)
        pan_axis = self.model.link_poses({'lift_joint': lift})['shoulder_link'][:3, 3]
        pan = np.arctan2(target[1] - pan_axis[1], target[0] - pan_axis[0])
        if not self.lower[0] <= pan <= self.upper[0]:
            return None
        grid, poses = self._grid(pan, lift)
        tilt = np.arccos(np.clip(-poses[:, 2, 2], -1.0, 1.0))
        distance = np.linalg.norm(poses[:, :3, 3] - target, axis=1)
        distance[tilt > MAX_TILT + np.radians(5.0)] = np.inf
        best = None
        for index in np.argsort(distance)[:seeds]:
            if not np.isfinite(distance[index]) or distance[index] > 0.05:
                break
            q = grid[index].copy()
            for _ in range(60):
                error = self._error(q, target, lift)
                if np.linalg.norm(error[:3]) < 1e-4 and error[3] == 0.0:
                    break
                jac = np.empty((4, 4))
                for i in range(4):
                    dq = np.zeros(4)
                    dq[i] = 1e-5
                    jac[:, i] = (self._error(q + dq, target, lift) - error) / 1e-5
                step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(4), error)
                q = np.clip(q - step, self.lower, self.upper)
            if self.reaches(q, target, lift) and (
                    best is None or self.clearance(q, lift) > self.clearance(best, lift)):
                best = q
        return best

    def lowest_tool_height(self, distance, azimuth=0.0, lift=0.0):
        """Lowest tool point height (m) at a horizontal distance from the pan axis, pointing
        down within MAX_TILT and clear of the chassis. None if that distance is out of reach."""
        pan_axis = self.model.link_poses({'lift_joint': lift})['shoulder_link'][:3, 3]
        _, poses = self._grid(azimuth, lift)
        tilt = np.arccos(np.clip(-poses[:, 2, 2], -1.0, 1.0))
        flat = np.linalg.norm(poses[:, :2, 3] - pan_axis[:2], axis=1)
        heights = np.where((tilt <= MAX_TILT) & (np.abs(flat - distance) < 0.01),
                           poses[:, 2, 3], np.inf)
        for height in np.sort(heights)[:200]:
            if not np.isfinite(height):
                return None
            target = pan_axis + np.array([np.cos(azimuth), np.sin(azimuth), 0.0]) * distance
            target[2] = height
            q = self.solve(target, lift, seeds=3)
            if q is not None:
                return float(height)
        return None

    def clearance(self, q, lift=0.0):
        """Smallest distance (m) of any arm part from the chassis box or the floor."""
        poses = self.model.link_poses(self.positions(q, lift))
        points = np.vstack([self.model.collision_points(link, poses[link])
                            for link in self.arm_links])
        inside = np.min(np.minimum(points - self.chassis_min, self.chassis_max - points), axis=1)
        outside_chassis = -inside.max()  # >0 when every point is out of the box
        return min(outside_chassis, points[:, 2].min())

    def reaches(self, q, target, lift=0.0):
        pose = self.model.link_poses(self.positions(q, lift))['tcp']
        tilt = np.arccos(np.clip(-gripper_axis(pose)[2], -1.0, 1.0))
        return (np.linalg.norm(pose[:3, 3] - target) < TOLERANCE and tilt <= MAX_TILT
                and self.clearance(q, lift) > 0.0)

    def floor_targets(self):
        """Floor points just past the deck's front edge and beside it, at tool height."""
        geo = self.cfg['geometry']
        front, side = geo['footprint_length'] / 2, geo['footprint_width'] / 2
        targets = {}
        for gap in (0.03, 0.06, 0.10):
            targets[f'ahead +{gap:.2f} m'] = (front + gap, 0.0, FLOOR_TCP_HEIGHT)
            for name, sign in (('left', 1), ('right', -1)):
                targets[f'{name} +{gap:.2f} m'] = (
                    geo['arm_base_x'], sign * (side + gap), FLOOR_TCP_HEIGHT)
        return targets

    def stowed_inside_footprint(self, stow, lift=0.0):
        """Return the largest overhang (m) of any arm part past the footprint, at a stow pose."""
        geo = self.cfg['geometry']
        poses = self.model.link_poses({**dict(zip(ARM_JOINTS, stow)), 'lift_joint': lift})
        half = np.array([geo['footprint_length'] / 2, geo['footprint_width'] / 2])
        worst = -np.inf
        for link in self.model.subtree('lift_carriage_link'):
            points = self.model.collision_points(link, poses[link])
            if len(points):
                worst = max(worst, (np.abs(points[:, :2]) - half).max())
        return worst


def with_geometry(cfg, **geometry):
    cfg = copy.deepcopy(cfg)
    cfg['geometry'].update(geometry)
    handle = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    yaml.safe_dump(cfg, handle)
    handle.close()
    return handle.name


def report(check, label):
    print(f'\n{label}')
    for name, target in check.floor_targets().items():
        q = check.solve(target)
        if q is None:
            print(f'  {name:14s} NO')
        else:
            print(f'  {name:14s} yes, clearance {check.clearance(q) * 1000:.0f} mm, '
                  f'joints {np.round(q, 2).tolist()}')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--robot-yaml', default=str(kinematics.ROBOT_YAML))
    parser.add_argument('--sweep', action='store_true')
    args = parser.parse_args()
    check = ReachCheck(args.robot_yaml)
    geo = check.cfg['geometry']
    report(check, f'robot.yaml: arm base at x={geo["arm_base_x"]} m, '
                  f'{geo["arm_base_min_height"]} m above the floor at the bottom of travel')
    if args.sweep:
        for x in (0.20, 0.215, 0.25, 0.28):
            for height in (0.23, 0.25, 0.28, 0.32):
                path = with_geometry(check.cfg, arm_base_x=x, arm_base_min_height=height)
                report(ReachCheck(path), f'arm base x={x}, height={height}')


if __name__ == '__main__':
    main()
