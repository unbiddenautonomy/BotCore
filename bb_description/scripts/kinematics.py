"""
Forward kinematics of the robot description, for tests and offline checks only.

It reads the URDF that xacro writes, walks the joint tree, and returns each link's
pose, and each link's collision geometry as points in base_link. Collision meshes
are the simplified convex hulls in meshes/so101/collision, so the points bound the
real parts.
"""
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
import xacro

PKG = Path(__file__).resolve().parents[1]
XACRO = PKG / 'urdf' / 'bhidu.urdf.xacro'
ROBOT_YAML = PKG / 'config' / 'robot.yaml'


def build(arm='so101', lift='carriage', mock='true', robot_yaml=ROBOT_YAML):
    """Return the robot description as an ElementTree root."""
    doc = xacro.process_file(
        str(XACRO),
        mappings={'robot_yaml': str(robot_yaml), 'arm': arm, 'lift': lift, 'mock': mock})
    return ET.fromstring(doc.toxml())


def _floats(text, default='0 0 0'):
    return [float(v) for v in (text or default).split()]


def rpy_matrix(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def transform(xyz=(0, 0, 0), rotation=None):
    out = np.eye(4)
    out[:3, :3] = np.eye(3) if rotation is None else rotation
    out[:3, 3] = xyz
    return out


def origin_matrix(element):
    origin = element.find('origin')
    if origin is None:
        return np.eye(4)
    return transform(_floats(origin.get('xyz')), rpy_matrix(*_floats(origin.get('rpy'))))


def axis_angle(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


class Model:
    """Joint tree, limits and collision points of one built description."""

    def __init__(self, robot):
        self.robot = robot
        self.joints = {j.get('name'): j for j in robot.findall('joint')}
        self.links = {link.get('name'): link for link in robot.findall('link')}
        self._mesh_cache = {}

    def limits(self, name):
        limit = self.joints[name].find('limit')
        return float(limit.get('lower')), float(limit.get('upper'))

    def link_poses(self, positions=None):
        """Return {link: 4x4 pose in base_link} for joint positions {name: value}."""
        positions = positions or {}
        poses = {'base_link': np.eye(4)}
        pending = list(self.joints.values())
        while pending:
            progressed = False
            for joint in list(pending):
                parent = joint.find('parent').get('link')
                if parent not in poses:
                    continue
                pose = poses[parent] @ origin_matrix(joint)
                kind = joint.get('type')
                value = positions.get(joint.get('name'), 0.0)
                if kind in ('revolute', 'continuous'):
                    pose = pose @ transform(rotation=axis_angle(
                        _floats(joint.find('axis').get('xyz')), value))
                elif kind == 'prismatic':
                    pose = pose @ transform(
                        np.asarray(_floats(joint.find('axis').get('xyz'))) * value)
                poses[joint.find('child').get('link')] = pose
                pending.remove(joint)
                progressed = True
            if not progressed:
                raise ValueError('joint tree is not connected')
        return poses

    def chain_poses(self, tip, values):
        """Return poses (N x 4 x 4) of tip for N sets of joint values {name: array}."""
        chain, link = [], tip
        while link != 'base_link':
            joint = next(j for j in self.joints.values() if j.find('child').get('link') == link)
            chain.append(joint)
            link = joint.find('parent').get('link')
        count = len(next(iter(values.values())))
        poses = np.tile(np.eye(4), (count, 1, 1))
        for joint in reversed(chain):
            poses = poses @ origin_matrix(joint)
            name, kind = joint.get('name'), joint.get('type')
            if name not in values or kind == 'fixed':
                continue
            axis = np.asarray(_floats(joint.find('axis').get('xyz')))
            if kind == 'prismatic':
                step = np.tile(np.eye(4), (count, 1, 1))
                step[:, :3, 3] = np.outer(values[name], axis)
            else:
                k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]],
                              [-axis[1], axis[0], 0]])
                angle = np.asarray(values[name])[:, None, None]
                step = np.tile(np.eye(4), (count, 1, 1))
                step[:, :3, :3] = np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)
            poses = poses @ step
        return poses

    def _mesh_points(self, filename):
        if filename not in self._mesh_cache:
            path = PKG / filename.replace('package://bb_description/', '')
            data = path.read_bytes()
            count = struct.unpack('<I', data[80:84])[0]
            raw = np.frombuffer(data[84:84 + 50 * count], dtype=np.uint8).reshape(count, 50)
            vertices = raw[:, 12:48].copy().view('<f4').reshape(-1, 3).astype(float)
            self._mesh_cache[filename] = np.unique(vertices, axis=0)
        return self._mesh_cache[filename]

    def collision_points(self, link_name, pose):
        """Return Nx3 points in base_link that bound the link's collision geometry."""
        clouds = []
        for collision in self.links[link_name].findall('collision'):
            local = origin_matrix(collision)
            geometry = collision.find('geometry')
            mesh, box = geometry.find('mesh'), geometry.find('box')
            cylinder = geometry.find('cylinder')
            if mesh is not None:
                points = self._mesh_points(mesh.get('filename'))
            elif box is not None:
                half = np.asarray(_floats(box.get('size'))) / 2
                points = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1)
                                   for sz in (-1, 1)]) * half
            elif cylinder is not None:
                r, h = float(cylinder.get('radius')), float(cylinder.get('length'))
                angles = np.linspace(0, 2 * np.pi, 16, endpoint=False)
                ring = np.stack([r * np.cos(angles), r * np.sin(angles)], axis=1)
                points = np.vstack([np.hstack([ring, np.full((16, 1), z)])
                                    for z in (-h / 2, h / 2)])
            else:
                continue
            world = pose @ local
            clouds.append(points @ world[:3, :3].T + world[:3, 3])
        return np.vstack(clouds) if clouds else np.zeros((0, 3))

    def subtree(self, root):
        """Return the links at and below root."""
        out, frontier = {root}, [root]
        while frontier:
            parent = frontier.pop()
            for joint in self.joints.values():
                if joint.find('parent').get('link') == parent:
                    child = joint.find('child').get('link')
                    out.add(child)
                    frontier.append(child)
        return out
