"""
Plan picks and openings in a simulated home, with the real arm model.

For each object: where the base stands, how high the carriage goes, the grasp from the
narrowest-side rule, and the arm joints that reach it, its pre-grasp and the lift-off,
with every arm part clear of the chassis, the floor and the furniture. For each door and
drawer: where to stand to take the handle, how far the arm alone opens it before the leaf
would meet the base or the hand runs out of reach, and for a hinged door a second stand
from which the hand pushes the leaf the rest of the way.

This is a geometric plan for CI and for choosing poses. It knows no forces: with the first
build's coarse effort, OperateFixture still returns UNSUPPORTED (docs/contracts.md).

    python3 -m bb_sim.manipulation                 # print every plan for the bedroom suite
    python3 -m bb_sim.manipulation --markdown      # the tables in docs/picking_and_opening.md
    python3 -m bb_sim.manipulation --yaml out.yaml # every plan, as YAML

It reads the arm from bb_description and the grasp rule from bb_perception, from the
source tree next to this package (the CI test runs from there).
"""
import argparse
import math
from pathlib import Path
import sys

from bb_sim.home import footprint, Home, polygon_gap
import numpy as np
import yaml

SRC = Path(__file__).resolve().parents[2]
for _path in (SRC / 'bb_description' / 'scripts', SRC / 'bb_perception'):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
from bb_perception import grasp_rule  # noqa: E402, I100
import reach  # noqa: E402, I100

HOMES = Path(__file__).resolve().parents[1] / 'homes'
ROBOT_YAML = SRC / 'bb_description' / 'config' / 'robot.yaml'

GAP = 0.05            # m the footprint keeps from furniture and walls while parked.
ITEM_GAP = 0.03       # m the footprint keeps from objects on the floor.
LEAF_GAP = 0.03       # m a moving door leaf keeps from the footprint.
GRASP_TILT = math.radians(20.0)   # Gripper axis error accepted at a grasp.
HANDLE_TILT = math.radians(35.0)  # ...and on a handle or a pushed leaf.
PRE_GRASP = 0.08      # m the hand backs off along its axis before closing.
LIFT_OFF = 0.05       # m the hand rises after closing, carriage still.
GRID_TOL = 0.03       # m. A grid pose this close seeds the solver.
SOLVE_TOL = 0.005     # m tool point error accepted.
FURNITURE_MARGIN = 0.01  # m arm parts keep from furniture and walls.
SUPPORT_SINK = 0.005  # m the jaws may press into the surface they pick from.
# The gripper's size and payload come from robot.yaml, so a new gripper is a config edit.
_GRIPPER = yaml.safe_load(ROBOT_YAML.read_text()).get('gripper', {})
JAW_MAX = float(_GRIPPER.get('max_opening', grasp_rule.JAW_MAX))
FINGER_LENGTH = float(_GRIPPER.get('finger_length', 0.06))
FINGER_THICK = float(_GRIPPER.get('finger_thickness', 0.012))
FINGER_WIDTH = float(_GRIPPER.get('finger_width', 0.025))
PALM = tuple(float(v) for v in _GRIPPER.get('palm', (0.05, 0.06)))
NEIGHBOUR_GAP = 0.005  # m the open fingers and palm keep from other objects.
PAYLOAD = float(_GRIPPER.get('payload', 0.25))  # kg the arm lifts at reach.


# ---------------------------------------------------------------------------------------
# The arm


class Arm:
    """Inverse kinematics of the arm on the carriage, for any tool position and direction."""

    def __init__(self, robot_yaml=ROBOT_YAML):
        self.check = reach.ReachCheck(robot_yaml)
        self.model = self.check.model
        self.geo = self.check.cfg['geometry']
        self.travel = float(self.geo['lift_travel'])
        rest = self.model.link_poses({})
        self.pan_origin = rest['shoulder_link'][:3, 3].copy()
        self.lower, self.upper = self.check.lower, self.check.upper
        q, poses = self.check._grid(0.0, 0.0)
        self.grid_q = q
        self.grid_pos = poses[:, :3, 3]
        self.grid_axis = poses[:, :3, 2]
        self._sample_links()
        self.grid_low_in, self.grid_low = self._grid_heights()
        self._reach_table()

    TABLE_CELL = 0.025          # m
    TABLE_PITCH = math.radians(5.0)

    def _reach_table(self):
        """
        Tabulate the lowest clear carriage height per cell of the arm's plane.

        Cells are (forward, up, gripper pitch) at lift 0. Cells with no pose hold inf.
        Each pose also fills its neighbouring pitch cells, as the grid is that coarse.
        """
        need = np.maximum(self.geo['deck_height'] + reach.MARGIN - self.grid_low_in,
                          -self.grid_low)
        need = np.maximum(need, 0.0) + 1e-6
        pitch = np.arctan2(self.grid_axis[:, 2], self.grid_axis[:, 0])
        cell = np.column_stack([self.grid_pos[:, 0] / self.TABLE_CELL,
                                self.grid_pos[:, 2] / self.TABLE_CELL,
                                pitch / self.TABLE_PITCH])
        index = np.floor(cell).astype(int)
        self._table_lo = index.min(axis=0) - 1
        shape = index.max(axis=0) - self._table_lo + 2
        table = np.full(shape, np.inf)
        base = index - self._table_lo
        for dk in (-1, 0, 1):
            at = base + np.array([0, 0, dk])
            np.minimum.at(table, (at[:, 0], at[:, 1], at[:, 2]), need)
        self._table = table
        self._table_pitches = (np.arange(shape[2]) + self._table_lo[2] + 0.5) * self.TABLE_PITCH

    def quick(self, targets, axes, tilt, lift):
        """
        Check reach from the table: (N,) bool for tool points and directions.

        Points and directions are in base_link, at one carriage height. Coarse (about
        3 cm, 5 deg): use solve() to confirm.
        """
        return self.quick_lifts(targets, axes, tilt, [lift])[0]

    def quick_lifts(self, targets, axes, tilt, lifts):
        """quick() at several carriage heights at once: (len(lifts), N) bool."""
        targets = np.atleast_2d(np.asarray(targets, dtype=float))
        axes = np.atleast_2d(np.asarray(axes, dtype=float))
        lifts = np.asarray(lifts, dtype=float)
        d = targets - self.pan_origin
        bearing = np.arctan2(d[:, 1], d[:, 0])
        ok = (-bearing >= self.lower[0]) & (-bearing <= self.upper[0])
        # The axis in the arm's plane: its forward and up parts.
        forward = np.cos(bearing) * axes[:, 0] + np.sin(bearing) * axes[:, 1]
        cosines = (forward[:, None] * np.cos(self._table_pitches)[None]
                   + axes[:, 2:3] * np.sin(self._table_pitches)[None])
        pitch_ok = cosines >= math.cos(tilt * 0.8)                       # (N, P)
        i = np.floor((self.pan_origin[0] + np.hypot(d[:, 0], d[:, 1])) / self.TABLE_CELL
                     ).astype(int) - self._table_lo[0]
        j = np.floor((targets[None, :, 2] - lifts[:, None]) / self.TABLE_CELL
                     ).astype(int) - self._table_lo[1]                   # (L, N)
        ok = ok & (i >= 0) & (i < self._table.shape[0])
        inside = ok[None] & (j >= 0) & (j < self._table.shape[1])
        inside &= ((lifts >= 0.0) & (lifts <= self.travel))[:, None]
        i = np.clip(i, 0, self._table.shape[0] - 1)
        j = np.clip(j, 0, self._table.shape[1] - 1)
        need = self._table[i[None, :], j]                                 # (L, N, P)
        return inside & np.any(pitch_ok[None] & (need <= lifts[:, None, None]), axis=2)

    # The arm is planar: shoulder pan turns the plane that the other joints move in. Pan
    # +a turns the tool point to bearing -a about the pan axis (checked on the model).
    def _to_plane(self, point, bearing):
        c, s = math.cos(-bearing), math.sin(-bearing)
        d = np.asarray(point, dtype=float) - self.pan_origin
        return self.pan_origin + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]])

    @staticmethod
    def _turn(vector, angle):
        c, s = math.cos(angle), math.sin(angle)
        return np.array([c * vector[0] - s * vector[1], s * vector[0] + c * vector[1],
                         vector[2]])

    def _sample_links(self):
        """Keep a few dozen points per arm link that bound its collision hull."""
        rng = np.random.default_rng(7)
        self.link_points = {}
        for link in self.check.arm_links:
            points = self.model.collision_points(link, np.eye(4))
            if not len(points):
                continue
            keep = set(rng.choice(len(points), min(40, len(points)), replace=False))
            for axis in range(3):
                keep.update((int(points[:, axis].argmin()), int(points[:, axis].argmax())))
            self.link_points[link] = points[sorted(keep)]

    def _grid_heights(self):
        """Per grid pose at lift 0: lowest arm point over the chassis, and lowest overall."""
        geo = self.geo
        half = np.array([geo['footprint_length'], geo['footprint_width']]) / 2 + reach.MARGIN
        low_in = np.full(len(self.grid_q), np.inf)
        low = np.full(len(self.grid_q), np.inf)
        values = {'shoulder_pan': self.grid_q[:, 0], 'shoulder_lift': self.grid_q[:, 1],
                  'elbow_flex': self.grid_q[:, 2], 'wrist_flex': self.grid_q[:, 3],
                  'lift_joint': np.zeros(len(self.grid_q))}
        for link, local in self.link_points.items():
            poses = self.model.chain_poses(link, values)
            points = np.einsum('nij,kj->nki', poses[:, :3, :3], local) + poses[:, None, :3, 3]
            over = np.all(np.abs(points[:, :, :2]) <= half, axis=2)
            low = np.minimum(low, points[:, :, 2].min(axis=1))
            low_in = np.minimum(low_in, np.where(over, points[:, :, 2], np.inf).min(axis=1))
        return low_in, low

    def tcp(self, q, lift):
        """Tool pose (4x4) in base_link for q = 4 arm joints, at a carriage height."""
        values = {'shoulder_pan': [q[0]], 'shoulder_lift': [q[1]], 'elbow_flex': [q[2]],
                  'wrist_flex': [q[3]], 'lift_joint': [lift]}
        return self.model.chain_poses('tcp', values)[0]

    def _error(self, q, lift, target, axis, tilt):
        pose = self.tcp(q, lift)
        angle = math.acos(max(-1.0, min(1.0, float(pose[:3, 2] @ axis))))
        return np.append(pose[:3, 3] - target, 0.05 * max(0.0, angle - tilt * 0.8))

    def candidates(self, target, axis, tilt, lifts=None):
        """
        Return grid poses near the target with the axis in tolerance.

        Each is (index, lift), lowest lift first. lifts limits the carriage to the given
        heights (one value for a fixed lift).
        """
        bearing = math.atan2(target[1] - self.pan_origin[1], target[0] - self.pan_origin[0])
        if not self.lower[0] <= -bearing <= self.upper[0]:
            return bearing, []
        local = self._to_plane(target, bearing)
        local_axis = self._turn(axis, -bearing)
        dx = self.grid_pos[:, 0] - local[0]
        dy = self.grid_pos[:, 1] - local[1]
        lift = local[2] - self.grid_pos[:, 2]
        ok = (np.abs(dx) < GRID_TOL) & (np.abs(dy) < GRID_TOL)
        ok &= self.grid_axis @ local_axis >= math.cos(tilt + math.radians(5.0))
        if lifts is None:
            ok &= (lift >= -GRID_TOL) & (lift <= self.travel + GRID_TOL)
        else:
            near = np.zeros(len(lift), dtype=bool)
            for value in np.atleast_1d(lifts):
                near |= np.abs(lift - value) < GRID_TOL
            ok &= near
        clipped = np.clip(lift, 0.0, self.travel)
        ok &= self.grid_low_in + clipped > self.geo['deck_height'] + reach.MARGIN
        ok &= self.grid_low + clipped > 0.0
        index = np.flatnonzero(ok)
        order = np.argsort(np.round(lift[index], 2)
                           + 0.1 * (np.abs(dx[index]) + np.abs(dy[index])))
        return bearing, [(int(i), float(np.clip(lift[i], 0.0, self.travel)))
                         for i in index[order]]

    def reachable(self, target, axis, tilt, lifts=None):
        """Quick check from the grid alone, for searches over many base poses."""
        return bool(self.candidates(target, axis, tilt, lifts)[1])

    def solve(self, target, axis, tilt, lifts=None, seeds=4):
        """
        Return (q, lift) putting the tool point on target, or None.

        The axis is within tilt of axis, and the arm clear of the chassis and the floor.
        Lowest carriage first. lifts=None lets the carriage move; a single value holds it.
        """
        target, axis = np.asarray(target, float), np.asarray(axis, float)
        bearing, found = self.candidates(target, axis, tilt, lifts)
        fixed = lifts is not None and np.ndim(lifts) == 0
        seen = []
        for index, lift in found:
            if any(abs(lift - other) < 0.04 for other in seen):
                continue
            seen.append(lift)
            x = np.append(self.grid_q[index], float(lifts) if fixed else lift)
            x[0] = -bearing
            lower = np.append(self.lower, x[4] if fixed else 0.0)
            upper = np.append(self.upper, x[4] if fixed else self.travel)
            free = 4 if fixed else 5
            for _ in range(30):
                error = self._error(x[:4], x[4], target, axis, tilt)
                if np.linalg.norm(error[:3]) < 1e-4 and error[3] == 0.0:
                    break
                jac = np.empty((4, free))
                for i in range(free):
                    dx = np.zeros(5)
                    dx[i] = 1e-5
                    jac[:, i] = (self._error(x[:4] + dx[:4], x[4] + dx[4], target, axis, tilt)
                                 - error) / 1e-5
                step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(4), error)
                x[:free] -= step
                x = np.clip(x, lower, upper)
            error = self._error(x[:4], x[4], target, axis, tilt)
            if np.linalg.norm(error[:3]) < SOLVE_TOL and error[3] < 0.05 * math.radians(3.0) \
                    and self.check.clearance(x[:4], x[4]) > 0.0:
                return x[:4], float(x[4])
            if len(seen) >= seeds:
                break
        return None

    def points(self, q, lift):
        """Return sampled arm part points in base_link, by link."""
        positions = {**dict(zip(reach.SOLVE_JOINTS, q)), 'lift_joint': lift}
        poses = self.model.link_poses(positions)
        return {link: local @ poses[link][:3, :3].T + poses[link][:3, 3]
                for link, local in self.link_points.items()}


# ---------------------------------------------------------------------------------------
# Frames


def to_base(pose, point):
    """Return a map point (x, y, z) in base_link of a base at pose (x, y, yaw)."""
    x, y, yaw = pose
    dx, dy = point[0] - x, point[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * dx + s * dy, -s * dx + c * dy, point[2]])


def dir_to_base(pose, vector):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([c * vector[0] + s * vector[1], -s * vector[0] + c * vector[1], vector[2]])


def to_map(pose, points):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    points = np.atleast_2d(points)
    return np.column_stack([x + c * points[:, 0] - s * points[:, 1],
                            y + s * points[:, 0] + c * points[:, 1], points[:, 2]])


# ---------------------------------------------------------------------------------------
# The room and what is in it


class Shapes:
    """Every shape of a home as edges, for fast footprint clearance (Home.clearance in numpy)."""

    def __init__(self, outlines):
        starts, ends, owners, vertices, vertex_owner = [], [], [], [], []
        self.names = [name for name, _ in outlines]
        self.polygons = []
        for i, (_, outline) in enumerate(outlines):
            points = np.asarray(outline, dtype=float)
            count = 1 if len(points) == 2 else len(points)
            for k in range(count):
                starts.append(points[k])
                ends.append(points[(k + 1) % len(points)])
                owners.append(i)
            vertices.extend(points)
            vertex_owner.extend([i] * len(points))
            if len(points) > 2:
                self.polygons.append((i, points))
        self.a, self.b = np.array(starts), np.array(ends)
        self.owner = np.array(owners)
        self.vertices, self.vertex_owner = np.array(vertices), np.array(vertex_owner)

    def centre_gaps(self, points):
        """Distance (N,) from points to the nearest shape edge, 0 inside a shape."""
        points = np.asarray(points, dtype=float)
        if not len(self.a):
            return np.full(len(points), np.inf)
        gaps = _point_segments(points, self.a, self.b).min(axis=1)
        for _, shape in self.polygons:
            r, s = shape, np.roll(shape, -1, axis=0)
            sg = _cross2(r[:, None], s[:, None], points[None]) >= 0
            gaps[sg.all(axis=0) | (~sg).all(axis=0)] = 0.0
        return gaps

    def gap(self, corners):
        """(gap, name) from a convex polygon to the nearest shape."""
        poly = np.asarray(corners, dtype=float)
        p, q = poly, np.roll(poly, -1, axis=0)
        # Edges crossing.
        d1 = _cross2(self.a[None], self.b[None], p[:, None])
        d2 = _cross2(self.a[None], self.b[None], q[:, None])
        d3 = _cross2(p[:, None], q[:, None], self.a[None])
        d4 = _cross2(p[:, None], q[:, None], self.b[None])
        crossing = ((d1 > 0) != (d2 > 0)) & ((d3 > 0) != (d4 > 0))
        if crossing.any():
            return 0.0, self.names[self.owner[np.argwhere(crossing)[0][1]]]
        # A shape's corner inside the polygon, or the polygon inside a shape.
        signs = _cross2(p[:, None], q[:, None], self.vertices[None]) >= 0
        inside = signs.all(axis=0) | (~signs).all(axis=0)
        if inside.any():
            return 0.0, self.names[self.vertex_owner[np.argmax(inside)]]
        for owner, shape in self.polygons:
            r, s = shape, np.roll(shape, -1, axis=0)
            sg = _cross2(r[:, None], s[:, None], poly[None]) >= 0
            if (sg.all(axis=0) | (~sg).all(axis=0)).any():
                return 0.0, self.names[owner]
        d_vertex = _point_segments(poly, self.a, self.b)       # (4, M)
        d_shape = _point_segments(self.vertices, p, q)          # (V, 4)
        best_edge = d_vertex.min(axis=0)
        best_vertex = d_shape.min(axis=1)
        i, j = int(best_edge.argmin()), int(best_vertex.argmin())
        if best_edge[i] <= best_vertex[j]:
            return float(best_edge[i]), self.names[self.owner[i]]
        return float(best_vertex[j]), self.names[self.vertex_owner[j]]


def _inside_convex(points, outline):
    """(N,) bool: points inside a convex outline."""
    shape = np.asarray(outline, dtype=float)
    r, s = shape, np.roll(shape, -1, axis=0)
    signs = _cross2(r[:, None], s[:, None], np.asarray(points)[None]) >= 0
    return signs.all(axis=0) | (~signs).all(axis=0)


def _cross2(o, a, b):
    return (a[..., 0] - o[..., 0]) * (b[..., 1] - o[..., 1]) - \
        (a[..., 1] - o[..., 1]) * (b[..., 0] - o[..., 0])


def _point_segments(points, a, b):
    """Distances (P, S) from points to segments a->b."""
    ab = b - a
    length2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    ap = points[:, None, :] - a[None]
    t = np.clip((ap * ab[None]).sum(axis=2) / length2[None], 0.0, 1.0)
    closest = a[None] + t[..., None] * ab[None]
    return np.linalg.norm(points[:, None, :] - closest, axis=2)


class Scene:
    """A home, the objects lying in it and its fixtures."""

    def __init__(self, home, items):
        self.home = home
        self.boxes = {box['name']: box for box in home.boxes}
        self.objects, self.by_name = [], {}
        for obj in items.get('objects', []):
            obj = self._object(obj)
            self.objects.append(obj)
            self.by_name[obj['name']] = obj
        self.fixtures = list(items.get('fixtures', []))
        geo = yaml.safe_load(ROBOT_YAML.read_text())['geometry']
        self.length, self.width = geo['footprint_length'], geo['footprint_width']
        self.shapes = Shapes(home.outlines())
        self.floor_items = Shapes([(obj['name'], self.outline(obj)) for obj in self.objects
                                   if obj['furniture'] == 'floor'
                                   and obj['surface'] == 'floor'])
        self.zones = Shapes([(zone['name'], zone['polygon']) for zone in home.keepout]) \
            if home.keepout else None
        self._indoor_mask()

    def _indoor_mask(self, cell=0.05):
        """Cells reachable from the start pose without crossing a wall: the inside of the home."""
        walls = np.array(self.home.walls)
        lo = walls.reshape(-1, 2).min(axis=0) - 0.5
        hi = walls.reshape(-1, 2).max(axis=0) + 0.5
        shape = np.ceil((hi - lo) / cell).astype(int)
        xs = lo[0] + (np.arange(shape[0]) + 0.5) * cell
        ys = lo[1] + (np.arange(shape[1]) + 0.5) * cell
        grid = np.stack(np.meshgrid(xs, ys, indexing='ij'), axis=-1).reshape(-1, 2)
        near = _point_segments(grid, walls[:, :2], walls[:, 2:]).min(axis=1)
        free = (near > cell).reshape(shape)
        seen = np.zeros(shape, dtype=bool)
        start = tuple(((np.array(self.home.start_pose[:2]) - lo) // cell).astype(int))
        stack = [start]
        while stack:
            i, j = stack.pop()
            if not (0 <= i < shape[0] and 0 <= j < shape[1]) or seen[i, j] or not free[i, j]:
                continue
            seen[i, j] = True
            stack.extend(((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)))
        self._indoor, self._lo, self._cell = seen, lo, cell

    def indoor(self, point):
        i, j = ((np.asarray(point[:2]) - self._lo) // self._cell).astype(int)
        return 0 <= i < self._indoor.shape[0] and 0 <= j < self._indoor.shape[1] and \
            bool(self._indoor[i, j])

    @classmethod
    def load(cls, home='bedroom_suite.yaml', items='bedroom_suite_items.yaml'):
        return cls(Home.load(HOMES / home), yaml.safe_load((HOMES / items).read_text()))

    def _object(self, obj):
        """
        Set an object's bottom height from what it rests on.

        That is the floor, a furniture box, or another object listed before it.
        """
        obj = dict(obj)
        obj.setdefault('yaw', 0.0)
        surface = obj['surface']
        if surface == 'floor':
            obj['z'], obj['furniture'] = 0.0, 'floor'
        elif surface in self.boxes:
            obj['z'], obj['furniture'] = float(self.boxes[surface]['z'][1]), surface
        else:
            below = self.by_name[surface]
            obj['z'] = below['z'] + grasp_rule.height(below)
            obj['furniture'] = below['furniture']
        return obj

    def prism(self, obj, grow=0.0):
        """Return an object's floor outline and height band, for clearance checks."""
        return self.outline(obj, grow), (obj['z'], obj['z'] + grasp_rule.height(obj))

    def supports(self, name):
        """Names of the objects under the named one, nearest first."""
        out, surface = [], self.by_name[name]['surface']
        while surface in self.by_name:
            out.append(surface)
            surface = self.by_name[surface]['surface']
        return out

    def resting_on(self, name, present):
        """Names of present objects that rest on the named one."""
        return [other for other in present if self.by_name[other]['surface'] == name]

    def outline(self, obj, grow=0.0):
        """Floor outline of an object (a cylinder as an octagon round it)."""
        x, y = obj['at']
        if obj['shape'] == 'cylinder':
            r = obj['size'][0] / 2.0 / math.cos(math.pi / 8) + grow
            return [(x + r * math.cos(a), y + r * math.sin(a))
                    for a in np.arange(8) * math.pi / 4 + math.pi / 8]
        return footprint((x, y, obj['yaw']), obj['size'][0], obj['size'][1], grow)

    def in_keepout(self, polygon):
        for zone in self.home.keepout:
            if polygon_gap(polygon, zone['polygon']) == 0.0:
                return True
        return False

    def base_clear(self, pose, skip=()):
        """Gap from a parked footprint to the furniture, walls and floor objects, and why."""
        if not self.indoor(pose):
            return False, 'outside the home'
        corners = footprint(pose, self.length, self.width)
        gap, nearest = self.shapes.gap(corners)
        if gap < GAP:
            return False, f'{gap:.3f} m from {nearest}'
        if self.zones is not None and self.zones.gap(corners)[0] == 0.0:
            return False, 'in a keep-out zone'
        if len(self.floor_items.names):
            gap, nearest = self.floor_items.gap(corners)
            if gap < ITEM_GAP and nearest not in skip:
                return False, f'on {nearest}'
        return True, ''

    def arm_hits(self, points, ignore=(), support=None, objects=()):
        """Name of the first furniture box, wall or listed object an arm point is inside."""
        everything = np.vstack(list(points.values()))
        for name in objects:
            outline, (bottom, top) = self.prism(self.by_name[name])
            near = (everything[:, 2] > bottom) & (everything[:, 2] < top + FURNITURE_MARGIN)
            if near.any() and _inside_convex(everything[near, :2], outline).any():
                return name
        for name, box in self.boxes.items():
            if name in ignore:
                continue
            bottom, top = (float(v) for v in box['z'])
            top += -SUPPORT_SINK if name == support else FURNITURE_MARGIN
            cx, cy = box['centre']
            yaw = float(box.get('yaw', 0.0))
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = everything[:, 0] - cx, everything[:, 1] - cy
            u, v = c * dx + s * dy, -s * dx + c * dy
            inside = (np.abs(u) < box['size'][0] / 2 + FURNITURE_MARGIN) & \
                (np.abs(v) < box['size'][1] / 2 + FURNITURE_MARGIN) & \
                (everything[:, 2] > bottom - FURNITURE_MARGIN) & \
                (everything[:, 2] < top)
            if inside.any():
                return name
        half = self.home.wall_thickness / 2 + FURNITURE_MARGIN
        for i, (x1, y1, x2, y2) in enumerate(self.home.walls):
            ax, ay = x2 - x1, y2 - y1
            length2 = ax * ax + ay * ay
            t = np.clip(((everything[:, 0] - x1) * ax + (everything[:, 1] - y1) * ay)
                        / length2, 0.0, 1.0)
            dist = np.hypot(everything[:, 0] - x1 - t * ax, everything[:, 1] - y1 - t * ay)
            if (dist < half).any() and f'wall_{i}' not in ignore:
                return f'wall_{i}'
        if (everything[:, 2] < 0.0).any():
            return 'floor'
        return None


# ---------------------------------------------------------------------------------------
# Picking


def approach_poses(scene, obj, skip=()):
    """
    Return parked base poses facing an object, nearest first.

    Each heads straight at it from the open floor, backed off until clear, plus small
    sideways shifts.
    """
    if obj['furniture'] == 'floor':
        headings = np.arange(16) * math.pi / 8
    else:
        yaw = float(scene.boxes[obj['furniture']].get('yaw', 0.0))
        headings = [yaw + k * math.pi / 2 for k in range(4)]
    poses = []
    for heading in headings:
        c, s = math.cos(heading), math.sin(heading)
        for shift in (0.0, 0.08, -0.08, 0.16, -0.16):
            target = (obj['at'][0] - s * shift, obj['at'][1] + c * shift)
            for step in range(0, 120):
                back = scene.length / 2 + 0.01 * step
                pose = (target[0] - back * c, target[1] - back * s, heading)
                corners = footprint(pose, scene.length, scene.width)
                if polygon_gap(corners, scene.outline(obj)) < ITEM_GAP:
                    continue
                if scene.base_clear(pose, skip)[0]:
                    poses.append((math.hypot(shift, back) + 0.05 * abs(shift), pose))
                    break
    poses.sort(key=lambda item: item[0])
    return [pose for _, pose in poses]


def plan_pick(scene, arm, obj, tries=12, present=None):
    """
    Plan a pick: {'status', 'reason', 'base', 'grasp', 'lift', 'q'}.

    present names the objects still in the room (all of them by default). Each other
    present object is an obstacle for the fingers, the palm and the arm, and one resting
    on this object blocks it outright. When only neighbours stand in the way, the status
    is 'blocked' and the reason names the first of them.
    """
    present = set(scene.by_name) if present is None else set(present)
    others = sorted(present - {obj['name']})
    on_top = scene.resting_on(obj['name'], others)
    if on_top:
        return {'status': 'blocked', 'reason': f'under {", ".join(on_top)}',
                'blockers': on_top}
    gone = set(scene.by_name) - present
    plan = _plan_pick(scene, arm, obj, tries, others, gone)
    if plan['status'] in ('pick', 'too heavy', 'no grasp') or not others:
        return plan
    # Would it work with the others gone? If not, the object's own reason comes first.
    below = scene.supports(obj['name'])
    alone = _plan_pick(scene, arm, obj, tries, below, gone | (set(others) - set(below)))
    if alone['status'] != 'pick':
        # Keep only the verdict: its base pose and grasp assumed the others gone.
        return {key: alone[key] for key in ('status', 'reason') if key in alone}
    blockers = list(plan.get('blockers') or [])
    corners = footprint(alone['base'], scene.length, scene.width)
    for name in set(others) - set(below):
        other = scene.by_name[name]
        if other['surface'] == 'floor' and \
                polygon_gap(corners, scene.outline(other)) < ITEM_GAP:
            blockers.append(name)
    blockers = sorted(set(blockers))
    if plan['status'] == 'no base pose' or not plan.get('blockers'):
        reason = f'no room to park: {", ".join(blockers)} in the way' if blockers \
            else plan['reason']
    else:
        reason = plan['reason']
    return {'status': 'blocked', 'reason': reason, 'blockers': blockers}


def _plan_pick(scene, arm, obj, tries, others, gone):
    if obj['mass'] > PAYLOAD:
        heavy = f'too heavy: {obj["mass"]:.2f} kg over the {PAYLOAD:.2f} kg payload'
    else:
        heavy = ''
    best, why, blockers = None, '', []
    poses = approach_poses(scene, obj, skip=gone | {obj['name']})
    poses = [pose for pose in poses if scene.base_clear(pose, gone)[0]]
    if not poses:
        return {'status': 'no base pose', 'reason': 'no clear place to park facing it'}
    for pose in poses[:tries]:
        shoulder = to_map(pose, arm.pan_origin[None, :])[0]
        bearing = math.atan2(obj['at'][1] - shoulder[1], obj['at'][0] - shoulder[0])
        grasps, reason = grasp_rule.grasps(obj, bearing, jaw_max=JAW_MAX)
        if not grasps:
            return {'status': 'no grasp', 'reason': reason}
        for grasp in grasps:
            hit = _gripper_hits(scene, grasp, others, obj)
            if hit:
                why = why or f'{grasp["kind"]} grasp: fingers meet {hit}'
                blockers.append(hit)
                continue
            result, fail = _try_grasp(scene, arm, obj, pose, grasp, others=others)
            if result and (best is None or (result['score'], -result['lift']) >
                           (best['score'], -best['lift'])):
                best = result
            if fail.split(' meets ')[-1] in scene.by_name:
                blockers.append(fail.split(' meets ')[-1])
            why = why or fail
        if best is not None:
            break
    if best is None:
        return {'status': 'out of reach', 'reason': why or 'no arm pose reaches it',
                'blockers': sorted(set(blockers))}
    best['status'] = 'too heavy' if heavy else 'pick'
    best['reason'] = heavy
    return best


def gripper_boxes(grasp, offset=0.0):
    """
    Return the open gripper as boxes (outline, (bottom, top)) in the map.

    Two fingers either side of the tool point along the jaw direction, and the palm
    behind them, moved back along the gripper axis by offset (the approach).
    """
    axis = np.asarray(grasp['axis'], dtype=float)
    p = np.asarray(grasp['position'], dtype=float) - axis * offset
    jaw = np.array([math.cos(grasp['jaw_yaw']), math.sin(grasp['jaw_yaw']), 0.0])
    half_open = grasp['width'] / 2.0 + FINGER_THICK / 2.0
    boxes = []
    if axis[2] < -0.5:      # straight down: vertical fingers under a palm
        for sign in (-1.0, 1.0):
            centre = p + jaw * sign * half_open
            boxes.append((footprint((centre[0], centre[1], grasp['jaw_yaw']),
                                    FINGER_THICK, FINGER_WIDTH),
                          (p[2], p[2] + FINGER_LENGTH)))
        boxes.append((footprint((p[0], p[1], grasp['jaw_yaw']),
                                grasp['width'] + 2 * FINGER_THICK, PALM[0]),
                      (p[2] + FINGER_LENGTH, p[2] + FINGER_LENGTH + PALM[1])))
    else:                   # level: fingers reach forward from a palm behind them
        heading = math.atan2(axis[1], axis[0])
        for sign in (-1.0, 1.0):
            centre = p + jaw * sign * half_open - axis * FINGER_LENGTH / 2.0
            boxes.append((footprint((centre[0], centre[1], heading),
                                    FINGER_LENGTH, FINGER_THICK),
                          (p[2] - FINGER_WIDTH / 2.0, p[2] + FINGER_WIDTH / 2.0)))
        centre = p - axis * (FINGER_LENGTH + PALM[1] / 2.0)
        boxes.append((footprint((centre[0], centre[1], heading), PALM[1],
                                grasp['width'] + 2 * FINGER_THICK),
                      (p[2] - PALM[0] / 2.0, p[2] + PALM[0] / 2.0)))
    return boxes


def _gripper_hits(scene, grasp, others, target):
    """Name of the first other object the open gripper meets on its way in, if any."""
    prisms = [(name, scene.prism(scene.by_name[name])) for name in others
              if name != target['surface']]
    if not prisms:
        return None
    for offset in np.arange(0.0, PRE_GRASP + 1e-9, 0.02):
        for outline, (bottom, top) in gripper_boxes(grasp, offset):
            for name, (shape, (low, high)) in prisms:
                if bottom < high and top > low and \
                        polygon_gap(outline, shape) < NEIGHBOUR_GAP:
                    return name
    return None


def _try_grasp(scene, arm, obj, pose, grasp, heights=8, others=()):
    """
    Try carriage heights from the lowest up.

    Stop at the first where the grasp, its pre-grasp and the lift-off all reach with the
    carriage still and the arm clear of the furniture.
    """
    target = to_base(pose, grasp['position'])
    axis = dir_to_base(pose, grasp['axis'])
    _, found = arm.candidates(target, axis, GRASP_TILT)
    if not found:
        return None, f'{grasp["kind"]} grasp out of reach'
    support = None if obj['furniture'] == 'floor' else obj['furniture']
    obstacles = [name for name in others if name != obj['surface']]
    lifts = []
    for _, lift in found:
        if all(abs(lift - other) >= 0.03 for other in lifts):
            lifts.append(lift)
    fail = ''
    for lift in lifts[:heights]:
        solved = arm.solve(target, axis, GRASP_TILT, lifts=lift)
        if solved is None:
            fail = fail or f'{grasp["kind"]} grasp out of reach'
            continue
        q, lift = solved
        ok = True
        for name, point in (('pre-grasp', target - axis * PRE_GRASP),
                            ('lift-off', target + np.array([0.0, 0.0, LIFT_OFF]))):
            if arm.solve(point, axis, GRASP_TILT, lifts=lift) is None:
                fail = fail or f'{grasp["kind"]} grasp: {name} out of reach'
                ok = False
                break
        if not ok:
            continue
        points = {link: to_map(pose, p) for link, p in arm.points(q, lift).items()}
        hit = scene.arm_hits(points, support=support, objects=obstacles)
        if hit:
            fail = f'{grasp["kind"]} grasp: arm meets {hit}'
            continue
        return {'base': tuple(float(v) for v in pose), 'grasp': grasp, 'lift': round(lift, 3),
                'q': [round(float(v), 3) for v in q], 'score': grasp['score']}, ''
    return None, fail


def clear_cluster(scene, arm, names, present=None):
    """
    Plan the order to pick a cluster of objects, a round at a time.

    Each round picks every object that can be picked with the others still there, best
    reached first, then plans the rest again. Objects that are too heavy or have no grasp
    stay, as obstacles. Returns (rounds, left): rounds is a list of lists of
    (name, plan), and left maps each object never picked to its last plan.
    """
    present = set(scene.by_name) if present is None else set(present)
    waiting = [name for name in names if name in present]
    rounds = []
    while waiting:
        plans = {name: plan_pick(scene, arm, scene.by_name[name], present=present)
                 for name in waiting}
        ready = [name for name in waiting if plans[name]['status'] == 'pick']
        if not ready:
            return rounds, plans
        ready.sort(key=lambda name: -plans[name]['score'])
        rounds.append([(name, plans[name]) for name in ready])
        present -= set(ready)
        waiting = [name for name in waiting if name not in ready]
    return rounds, {}


def clusters(scene):
    """Return the objects of each named cluster, in the items file's order."""
    out = {}
    for obj in scene.objects:
        if obj.get('cluster'):
            out.setdefault(obj['cluster'], []).append(obj['name'])
    return out


# ---------------------------------------------------------------------------------------
# Opening


def _unit(vector):
    vector = np.asarray(vector, dtype=float)
    return vector / np.linalg.norm(vector)


class Hinged:
    """A hinged leaf, opened through angles in degrees."""

    unit = '°'
    step = 5.0

    def __init__(self, fixture):
        self.f = fixture
        self.hinge = np.asarray(fixture['hinge'], float)
        edge = np.asarray(fixture['free_edge'], float) - self.hinge
        self.width = float(np.linalg.norm(edge))
        self.closed = edge / self.width
        opens = _unit(fixture['opens_to'])
        # Turning from closed towards opens_to is +1 (counter-clockwise) or -1.
        turn = self.closed[0] * opens[1] - self.closed[1] * opens[0]
        self.sense = 1.0 if turn > 0 else -1.0
        self.height = float(fixture['handle_height'])
        self.inset = float(fixture['handle_inset'])
        self.robot_side = 1.0 if fixture['side'] == 'pull' else -1.0
        self.end = float(fixture['open_deg'])
        self.modes = {'handle': self.handle, 'push': self.push_point,
                      'push middle': lambda deg: self.push_point(deg, 0.6)}
        self.first_modes = ('handle',)   # the latch or the seal needs the handle first

    def direction(self, deg):
        a = math.radians(deg) * self.sense
        c, s = math.cos(a), math.sin(a)
        return np.array([c * self.closed[0] - s * self.closed[1],
                         s * self.closed[0] + c * self.closed[1]])

    def normal(self, deg):
        """Return the leaf's unit normal on the side it swings towards."""
        d = self.direction(deg)
        return self.sense * np.array([-d[1], d[0]])

    def parts(self, deg):
        return [(tuple(self.hinge), tuple(self.hinge + self.width * self.direction(deg)))]

    def handle(self, deg):
        """Handle point (map, 3D) and the direction the hand comes in along."""
        side = self.robot_side * self.normal(deg)
        point = self.hinge + (self.width - self.inset) * self.direction(deg) + 0.06 * side
        return np.array([*point, self.height]), np.array([*(-side), 0.0])

    def push_point(self, deg, along=None):
        """
        Return where a closed hand pushes the leaf further open, and the push direction.

        The point is on the face the leaf moves away from: near the free edge, or at a
        fraction along it from the hinge.
        """
        back = -self.normal(deg)
        distance = self.width - 0.05 if along is None else self.width * along
        point = self.hinge + distance * self.direction(deg) + 0.04 * back
        return np.array([*point, self.height]), np.array([*(-back), 0.0])


class Drawer:
    """A drawer, pulled out through distances in metres."""

    unit = 'm'
    step = 0.025

    def __init__(self, fixture):
        self.f = fixture
        self.front = np.asarray(fixture['front'], float)
        self.out = _unit(fixture['out'])
        self.side = np.array([-self.out[1], self.out[0]]) * fixture['width'] / 2.0
        self.height = float(fixture['handle_height'])
        self.end = float(fixture['travel'])
        self.modes = {'handle': self.handle}
        self.first_modes = ('handle',)

    def parts(self, s):
        front = self.front + self.out * s
        corners = [front + self.side, front - self.side]
        return [(tuple(corners[0]), tuple(corners[1])),
                (tuple(corners[0]), tuple(corners[0] - self.out * s)),
                (tuple(corners[1]), tuple(corners[1] - self.out * s))]

    def handle(self, s):
        point = self.front + self.out * (s + 0.03)
        return np.array([*point, self.height]), np.array([*(-self.out), 0.0])


class Sliding:
    """A sliding panel in its wall, moved through distances in metres."""

    unit = 'm'
    step = 0.05

    def __init__(self, fixture):
        self.f = fixture
        self.start = np.asarray(fixture['handle'], float)
        self.slide = _unit(fixture['slide'])
        self.toward = _unit(fixture['robot_side'])
        self.height = float(fixture['handle_height'])
        self.end = float(fixture['travel'])
        self.modes = {'handle': self.handle}
        self.first_modes = ('handle',)

    def parts(self, s):
        return []

    def handle(self, s):
        point = self.start + self.slide * s + self.toward * 0.03
        return np.array([*point, self.height]), np.array([*(-self.toward), 0.0])


MOTIONS = {'hinged': Hinged, 'drawer': Drawer, 'sliding': Sliding}


def _part_blocked(scene, motion, value, ignore):
    """Name of a fixed shape a moving part would meet at a value, if any."""
    for part in motion.parts(value):
        if math.dist(*part) < 1e-6:
            continue
        for name, outline in scene.home.outlines():
            if name in ignore or name.startswith('wall_'):
                continue
            if polygon_gap(list(part), outline) < 0.01:
                return name
    return None


def _segment_rect_gaps(pose, half_l, half_w, a, b):
    """Gaps (N,) from a footprint rectangle at pose to segments a[i]-b[i] in the map."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)

    def local(p):
        dx, dy = p[:, 0] - x, p[:, 1] - y
        return np.column_stack([c * dx + s * dy, -s * dx + c * dy])

    a, b = local(np.asarray(a, float)), local(np.asarray(b, float))

    def outside(p):
        return np.hypot(np.maximum(np.abs(p[:, 0]) - half_l, 0.0),
                        np.maximum(np.abs(p[:, 1]) - half_w, 0.0))

    gaps = np.minimum(outside(a), outside(b))
    ab = b - a
    length2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    for corner in ((half_l, half_w), (-half_l, half_w), (-half_l, -half_w), (half_l, -half_w)):
        corner = np.asarray(corner)
        t = np.clip(((corner - a) * ab).sum(axis=1) / length2, 0.0, 1.0)
        gaps = np.minimum(gaps, np.hypot(*(a + t[:, None] * ab - corner).T))
    # A segment crossing the rectangle with neither end inside: clip it (Liang-Barsky).
    t0, t1 = np.zeros(len(a)), np.ones(len(a))
    for axis, half in ((0, half_l), (1, half_w)):
        for sign in (-1.0, 1.0):
            p_ = sign * ab[:, axis]
            q_ = half - sign * a[:, axis]
            with np.errstate(divide='ignore', invalid='ignore'):
                r = q_ / p_
            t0 = np.where(p_ < 0, np.maximum(t0, r), t0)
            t1 = np.where(p_ > 0, np.minimum(t1, r), t1)
            t1 = np.where((p_ == 0) & (q_ < 0), -1.0, t1)
    return np.where(t0 <= t1, 0.0, gaps)


def _parts_clear(scene, pose, motion, values):
    """(N,) bool: the moving parts at each value keep LEAF_GAP from the footprint."""
    segments = [(i, part) for i, value in enumerate(values) for part in motion.parts(value)
                if math.dist(*part) > 1e-6]
    clear = np.ones(len(values), dtype=bool)
    if segments:
        index = np.array([i for i, _ in segments])
        a = np.array([part[0] for _, part in segments])
        b = np.array([part[1] for _, part in segments])
        gaps = _segment_rect_gaps(pose, scene.length / 2, scene.width / 2, a, b)
        np.logical_and.at(clear, index, gaps >= LEAF_GAP)
    return clear


def _stage(scene, arm, pose, motion, values, point_of, lifts):
    """Return the longest run the hand follows from a still base: (count, lift)."""
    points, axes = zip(*(point_of(value) for value in values))
    targets = np.array([to_base(pose, p) for p in points])
    directions = np.array([dir_to_base(pose, v) for v in axes])
    clear = _parts_clear(scene, pose, motion, values)
    ok = clear[None] & arm.quick_lifts(targets, directions, HANDLE_TILT, lifts)
    counts = np.where(ok.all(axis=1), ok.shape[1], np.argmin(ok, axis=1))
    best = int(np.argmax(counts))           # the lowest carriage among the longest runs
    return int(counts[best]), float(lifts[best])


def _facing_poses(scene, point, near=0.3, far=0.85, step=0.075, spread=60.0):
    """
    Return clear parked poses from which the arm can work on a point.

    The point is 0.3 to 0.85 m from the base centre and within spread degrees of
    straight ahead.
    """
    xs = np.arange(point[0] - far, point[0] + far + 1e-9, step)
    ys = np.arange(point[1] - far, point[1] + far + 1e-9, step)
    grid = np.stack(np.meshgrid(xs, ys, indexing='ij'), axis=-1).reshape(-1, 2)
    distance = np.hypot(grid[:, 0] - point[0], grid[:, 1] - point[1])
    grid = grid[(distance >= near) & (distance <= far)]
    # The footprint fits in a circle of its half diagonal and holds one of its half width:
    # the centre's distance alone settles most positions.
    gaps = np.minimum(scene.shapes.centre_gaps(grid),
                      scene.floor_items.centre_gaps(grid) + GAP - ITEM_GAP)
    outer = math.hypot(scene.length, scene.width) / 2 + GAP
    inner = scene.width / 2 + GAP
    out = []
    for (x, y), gap in zip(grid, gaps):
        if gap < inner or not scene.indoor((x, y)):
            continue
        bearing = math.atan2(point[1] - y, point[0] - x)
        for turn in np.radians(np.arange(-spread, spread + 1e-9, 15.0)):
            pose = (round(float(x), 3), round(float(y), 3), bearing - float(turn))
            if (gap >= outer and scene.zones is None) or scene.base_clear(pose)[0]:
                out.append(pose)
    return out


def _confirm(scene, arm, pose, point_of, values, lift, ignore):
    """
    Confirm a stage with exact solves: (values, lift).

    Solve the first value with the carriage free near the table's height, then trim the
    run until its far end also solves at that height, with the arm clear of the furniture
    at both ends.
    """
    def clear(solved):
        points = {link: to_map(pose, p) for link, p in arm.points(*solved).items()}
        return scene.arm_hits(points, ignore=ignore) is None

    point, axis = point_of(values[0])
    near = np.arange(max(0.0, lift - 0.1), min(arm.travel, lift + 0.1) + 1e-9, 0.025)
    solved = arm.solve(to_base(pose, point), dir_to_base(pose, axis), HANDLE_TILT,
                       lifts=near, seeds=3)
    if solved is None or not clear(solved):
        return [], lift
    lift = solved[1]
    for end in range(len(values), 1, -1):
        point, axis = point_of(values[end - 1])
        solved = arm.solve(to_base(pose, point), dir_to_base(pose, axis), HANDLE_TILT,
                           lifts=lift, seeds=2)
        if solved is not None and clear(solved):
            return values[:end], lift
    return [], lift


def plan_fixture(scene, arm, fixture, max_stages=6):
    """
    Open a door, drawer or sliding door in stages.

    Each stage parks the base, takes the handle (or, for a hinged leaf after the first
    stage, pushes it near its free edge with the closed hand) and moves it while the base
    stays still, until the moving part would come within LEAF_GAP of the base or the hand
    runs out of reach. The next stage parks again and carries on from there. A leaf that
    would meet furniture stops short of it.
    """
    motion = MOTIONS[fixture['kind']](fixture)
    ignore = set(fixture.get('ignore', []))
    values = [round(float(v), 4) for v in np.arange(0.0, motion.end + 1e-9, motion.step)]
    blocked = None
    for i, value in enumerate(values):
        blocked = _part_blocked(scene, motion, value, ignore)
        if blocked:
            values = values[:max(i, 1)]
            break
    target = values[-1]
    lifts = np.arange(0.0, arm.travel + 1e-9, 0.025)
    stages, start = [], 0
    while start < len(values) - 1 and len(stages) < max_stages:
        rest = values[start:]
        modes = motion.first_modes if start == 0 else tuple(motion.modes)
        ranked = []
        for mode in modes:
            point_of = motion.modes[mode]
            for pose in _facing_poses(scene, point_of(rest[0])[0]):
                count, lift = _stage(scene, arm, pose, motion, rest, point_of, lifts)
                if count >= 2:
                    ranked.append((count, mode == 'handle', -lift, pose, lift, mode))
        ranked.sort(key=lambda item: item[:3], reverse=True)
        chosen = None
        for count, _, _, pose, lift, mode in ranked[:6]:
            covered, lift = _confirm(scene, arm, pose, motion.modes[mode], rest[:count], lift,
                                     ignore)
            if len(covered) >= 2 and (chosen is None or len(covered) > len(chosen[0])):
                chosen = (covered, pose, lift, mode)
                if len(covered) == count:
                    break
        if chosen is None:
            break
        covered, pose, lift, mode = chosen
        stages.append({'mode': mode, 'base': tuple(float(v) for v in pose), 'lift': float(lift),
                       'from': covered[0], 'to': covered[-1]})
        start += len(covered) - 1
    reached = stages[-1]['to'] if stages else 0.0
    result = {'kind': fixture['kind'], 'unit': motion.unit, 'stages': stages,
              'target': target, 'full': motion.end, 'reached': reached,
              'blocked_by': blocked, 'reason': ''}
    if not stages:
        result.update(status='no handle pose', reason='no parked pose reaches the handle')
        return result
    result['status'] = 'open' if reached >= motion.end - 1e-9 else 'partly open'
    _verify(scene, arm, motion, result, ignore)
    return result


def _verify(scene, arm, motion, result, ignore):
    """Solve both ends of each stage exactly and check the arm against the furniture."""
    for stage in result['stages']:
        point_of = motion.modes[stage['mode']]
        for value in (stage['from'], stage['to']):
            point, axis = point_of(value)
            solved = arm.solve(to_base(stage['base'], point), dir_to_base(stage['base'], axis),
                               HANDLE_TILT, lifts=stage['lift'])
            if solved is None:
                result.update(status='unverified', reason=f'exact solve failed at {value}')
                return
            points = {link: to_map(stage['base'], p)
                      for link, p in arm.points(*solved).items()}
            hit = scene.arm_hits(points, ignore=ignore)
            if hit:
                result.update(status='arm blocked', reason=f'arm meets {hit} at {value}')
                return


# ---------------------------------------------------------------------------------------
# Report


def plan_all(scene=None, arm=None, doors=False):
    """Plan every pick with everything in place, clear each cluster, and open the doors."""
    scene = scene or Scene.load()
    arm = arm or Arm()
    picks = {obj['name']: plan_pick(scene, arm, obj) for obj in scene.objects}
    cleared = {name: clear_cluster(scene, arm, names)
               for name, names in clusters(scene).items()}
    opens = {fixture['name']: plan_fixture(scene, arm, fixture)
             for fixture in scene.fixtures} if doors else {}
    return scene, picks, cleared, opens


def _pose_text(pose):
    if not pose:
        return ''
    heading = 180.0 - (180.0 - math.degrees(pose[2])) % 360.0
    return f'({pose[0]:.2f}, {pose[1]:.2f}, {heading:.0f}°)'


def _amount(plan, value):
    return f'{value:.0f}°' if plan['unit'] == '°' else f'{value * 100:.0f} cm'


def markdown(scene, picks, cleared, opens):
    """Return the two tables in docs/picking_and_opening.md."""
    lines = ['| Object | On | Result | Base (x, y, heading) | Grasp | Carriage | Note |',
             '|---|---|---|---|---|---|---|']
    for obj in scene.objects:
        plan = picks[obj['name']]
        grasp = plan.get('grasp')
        grasp_text = (f'{grasp["kind"]}, {grasp["width"] * 100:.1f} cm open, tool at '
                      f'{grasp["position"][2]:.2f} m' if grasp else '')
        lift = f'{plan["lift"]:.2f} m' if 'lift' in plan else ''
        lines.append(f'| {obj["name"]} | {obj["surface"]} | {plan["status"]} | '
                     f'{_pose_text(plan.get("base"))} | {grasp_text} | {lift} | '
                     f'{plan.get("reason", "")} |')
    lines += ['', '| Cluster | Round 1 | Later rounds | Left, and why |', '|---|---|---|---|']
    for cluster, (rounds, left) in cleared.items():
        first = ', '.join(name for name, _ in rounds[0]) if rounds else ''
        later = '<br>'.join(f'{i + 2}: ' + ', '.join(name for name, _ in r)
                            for i, r in enumerate(rounds[1:]))
        stay = '<br>'.join(f'{name}: {plan["reason"] or plan["status"]}'
                           for name, plan in left.items())
        lines.append(f'| {cluster} | {first} | {later} | {stay} |')
    if not opens:
        return '\n'.join(lines)
    lines += ['', '| Fixture | Result | Stages: what the hand does, from where (x, y, heading), '
              'carriage | Note |', '|---|---|---|---|']
    for fixture in scene.fixtures:
        plan = opens[fixture['name']]
        stages = '<br>'.join(
            f'{i + 1}. {stage["mode"]} {_amount(plan, stage["from"])} to '
            f'{_amount(plan, stage["to"])} from {_pose_text(stage["base"])}, '
            f'{stage["lift"]:.2f} m' for i, stage in enumerate(plan['stages']))
        note = plan.get('reason', '')
        if plan.get('blocked_by'):
            note = (note + '; ' if note else '') + f'stops at {plan["blocked_by"]}'
        result = plan['status']
        if plan['status'] == 'partly open':
            result += f', {_amount(plan, plan["reached"])} of {_amount(plan, plan["full"])}'
        lines.append(f'| {fixture["name"]} | {result} | {stages} | {note} |')
    return '\n'.join(lines)


def to_yaml(picks, opens):
    """Every plan as plain YAML, for world memory and the skills to start from."""
    def plain(value):
        if isinstance(value, dict):
            return {k: plain(v) for k, v in value.items() if k != 'q' or v}
        if isinstance(value, (list, tuple, np.ndarray)):
            return [plain(v) for v in value]
        if isinstance(value, (float, np.floating)):
            return round(float(value), 3)
        if isinstance(value, np.integer):
            return int(value)
        return value
    return yaml.safe_dump({'picks': plain(picks), 'openings': plain(opens)},
                          sort_keys=False, width=99)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--markdown', action='store_true', help='print the tables')
    parser.add_argument('--yaml', help='write every plan to this file')
    parser.add_argument('--doors', action='store_true', help='also plan the doors')
    args = parser.parse_args()
    scene, picks, cleared, opens = plan_all(doors=args.doors)
    if args.yaml:
        Path(args.yaml).write_text(to_yaml(picks, opens))
    if args.markdown:
        print(markdown(scene, picks, cleared, opens))
    elif not args.yaml:
        print(to_yaml(picks, opens))


if __name__ == '__main__':
    main()
