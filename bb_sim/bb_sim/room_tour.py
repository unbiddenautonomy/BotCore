"""
Test SLAM in a simulated home: map it on a tour, then localise in the map among clutter.

Map, beside the mock robot with SLAM in autonomous mode:

    ros2 launch bb_bringup mock_robot.launch.py home:=<home.yaml> slam:=true control:=auto \
        odom_error:=true lidar_noise:=0.01
    ros2 run bb_sim room_tour map <home.yaml> <map_dir> [laps]

The robot drives the home's `tour:` waypoints `laps` times (default 2) as a skill would,
on /act/cmd_vel/skill, steering by the simulator's true pose. It writes to map_dir:

- slam_map.pgm/.yaml: the SLAM map.
- nav_map.pgm/.yaml: the SLAM map with the overhangs the lidar sees under, such as a
  bed, drawn in for Nav2.
- room.posegraph/.data: slam_toolbox's pose graph.
- slam_places.yaml: the home's places in the SLAM map's frame.
- keepout.pgm/.yaml (empty), true_map.pgm/.yaml, overlay.png and result.json.

It scores the map's walls against the home (overall, and per area against the walls the
lidar could see from the path), and the pose slam_toolbox gave the robot against its true
pose, beside what wheel odometry alone gave.

Localise, beside the mock robot on that map, in the same or a cluttered home:

    ros2 launch bb_bringup mock_robot.launch.py home:=<home.yaml> nav:=true control:=auto \
        map:=<map_dir>/nav_map.yaml keepout_mask:=<map_dir>/keepout.yaml \
        places:=<map_dir>/slam_places.yaml posegraph:=<map_dir>/room \
        odom_error:=true lidar_noise:=0.01
    ros2 run bb_sim room_tour localize <home.yaml> <out_dir>

GoToPlace visits the home's `visits:` in order. It scores each visit and the localisation
error all the way.

Pass marks come from the home's `tour_checks:`. Either mode exits with 1 when one fails.
"""
from collections import deque
import json
import math
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
from bb_interfaces.action import GoToPlace
from bb_interfaces.msg import SkillCode
from bb_sim import map_compare, map_export, tour
from bb_sim.home import Home, read_home
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from slam_toolbox.srv import SerializePoseGraph
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

TF_LAG = 0.5  # s: look a true pose's estimate up this long after it, once TF has it
CODES = {getattr(SkillCode, n): n for n in dir(SkillCode) if n.isupper()}


def yaw_of(q):
    return 2.0 * math.atan2(q.z, q.w)


class Run:
    """The ROS side: true pose, estimated poses, the map, and the base command."""

    def __init__(self, node, start_pose):
        self.node = node
        self.start_pose = start_pose
        self.pose = None
        self.path = []           # true (x, y, yaw) in the home
        self.errors = []         # (time, slam xy error, slam yaw error, odom xy error)
        self.estimates = []      # estimated (x, y) in the home, for the overlay
        self.maps = []
        self.ready = False
        self._pending = deque()
        self.tf = Buffer(cache_time=Duration(seconds=60.0))
        self._listener = TransformListener(self.tf, node)
        node.create_subscription(PoseStamped, '/sim/pose', self._on_pose, 10)
        node.create_subscription(PointCloud2, '/perceive/range_memory', self._on_memory, 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(OccupancyGrid, '/map', self.maps.append, qos)
        self.cmd = node.create_publisher(TwistStamped, '/act/cmd_vel/skill', 10)
        node.create_timer(0.1, self._check_estimates)

    def _on_pose(self, msg):
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw_of(msg.pose.orientation))
        if not self.path or math.dist(self.path[-1][:2], self.pose[:2]) > 0.02:
            self.path.append(self.pose)
        self._pending.append((Time.from_msg(msg.header.stamp), self.pose))

    def _on_memory(self, _):
        self.ready = True

    def _lookup(self, parent, stamp):
        t = self.tf.lookup_transform(parent, 'base_link', stamp).transform
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def odom_pose(self):
        """Return the latest odom -> base_link as (x, y, yaw)."""
        return self._lookup('odom', Time())

    def _check_estimates(self):
        """Compare the estimated poses with the true ones, TF_LAG late so TF has them."""
        now = self.node.get_clock().now()
        while self._pending and (now - self._pending[0][0]).nanoseconds > TF_LAG * 1e9:
            stamp, truth = self._pending.popleft()
            # The SLAM map and odom frames both start where the robot started.
            true_local = map_compare.to_frame(self.start_pose, truth)
            try:
                slam = self._lookup('map', stamp)
                odom = self._lookup('odom', stamp)
            except TransformException:
                continue
            self.errors.append((
                time.monotonic(),
                math.dist(slam[:2], true_local[:2]),
                abs(math.remainder(slam[2] - true_local[2], 2.0 * math.pi)),
                math.dist(odom[:2], true_local[:2])))
            sx, sy, syaw = self.start_pose
            c, s = math.cos(syaw), math.sin(syaw)
            self.estimates.append((sx + c * slam[0] - s * slam[1], sy + s * slam[0] + c * slam[1]))

    def send(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.cmd.publish(msg)

    def spin_for(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def wait_until_up(self):
        # The collision monitor holds the base still until the range memory runs.
        self.spin_for(180.0, lambda: self.ready and self.pose is not None)
        return self.ready and self.pose is not None

    def drive(self, waypoints):
        """Visit every waypoint. Return the indices of those skipped."""
        skipped = []
        start = self.start_pose[:2]
        for index, (*target, reverse) in enumerate(waypoints):
            best, best_at = math.inf, time.monotonic()
            next_send = time.monotonic()
            while True:
                rclpy.spin_once(self.node, timeout_sec=0.01)
                distance = math.dist(self.pose[:2], target)
                if distance < tour.REACHED:
                    break
                now = time.monotonic()
                # Progress is getting closer, or turning towards the waypoint on the spot.
                facing = self.pose[2] + (math.pi if reverse else 0.0)
                progress = distance + 0.2 * abs(tour.wrap(
                    math.atan2(target[1] - self.pose[1], target[0] - self.pose[0]) - facing))
                if progress < best - 0.02:
                    best, best_at = progress, now
                if now - best_at > tour.STUCK_AFTER:
                    self.node.get_logger().error(
                        f'skipped waypoint {index} {tuple(target)}: stuck at {self.pose}')
                    skipped.append(index)
                    break
                if now >= next_send:
                    self.send(*tour.command(self.pose, target, reverse, start))
                    next_send = now + 0.05
            self.node.get_logger().info(f'waypoint {index} {tuple(target)}: done')
            start = target
        for _ in range(10):
            self.send(0.0, 0.0)
            self.spin_for(0.05)
        return skipped

    def error_stats(self, since=0.0, until=math.inf):
        rows = [e for e in self.errors if since <= e[0] < until]
        if not rows:
            return {'samples': 0}
        slam, yaw, odom = (np.array([r[i] for r in rows]) for i in (1, 2, 3))
        return {
            'samples': len(rows),
            'slam_mean_m': round(float(slam.mean()), 3),
            'slam_max_m': round(float(slam.max()), 3),
            'slam_final_m': round(float(slam[-1]), 3),
            'slam_max_yaw_deg': round(math.degrees(float(yaw.max())), 1),
            'odom_max_m': round(float(odom.max()), 3),
            'odom_final_m': round(float(odom[-1]), 3)}


def write_grid(directory, name, data, info):
    """Write occupancy data (rows, cols; row 0 at the bottom) as map_saver does."""
    image = np.full(data.shape, 205, dtype=np.uint8)
    image[data == 0] = 254
    image[data > 50] = 0
    with open(os.path.join(directory, name + '.pgm'), 'wb') as stream:
        stream.write(f'P5\n{data.shape[1]} {data.shape[0]}\n255\n'.encode())
        stream.write(image[::-1].tobytes())
    with open(os.path.join(directory, name + '.yaml'), 'w') as stream:
        yaml.safe_dump({
            'image': name + '.pgm', 'mode': 'trinary', 'resolution': info.resolution,
            'origin': [info.origin.position.x, info.origin.position.y, 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.25}, stream)


def costmap_image(grid_msg, robot, goal, scale=4):
    """
    Draw a Nav2 costmap as an RGB image.

    Free is white, inflated grey, inscribed orange, lethal black and unknown pale blue,
    with the robot's true pose in blue and the goal in red.
    """
    info = grid_msg.info
    cost = np.array(grid_msg.data, dtype=np.int16).reshape(info.height, info.width)
    image = np.full(cost.shape + (3,), 255, dtype=np.uint8)
    shade = (255 - 2 * np.clip(cost, 0, 98)).astype(np.uint8)
    image[...] = shade[..., None]
    image[cost == 99] = (240, 150, 40)
    image[cost == 100] = (0, 0, 0)
    image[cost < 0] = (200, 220, 245)
    for pose, colour in ((robot, (40, 90, 230)), (goal, (220, 40, 40))):
        if pose is None:
            continue
        x, y = pose[:2]
        col = int((x - info.origin.position.x) / info.resolution)
        row = int((y - info.origin.position.y) / info.resolution)
        image[max(0, row - 2):row + 3, max(0, col - 2):col + 3] = colour
    image = image[::-1]
    return np.repeat(np.repeat(image, scale, axis=0), scale, axis=1)


def robot_yaml():
    path = os.path.join(get_package_share_directory('bb_description'), 'config', 'robot.yaml')
    with open(path) as stream:
        return yaml.safe_load(stream)


def robot_geometry():
    return robot_yaml()['geometry']


def check(result, checks, failures):
    """Add a failure for each pass mark the result misses."""
    def need(ok, text):
        if not ok:
            failures.append(text)
    if 'min_precision' in checks and 'precision' in result:
        need(result['precision'] >= checks['min_precision'],
             f"map precision {result['precision']:.2f} < {checks['min_precision']}")
    pose = result.get('pose_error', {})
    if 'max_pose_error' in checks and pose.get('samples'):
        need(pose['slam_max_m'] <= checks['max_pose_error'],
             f"pose error {pose['slam_max_m']:.2f} m > {checks['max_pose_error']} m")
    elif 'max_pose_error' in checks:
        failures.append('no pose estimates: TF map -> base_link missing')
    for area, minimum in checks.get('min_area_coverage', {}).items():
        got = result.get('areas', {}).get(area, {}).get('coverage', 0.0)
        need(got >= minimum, f'{area} coverage {got:.2f} < {minimum}')


def map_mode(node, home_path, out, laps):
    data = read_home(home_path)
    home = Home(data)
    geometry = robot_geometry()
    run = Run(node, home.start_pose)
    if not run.wait_until_up():
        return {'error': 'the mock robot did not come up'}, ['the mock robot did not come up']
    waypoints = tour.load_tour(home_path)
    skipped, lap_times = [], []
    started = time.monotonic()
    for lap in range(laps):
        lap_start = time.monotonic()
        skipped += [(lap, i) for i in run.drive(waypoints)]
        lap_times.append((lap_start, time.monotonic()))
    driven = time.monotonic() - started
    # slam_toolbox publishes the map every 2 s: wait for one with the last scans.
    count = len(run.maps)
    run.spin_for(15.0, lambda: len(run.maps) > count + 1)
    if not run.maps:
        return {'error': 'no map'}, ['slam_toolbox published no map']

    serialize = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    saved = False
    if serialize.wait_for_service(timeout_sec=10.0):
        future = serialize.call_async(SerializePoseGraph.Request(
            filename=os.path.join(os.path.abspath(out), 'room')))
        rclpy.spin_until_future_complete(node, future, timeout_sec=60.0)
        saved = future.done() and future.result() is not None

    grid_msg = run.maps[-1]
    info = grid_msg.info
    grid = np.array(grid_msg.data, dtype=np.int16).reshape(info.height, info.width)
    write_grid(out, 'slam_map', grid, info)
    # The map Nav2 plans on: the SLAM map with the overhangs the lidar cannot see.
    rangers = robot_yaml()['rangers']
    top = rangers['first_row_height'] + (rangers['rows'] - 1) * rangers['spacing']
    write_grid(out, 'nav_map', map_compare.add_overhangs(
        grid, info.resolution, (info.origin.position.x, info.origin.position.y),
        home.start_pose, home, geometry['lidar_height'], top), info)
    write_grid(out, 'keepout', np.zeros_like(grid), info)
    places = {name: [round(v, 3) for v in map_compare.to_frame(home.start_pose, pose)]
              for name, pose in home.places.items()}
    with open(os.path.join(out, 'slam_places.yaml'), 'w') as stream:
        yaml.safe_dump({'places': places}, stream)
    lidar_height = geometry['lidar_height']
    map_export.write_map(out, 'true_map', map_export.occupancy(home, lidar_height), home)

    origin = (info.origin.position.x, info.origin.position.y)
    slam_points = map_compare.cells_in_home(grid, info.resolution, origin, home.start_pose)
    true_points = map_compare.truth_cells(home, lidar_height)
    visible = map_compare.visible_cells(
        home, lidar_height, run.path, geometry['lidar_x'],
        math.radians(float(geometry.get('lidar_fov_deg', 360.0))))
    result = map_compare.compare(slam_points, true_points)
    result['visible_coverage'] = map_compare.compare(slam_points, visible)['coverage']
    result['areas'] = {
        name: {'coverage': round(scores['coverage'], 3), 'visible_cells': scores['true_cells']}
        for name, scores in map_compare.by_area(
            data.get('areas', {}), slam_points, visible).items()}
    result.update({
        'home': home.name, 'laps': laps, 'waypoints': len(waypoints), 'skipped': skipped,
        'driven_m': round(sum(math.dist(a[:2], b[:2])
                              for a, b in zip(run.path, run.path[1:])), 2),
        'driven_s': round(driven, 1), 'posegraph_saved': saved,
        'pose_error': run.error_stats(),
        'pose_error_by_lap': [run.error_stats(a, b) for a, b in lap_times]})
    map_compare.write_png(os.path.join(out, 'overlay.png'), map_compare.overlay(
        home, (grid, info.resolution, origin, home.start_pose), true_points,
        [p[:2] for p in run.path]))

    failures = [f'skipped waypoint {i} on lap {lap + 1}' for lap, i in skipped]
    if not saved:
        failures.append('slam_toolbox did not save the pose graph')
    check(result, data.get('tour_checks', {}), failures)
    return result, failures


def localize_mode(node, home_path, out):
    data = read_home(home_path)
    home = Home(data)
    run = Run(node, home.start_pose)
    if not run.wait_until_up():
        return {'error': 'the mock robot did not come up'}, ['the mock robot did not come up']
    costmap = {}
    node.create_subscription(
        OccupancyGrid, '/global_costmap/costmap', lambda msg: costmap.update(last=msg), 1)
    node.create_subscription(
        OccupancyGrid, '/local_costmap/costmap', lambda msg: costmap.update(local=msg), 1)
    client = ActionClient(node, GoToPlace, '/act/go_to_place')
    if not client.wait_for_server(timeout_sec=120.0):
        return {'error': 'no GoToPlace'}, ['GoToPlace did not come up']

    def go(place, timeout):
        future = client.send_goal_async(GoToPlace.Goal(place=place))
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            return None
        result = handle.get_result_async()
        run.spin_for(timeout, result.done)
        return result.result().result if result.done() else None

    end = time.monotonic() + 240.0
    while time.monotonic() < end:  # GoToPlace answers UNSUPPORTED until Nav2 is up.
        answer = go('nowhere', 20.0)
        if answer is not None and answer.code != SkillCode.UNSUPPORTED:
            break
        run.spin_for(2.0)
    run.spin_for(5.0)  # Let the costmaps fill.
    started = time.monotonic()
    visits, failures = [], []
    checks = data.get('tour_checks', {})
    for place in data.get('visits', []):
        began = time.monotonic()
        answer = go(place, 240.0)
        miss = math.dist(run.pose[:2], home.places[place][:2])
        code = CODES.get(answer.code, str(answer.code)) if answer else 'TIMEOUT'
        visits.append({'place': place, 'code': code,
                       'detail': answer.detail if answer else '',
                       'seconds': round(time.monotonic() - began, 1),
                       'true_miss_m': round(miss, 3)})
        node.get_logger().info(f'visit {visits[-1]}')
        if code != 'SUCCESS':
            failures.append(f'GoToPlace {place}: {code} {visits[-1]["detail"]}')
            if 'last' in costmap:
                map_compare.write_png(
                    os.path.join(out, f'costmap_{place}.png'), costmap_image(
                        costmap['last'], map_compare.to_frame(home.start_pose, run.pose),
                        map_compare.to_frame(home.start_pose, home.places[place])))
            if 'local' in costmap:
                try:
                    robot = run.odom_pose()
                except TransformException:
                    robot = None
                map_compare.write_png(
                    os.path.join(out, f'local_costmap_{place}.png'),
                    costmap_image(costmap['local'], robot, None, scale=8))
        elif miss > checks.get('max_miss', 0.25):
            failures.append(f'{place}: ended {miss:.2f} m from the place')
    result = {'home': home.name, 'visits': visits,
              'driven_s': round(time.monotonic() - started, 1),
              'pose_error': run.error_stats()}
    check(result, {k: v for k, v in checks.items() if k == 'max_pose_error'}, failures)
    # The true walls in black, the true path in blue and the estimated one in orange.
    image = map_compare.overlay(
        home, (np.full((1, 1), -1), 1.0, (0.0, 0.0), (0.0, 0.0, 0.0)), np.zeros((0, 2)),
        [p[:2] for p in run.path])
    true_points = map_compare.truth_cells(home, robot_geometry()['lidar_height'])
    image = map_compare.draw_points(image, home, true_points, (0, 0, 0))
    image = map_compare.draw_points(
        image, home, np.array(run.estimates, dtype=float).reshape(-1, 2), (240, 140, 20))
    map_compare.write_png(os.path.join(out, 'localize.png'), image)
    return result, failures


def main():
    usage = 'room_tour map <home.yaml> <map_dir> [laps] | localize <home.yaml> <out_dir>'
    if len(sys.argv) < 4 or sys.argv[1] not in ('map', 'localize'):
        print(__doc__ + '\n' + usage)
        sys.exit(2)
    mode, home_path, out = sys.argv[1:4]
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('room_tour')
    try:
        if mode == 'map':
            laps = int(sys.argv[4]) if len(sys.argv) > 4 else 2
            result, failures = map_mode(node, home_path, out, laps)
        else:
            result, failures = localize_mode(node, home_path, out)
        result['failures'] = failures
        with open(os.path.join(out, 'result.json'), 'w') as stream:
            json.dump(result, stream, indent=2)
        print(json.dumps(result, indent=2))
        if failures:
            sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
