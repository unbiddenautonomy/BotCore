"""
Drive the mock robot round a home's tour while slam_toolbox maps it, then score the map.

Run it beside the mock robot with SLAM, in autonomous mode:

    ros2 launch bb_bringup mock_robot.launch.py home:=<home.yaml> slam:=true control:=auto
    ros2 run bb_sim room_tour <home.yaml> <output_dir>

The robot follows the home's `tour:` waypoints as a skill would, on /act/cmd_vel/skill,
steering by the simulator's true pose. At the end it writes to the output directory:
slam_map.pgm and .yaml (the SLAM map, as map_saver writes it), true_map.pgm and .yaml
(what the lidar should see), overlay.png (the SLAM map in the home, with missed walls in
red and the path in blue) and result.json. It exits with 1 if the robot skipped a
waypoint or the map is out of place.
"""
import json
import math
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
from bb_sim import map_compare, map_export, tour
from bb_sim.home import Home
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
import yaml

MIN_PRECISION = 0.85  # share of SLAM wall cells that must sit on a true wall


class Tour:

    def __init__(self, node, home, waypoints):
        self.node = node
        self.home = home
        self.waypoints = waypoints
        self.pose = None
        self.path = []
        self.maps = []
        self.ready = False
        node.create_subscription(PoseStamped, '/sim/pose', self._on_pose, 10)
        node.create_subscription(PointCloud2, '/perceive/range_memory', self._on_memory, 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(OccupancyGrid, '/map', self.maps.append, qos)
        self.cmd = node.create_publisher(TwistStamped, '/act/cmd_vel/skill', 10)

    def _on_pose(self, msg):
        q = msg.pose.orientation
        self.pose = (msg.pose.position.x, msg.pose.position.y,
                     2.0 * math.atan2(q.z, q.w))
        if not self.path or math.dist(self.path[-1], self.pose[:2]) > 0.02:
            self.path.append(self.pose[:2])

    def _on_memory(self, _):
        self.ready = True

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

    def drive(self):
        """Visit every waypoint. Return the indices of those skipped."""
        skipped = []
        for index, (*target, reverse) in enumerate(self.waypoints):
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
                    self.send(*tour.command(self.pose, target, reverse))
                    next_send = now + 0.05
            self.node.get_logger().info(f'waypoint {index} {tuple(target)}: done')
        for _ in range(10):
            self.send(0.0, 0.0)
            self.spin_for(0.05)
        return skipped


def write_slam_map(directory, grid_msg):
    """Write the SLAM map as map_saver does: slam_map.pgm and slam_map.yaml."""
    info = grid_msg.info
    data = np.array(grid_msg.data, dtype=np.int16).reshape(info.height, info.width)
    image = np.full(data.shape, 205, dtype=np.uint8)
    image[data == 0] = 254
    image[data > 50] = 0
    with open(os.path.join(directory, 'slam_map.pgm'), 'wb') as stream:
        stream.write(f'P5\n{info.width} {info.height}\n255\n'.encode())
        stream.write(image[::-1].tobytes())
    with open(os.path.join(directory, 'slam_map.yaml'), 'w') as stream:
        yaml.safe_dump({
            'image': 'slam_map.pgm', 'mode': 'trinary', 'resolution': info.resolution,
            'origin': [info.origin.position.x, info.origin.position.y, 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.25}, stream)
    return data


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(2)
    home_path, out = sys.argv[1], sys.argv[2]
    waypoints = tour.load_tour(home_path)
    home = Home.load(home_path)
    robot_yaml = os.path.join(
        get_package_share_directory('bb_description'), 'config', 'robot.yaml')
    with open(robot_yaml) as stream:
        lidar_height = yaml.safe_load(stream)['geometry']['lidar_height']
    os.makedirs(out, exist_ok=True)

    rclpy.init()
    node = rclpy.create_node('room_tour')
    runner = Tour(node, home, waypoints)
    try:
        # The collision monitor holds the base still until the range memory runs.
        runner.spin_for(180.0, lambda: runner.ready and runner.pose is not None)
        if not (runner.ready and runner.pose):
            node.get_logger().error('the mock robot did not come up')
            sys.exit(1)
        started = time.monotonic()
        skipped = runner.drive()
        driven = time.monotonic() - started
        # slam_toolbox publishes the map every 2 s: wait for one with the last scans.
        count = len(runner.maps)
        runner.spin_for(15.0, lambda: len(runner.maps) > count + 1)
        if not runner.maps:
            node.get_logger().error('slam_toolbox published no map')
            sys.exit(1)
        grid_msg = runner.maps[-1]
        info = grid_msg.info
        grid = write_slam_map(out, grid_msg)
        map_export.write_map(out, 'true_map', map_export.occupancy(home, lidar_height), home)
        origin = (info.origin.position.x, info.origin.position.y)
        true_points = map_compare.truth_cells(home, lidar_height)
        slam_points = map_compare.cells_in_home(grid, info.resolution, origin, home.start_pose)
        result = map_compare.compare(slam_points, true_points)
        moved = sum(math.dist(a, b) for a, b in zip(runner.path, runner.path[1:]))
        result.update({
            'home': home.name, 'waypoints': len(waypoints), 'skipped': skipped,
            'driven_m': round(moved, 2), 'driven_s': round(driven, 1)})
        map_compare.write_png(os.path.join(out, 'overlay.png'), map_compare.overlay(
            home, (grid, info.resolution, origin, home.start_pose), true_points, runner.path))
        with open(os.path.join(out, 'result.json'), 'w') as stream:
            json.dump(result, stream, indent=2)
        print(json.dumps(result, indent=2))
        if skipped or result['precision'] < MIN_PRECISION:
            sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
