"""
slam_toolbox builds a map of the simulated home from the mock robot's lidar.

The robot drives out, turns round and drives back as a skill would, in autonomous mode,
so that slam_toolbox gets scans from several poses: a cell joins the map only once more
than two scans have passed through it.
"""
import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from nav_msgs.msg import OccupancyGrid, Odometry
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray

HOME = os.path.join(get_package_share_directory('bb_sim'), 'homes', 'obstacle_course.yaml')


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('bb_bringup'), 'launch', 'mock_robot.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'home': HOME, 'slam': 'true', 'control': 'auto'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestMapping(unittest.TestCase):

    def test_slam_publishes_a_map_of_the_room(self):
        rclpy.init()
        node = rclpy.create_node('test_mapping')
        maps = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(OccupancyGrid, '/map', maps.append, qos)
        turn = node.create_publisher(TwistStamped, '/act/cmd_vel/skill', 10)
        poses = []
        node.create_subscription(Odometry, '/odom', lambda msg: poses.append(msg.pose.pose), 10)
        memory = []
        node.create_subscription(PointCloud2, '/perceive/range_memory', memory.append, 10)
        graphs = []
        node.create_subscription(
            MarkerArray, '/slam_toolbox/graph_visualization', graphs.append, 10)
        try:
            # The collision monitor holds the base still until the range memory runs.
            end = time.monotonic() + 120.0
            while time.monotonic() < end and not (memory and poses):
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertTrue(memory and poses, 'the mock robot did not come up')
            end = time.monotonic() + 120.0
            # Drive 1.2 m forward over open floor, turn round, and drive 1 m back. slam_toolbox
            # adds a scan for each 0.2 m travelled; it adds none while the robot only turns.
            phase, mark = 'out', poses[-1].position
            next_send = time.monotonic()
            while time.monotonic() < end and phase != 'done':
                here = poses[-1]
                gone = math.hypot(here.position.x - mark.x, here.position.y - mark.y)
                yaw = 2.0 * math.atan2(here.orientation.z, here.orientation.w)
                if phase == 'out' and gone > 1.2:
                    phase, last_yaw, turned_now = 'turn', yaw, 0.0
                elif phase == 'turn':
                    turned_now += abs(math.remainder(yaw - last_yaw, 2.0 * math.pi))
                    last_yaw = yaw
                    if turned_now > math.pi:
                        phase, mark = 'back', here.position
                elif phase == 'back' and gone > 1.0:
                    phase = 'done'
                if time.monotonic() >= next_send:
                    cmd = TwistStamped()
                    cmd.header.stamp = node.get_clock().now().to_msg()
                    cmd.header.frame_id = 'base_link'
                    if phase in ('out', 'back'):
                        cmd.twist.linear.x = 0.15
                    elif phase == 'turn':
                        cmd.twist.angular.z = 0.4
                    turn.publish(cmd)
                    next_send += 0.02
                rclpy.spin_once(node, timeout_sec=0.01)
            # Give slam_toolbox time to publish a map with the last scans.
            settle = time.monotonic() + 10.0
            while time.monotonic() < settle and not (
                    maps and sum(1 for v in maps[-1].data if v > 50) > 100):
                rclpy.spin_once(node, timeout_sec=0.1)
            yaws = [2.0 * math.atan2(p.orientation.z, p.orientation.w) for p in poses]
            turned = sum(abs(math.remainder(b - a, 2.0 * math.pi))
                         for a, b in zip(yaws, yaws[1:]))
            moved = sum(math.hypot(b.position.x - a.position.x, b.position.y - a.position.y)
                        for a, b in zip(poses, poses[1:]))
            self.assertEqual(phase, 'done', f'the robot stopped short, in phase {phase}')
            self.assertTrue(maps, 'no map published')
            grid = maps[-1]
            occupied = sum(1 for v in grid.data if v > 50)
            free = sum(1 for v in grid.data if v == 0)
            nodes = len(graphs[-1].markers) if graphs else 'no'
            self.assertGreater(
                occupied, 100,
                f'the map shows almost no walls after moving {moved:.2f} m and turning '
                f'{turned:.1f} rad '
                f'({len(maps)} maps, {grid.info.width}x{grid.info.height} cells, '
                f'{free} free, {nodes} graph markers)')
            # The room is 8 m by 6 m: the map must span most of it.
            self.assertGreater(grid.info.width * grid.info.resolution, 6.0)
            self.assertGreater(grid.info.height * grid.info.resolution, 4.5)
        finally:
            node.destroy_node()
            rclpy.shutdown()
