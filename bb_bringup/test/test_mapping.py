"""
slam_toolbox builds a map of the simulated home from the mock robot's lidar.

The robot drives forward and then turns on the spot as a skill would, in autonomous mode,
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
            start = next_send = time.monotonic()
            while time.monotonic() < end and not (
                    maps and sum(1 for v in maps[-1].data if v > 50) > 100):
                if time.monotonic() >= next_send:
                    cmd = TwistStamped()
                    cmd.header.stamp = node.get_clock().now().to_msg()
                    cmd.header.frame_id = 'base_link'
                    # About 0.9 m forward over open floor, then turn on the spot.
                    if time.monotonic() - start < 6.0:
                        cmd.twist.linear.x = 0.15
                    else:
                        cmd.twist.angular.z = 0.4
                    turn.publish(cmd)
                    next_send += 0.02
                rclpy.spin_once(node, timeout_sec=0.01)
            yaws = [2.0 * math.atan2(p.orientation.z, p.orientation.w) for p in poses]
            turned = sum(abs(math.remainder(b - a, 2.0 * math.pi))
                         for a, b in zip(yaws, yaws[1:]))
            moved = math.hypot(poses[-1].position.x - poses[0].position.x,
                               poses[-1].position.y - poses[0].position.y)
            self.assertGreater(moved + turned, 0.3, 'the robot did not move')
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
