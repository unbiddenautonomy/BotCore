"""slam_toolbox builds a map of the simulated home from the mock robot's lidar."""
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

HOME = os.path.join(get_package_share_directory('bb_sim'), 'homes', 'obstacle_course.yaml')


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('bb_bringup'), 'launch', 'mock_robot.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'home': HOME, 'slam': 'true'}.items()),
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
        try:
            end = time.monotonic() + 120.0
            while time.monotonic() < end and not (
                    maps and sum(1 for v in maps[-1].data if v > 50) > 100):
                rclpy.spin_once(node, timeout_sec=0.2)
            self.assertTrue(maps, 'no map published')
            grid = maps[-1]
            occupied = sum(1 for v in grid.data if v > 50)
            self.assertGreater(occupied, 100, 'the map shows almost no walls')
            # The room is 8 m by 6 m: the map must span most of it.
            self.assertGreater(grid.info.width * grid.info.resolution, 6.0)
            self.assertGreater(grid.info.height * grid.info.resolution, 4.5)
        finally:
            node.destroy_node()
            rclpy.shutdown()
