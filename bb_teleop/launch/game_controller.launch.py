"""Drive the robot with a game controller: joy_node and the adapter to /hmi/teleop."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('bb_teleop'), 'config', 'game_controller.yaml')
    return LaunchDescription([
        Node(package='joy', executable='joy_node', name='joy_node', parameters=[config]),
        Node(package='bb_teleop', executable='joy_adapter', name='joy_adapter',
             parameters=[config]),
    ])
