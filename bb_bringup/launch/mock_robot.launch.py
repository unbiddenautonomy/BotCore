"""
Launch the mock robot: bringup.launch.py with every part a stand-in, in the simulated home.

ros2_control runs every joint on mock_components/GenericSystem, bb_sim provides /scan and
the range sensors from the simulated home, and mock_safety_bridge stands in for the safety
controller. Every other argument of bringup.launch.py (home, control, nav, slam,
posegraph, odom_error, lidar_noise and the rest) passes through.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource

STAND_INS = {'base': 'mock', 'arm': 'mock', 'lift': 'mock', 'lidar': 'sim', 'safety': 'mock'}


def include(context):
    arguments = dict(context.launch_configurations)
    arguments.update(STAND_INS)
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('bb_bringup'), 'launch', 'bringup.launch.py')),
        launch_arguments=arguments.items())]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=include)])
