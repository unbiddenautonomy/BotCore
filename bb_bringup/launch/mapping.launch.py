"""
Map the home with slam_toolbox while someone drives the robot round.

Run it beside the robot bring-up (or the mock robot with slam:=true). Save the
map for Nav2 and the pose graph for localisation afterwards:

    ros2 run nav2_map_server map_saver_cli -f ~/bhidu_maps/home
    ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
        "{filename: '$HOME/bhidu_maps/home'}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('bb_bringup'), 'config', 'slam_toolbox.yaml')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch',
                'online_async_launch.py')),
            launch_arguments={'slam_params_file': params, 'autostart': 'true'}.items()),
    ])
