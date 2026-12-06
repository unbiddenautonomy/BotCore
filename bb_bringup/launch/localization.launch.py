"""
Localise in a saved map with slam_toolbox, for Nav2 on the robot.

Argument posegraph: the file saved by /slam_toolbox/serialize_map during
mapping, without its extension. The robot must start near where mapping started,
or be given its pose with /initialpose.

slam_toolbox's own map goes out on /slam_toolbox/map, not /map: Nav2's map server
owns /map, with the saved map that may have overhangs and keep-out marked on it.
Two publishers on /map made Nav2's static layer flip between the two maps.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
import yaml


def launch_setup(context):
    with open(os.path.join(get_package_share_directory('bb_bringup'), 'config',
                           'slam_toolbox.yaml')) as stream:
        params = yaml.safe_load(stream)
    ros_params = params['slam_toolbox']['ros__parameters']
    ros_params['mode'] = 'localization'
    ros_params['map_file_name'] = LaunchConfiguration('posegraph').perform(context)
    ros_params['map_start_at_dock'] = True
    handle, path = tempfile.mkstemp(prefix='bb_localization_', suffix='.yaml')
    with os.fdopen(handle, 'w') as stream:
        yaml.safe_dump(params, stream)
    return [GroupAction([
        SetRemap(src='/map', dst='/slam_toolbox/map'),
        SetRemap(src='/map_metadata', dst='/slam_toolbox/map_metadata'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch',
                'localization_launch.py')),
            launch_arguments={'slam_params_file': path, 'autostart': 'true'}.items()),
    ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'posegraph', description='Saved pose graph, without its extension.'),
        OpaqueFunction(function=launch_setup),
    ])
