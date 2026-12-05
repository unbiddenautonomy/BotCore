"""
Launch the base command chain below the command sources: arbiter, range memory, collision monitor.

    teleop, skill, nav -> motion_arbiter -> /act/cmd_vel/arbitrated
        -> collision_monitor -> /act/cmd_vel/safe -> drive controller

The footprint polygon, the margin and the range-sensor grid come from robot.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

MARGIN = 0.06  # m added round the footprint for the collision monitor.


def footprint_points(geometry, margin):
    half_x = geometry['footprint_length'] / 2.0 + margin
    half_y = geometry['footprint_width'] / 2.0 + margin
    corners = ((half_x, half_y), (-half_x, half_y), (-half_x, -half_y), (half_x, -half_y))
    return '[' + ', '.join(f'[{x:.3f}, {y:.3f}]' for x, y in corners) + ']'


def launch_setup(context):
    with open(LaunchConfiguration('robot_yaml').perform(context)) as stream:
        robot = yaml.safe_load(stream)
    margin = float(LaunchConfiguration('margin').perform(context))
    config = os.path.join(
        get_package_share_directory('bb_skills'), 'config', 'collision_monitor.yaml')
    rangers = robot['rangers']
    has_rangers = bool(robot['capabilities']['has_upper_rangers'])

    enable_timeout = float(robot['limits']['motion_enable_timeout'])

    actions = [
        Node(package='bb_skills', executable='motion_arbiter', name='motion_arbiter',
             parameters=[{'motion_enable_timeout': enable_timeout}], output='screen'),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', output='screen',
             parameters=[config, {
                 'FootprintApproach.points': footprint_points(robot['geometry'], margin),
                 'observation_sources': ['scan', 'range_memory'] if has_rangers else ['scan'],
             }]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_collision', parameters=[config], output='screen'),
    ]
    if has_rangers:
        actions.append(Node(
            package='bb_skills', executable='range_memory', name='range_memory',
            output='screen', parameters=[{
                'rows': int(rangers['rows']),
                'columns': int(rangers['columns']),
                'row_spacing': float(rangers['spacing']),
                'fov_deg': float(rangers['fov_deg']),
                'min_range': float(rangers['min_range']),
                'max_range': float(rangers['max_range']),
            }]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_yaml',
            default_value=os.path.join(
                get_package_share_directory('bb_description'), 'config', 'robot.yaml'),
            description='Flags, geometry and calibration of the body.'),
        DeclareLaunchArgument(
            'margin', default_value=str(MARGIN),
            description='Metres added round the footprint for the collision monitor.'),
        OpaqueFunction(function=launch_setup),
    ])
