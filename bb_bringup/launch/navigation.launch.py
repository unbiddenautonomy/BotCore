"""
Launch Nav2 for Bhidu: map and keep-out mask servers, planner, controller and navigator.

Nav2 publishes only /act/cmd_vel/nav, into the motion arbiter. Localisation is not
started here: the light simulator publishes map -> odom, and on the robot
localization.launch.py runs slam_toolbox against a saved map.

Arguments: robot_yaml, map (a nav2_map_server YAML), keepout_mask (the same
format; occupied cells are keep-out), and bt (the NavigateToPose tree).
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


class NoAliasDumper(yaml.SafeDumper):

    def ignore_aliases(self, data):
        return True


def footprint(geometry):
    half_x, half_y = geometry['footprint_length'] / 2.0, geometry['footprint_width'] / 2.0
    corners = ((half_x, half_y), (-half_x, half_y), (-half_x, -half_y), (half_x, -half_y))
    return '[' + ', '.join(f'[{x:.3f}, {y:.3f}]' for x, y in corners) + ']'


def nav2_params(robot, map_yaml, mask_yaml, bt_xml, template):
    """Return the path of a Nav2 parameter file filled in for this body and map."""
    with open(template) as stream:
        params = yaml.safe_load(stream)
    rangers = robot['rangers']
    topics = []
    if robot['capabilities']['has_upper_rangers']:
        topics = [f'/sense/rangers/r{row}c{col}'
                  for row in range(rangers['rows']) for col in range(rangers['columns'])]
    for name in ('local_costmap', 'global_costmap'):
        costmap = params[name][name]['ros__parameters']
        costmap['footprint'] = footprint(robot['geometry'])
        if 'range_layer' not in costmap['plugins']:
            continue
        if topics:
            costmap['range_layer']['topics'] = list(topics)
        else:
            costmap['plugins'].remove('range_layer')
            del costmap['range_layer']
    params['map_server']['ros__parameters']['yaml_filename'] = map_yaml
    params['filter_mask_server']['ros__parameters']['yaml_filename'] = mask_yaml
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = bt_xml
    handle, path = tempfile.mkstemp(prefix='bb_nav2_', suffix='.yaml')
    with os.fdopen(handle, 'w') as stream:
        yaml.dump(params, stream, Dumper=NoAliasDumper)  # rcl rejects YAML aliases.
    return path


def launch_setup(context):
    bringup = get_package_share_directory('bb_bringup')
    with open(LaunchConfiguration('robot_yaml').perform(context)) as stream:
        robot = yaml.safe_load(stream)
    params = nav2_params(
        robot,
        LaunchConfiguration('map').perform(context),
        LaunchConfiguration('keepout_mask').perform(context),
        LaunchConfiguration('bt').perform(context),
        os.path.join(bringup, 'config', 'nav2.yaml'))

    def node(package, executable, name=None, remappings=()):
        return Node(package=package, executable=executable, name=name or executable,
                    parameters=[params], remappings=list(remappings), output='screen')

    return [
        node('nav2_map_server', 'map_server'),
        node('nav2_map_server', 'map_server', name='filter_mask_server'),
        node('nav2_map_server', 'costmap_filter_info_server'),
        node('nav2_planner', 'planner_server'),
        node('nav2_controller', 'controller_server',
             remappings=[('cmd_vel', '/act/cmd_vel/nav')]),
        node('nav2_bt_navigator', 'bt_navigator'),
        # Started a little after the servers: a change_state call sent before the client and
        # service have fully discovered each other can lose its response, and the lifecycle
        # manager then waits for it forever.
        TimerAction(period=3.0, actions=[
            node('nav2_lifecycle_manager', 'lifecycle_manager',
                 name='lifecycle_manager_navigation')]),
    ]


def generate_launch_description():
    bringup = get_package_share_directory('bb_bringup')
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_yaml',
            default_value=os.path.join(
                get_package_share_directory('bb_description'), 'config', 'robot.yaml'),
            description='Flags, geometry and calibration of the body.'),
        DeclareLaunchArgument('map', description='The map, as a nav2_map_server YAML file.'),
        DeclareLaunchArgument(
            'keepout_mask', description='The keep-out mask, in the same format as the map.'),
        DeclareLaunchArgument(
            'bt', default_value=os.path.join(bringup, 'behavior_trees', 'navigate_to_pose.xml'),
            description='The NavigateToPose behaviour tree.'),
        OpaqueFunction(function=launch_setup),
    ])
