"""
Launch the mock robot: the whole stack's seams with no hardware.

ros2_control runs every joint on mock_components/GenericSystem, bb_sim provides
/scan and the range sensors from the simulated home, mock_safety_bridge stands
in for the safety controller, and stub_servers answers every action and service
that has no real server yet. The supervisor, the teleop mapper and the base
command chain (arbiter, range memory, collision monitor) are the real ones, and
so are place memory and GoToPlace. A real component replaces its stand-in here.

nav:=true adds Nav2, with a map and a keep-out mask made from the simulated home
(what the lidar sees, and the furniture above it that the saved map marks by hand),
and the simulator's perfect map -> odom transform. slam:=true adds slam_toolbox
in mapping mode instead of that transform, and posegraph:=<file> slam_toolbox in
localisation mode. odom_error:=true and lidar_noise:=<m> make the sensors less perfect.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml

# Real servers that have replaced their stub. Add a name from docs/contracts.md
# here when its server lands.
REAL_SERVERS = ['/act/stow', '/act/set_height', '/act/perform', '/act/go_to_place',
                '/perceive/get_place']

# odom_error:=true. A cheap encoder base: wheels that over-read distance by 2 % and turns
# by 4 % (wheel track and diameter a little off), and random slip.
ODOM_ERROR = {'odom_scale_error': 0.02, 'odom_turn_error': 0.04,
              'odom_slip': 0.01, 'odom_slip_yaw': 0.01}


def controller_params(robot, controllers_path):
    """Write the controller parameters, filled from robot.yaml, to a temporary file."""
    with open(controllers_path) as stream:
        params = yaml.safe_load(stream)
    drive = params['diff_drive_controller']['ros__parameters']
    drive['wheel_separation'] = float(robot['geometry']['wheel_track'])
    drive['wheel_radius'] = float(robot['geometry']['wheel_radius'])
    drive['cmd_vel_timeout'] = float(robot['limits']['command_timeout'])
    drive['linear']['x']['max_velocity'] = float(robot['limits']['base_max_speed'])
    drive['linear']['x']['min_velocity'] = -float(robot['limits']['base_max_speed'])
    drive['angular']['z']['max_velocity'] = float(robot['limits']['base_max_turn'])
    drive['angular']['z']['min_velocity'] = -float(robot['limits']['base_max_turn'])
    handle, path = tempfile.mkstemp(prefix='bb_controllers_', suffix='.yaml')
    with os.fdopen(handle, 'w') as stream:
        yaml.safe_dump(params, stream)
    return path


def launch_setup(context):
    description = get_package_share_directory('bb_description')
    bringup = get_package_share_directory('bb_bringup')
    robot_yaml = LaunchConfiguration('robot_yaml').perform(context)
    home = LaunchConfiguration('home').perform(context)
    control = LaunchConfiguration('control').perform(context)
    nav = LaunchConfiguration('nav').perform(context) == 'true'
    slam = LaunchConfiguration('slam').perform(context) == 'true'
    lidar_noise = float(LaunchConfiguration('lidar_noise').perform(context))
    odom_error = LaunchConfiguration('odom_error').perform(context) == 'true'
    nav_map = LaunchConfiguration('map').perform(context)
    keepout = LaunchConfiguration('keepout_mask').perform(context)
    places = LaunchConfiguration('places').perform(context) or home
    posegraph = LaunchConfiguration('posegraph').perform(context)
    localize = bool(posegraph)
    extra_servers = [name.strip() for name in
                     LaunchConfiguration('real_servers').perform(context).split(',')
                     if name.strip()]
    with open(robot_yaml) as stream:
        robot = yaml.safe_load(stream)
    arm, lift = robot['body']['arm'], robot['body']['lift']

    urdf = xacro.process_file(
        os.path.join(description, 'urdf', 'bhidu.urdf.xacro'),
        mappings={'robot_yaml': robot_yaml, 'arm': arm, 'lift': lift, 'mock': 'true'},
    ).toxml()
    params = controller_params(robot, os.path.join(bringup, 'config', 'controllers.yaml'))

    controllers = ['joint_state_broadcaster']
    if lift == 'carriage':
        controllers.append('lift_controller')
    if arm != 'none':
        controllers += ['arm_controller', 'gripper_controller']

    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': urdf}],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[params],
            remappings=[('~/robot_description', '/robot_description')],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=controllers,
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'diff_drive_controller', '--controller-ros-args',
                # The collision monitor is the only publisher to the drive controller.
                '-r /diff_drive_controller/cmd_vel:=/act/cmd_vel/safe'
                ' -r /diff_drive_controller/odom:=/odom'],
            output='screen',
        ),
        Node(
            package='bb_sim',
            executable='home_sim',
            parameters=[{'home': home, 'robot_yaml': robot_yaml,
                         'publish_map_tf': not (slam or localize),
                         'range_noise': lidar_noise, **(ODOM_ERROR if odom_error else {})}],
            output='screen',
        ),
        Node(
            package='bb_testing',
            executable='mock_safety_bridge',
            output='screen',
        ),
        Node(
            package='bb_safety',
            executable='supervisor',
            parameters=[{'control': control}],
            output='screen',
        ),
        Node(
            package='bb_skills',
            executable='arm_skills',
            parameters=[{'robot_yaml': robot_yaml}],
            output='screen',
        ),
        Node(
            package='bb_teleop',
            executable='teleop_mapper',
            parameters=[{
                'max_speed': float(robot['limits']['base_max_speed']),
                'max_turn': float(robot['limits']['base_max_turn']),
                'max_reverse': float(robot['limits']['base_max_reverse']),
            }],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('bb_skills'), 'launch', 'motion_chain.launch.py')),
            launch_arguments={'robot_yaml': robot_yaml}.items(),
        ),
        Node(
            package='bb_testing',
            executable='stub_servers',
            parameters=[{'skip': REAL_SERVERS + extra_servers}],
            output='screen',
        ),
        # The simulated home's places stand in for the saved places of the real home.
        Node(
            package='bb_perception',
            executable='place_memory',
            parameters=[{'places_file': places}],
            output='screen',
        ),
        Node(
            package='bb_skills',
            executable='go_to_place',
            output='screen',
        ),
    ]
    if nav:
        if not nav_map:
            from bb_sim.home import Home
            from bb_sim.map_export import export
            # The top range-sensor row stands for the robot's height, as in room_tour.
            rangers = robot['rangers']
            top = rangers['first_row_height'] + (rangers['rows'] - 1) * rangers['spacing']
            nav_map, keepout = export(
                Home.load(home), tempfile.mkdtemp(prefix='bb_map_'),
                float(robot['geometry']['lidar_height']), float(top))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'navigation.launch.py')),
            launch_arguments={
                'robot_yaml': robot_yaml, 'map': nav_map, 'keepout_mask': keepout}.items()))
    if localize:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'localization.launch.py')),
            launch_arguments={'posegraph': posegraph}.items()))
    if slam:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'mapping.launch.py'))))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_yaml',
            default_value=os.path.join(
                get_package_share_directory('bb_description'), 'config', 'robot.yaml'),
            description='Flags, geometry and calibration of the body.'),
        DeclareLaunchArgument(
            'home',
            default_value=os.path.join(
                get_package_share_directory('bb_sim'), 'homes', 'sample_home.yaml'),
            description='The simulated home.'),
        DeclareLaunchArgument(
            'control', default_value='manual', choices=['manual', 'auto'],
            description='Control mode the supervisor starts in.'),
        DeclareLaunchArgument(
            'nav', default_value='false', choices=['true', 'false'],
            description='Run Nav2 on a map made from the simulated home.'),
        DeclareLaunchArgument(
            'slam', default_value='false', choices=['true', 'false'],
            description='Run slam_toolbox mapping in place of the simulated map -> odom.'),
        DeclareLaunchArgument(
            'lidar_noise', default_value='0.0',
            description='Standard deviation in metres of the simulated lidar ranges.'),
        DeclareLaunchArgument(
            'odom_error', default_value='false', choices=['true', 'false'],
            description='Make the true motion drift from the wheel odometry, as on a real base.'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Map for Nav2 (nav2_map_server YAML) in place of one made from the home.'),
        DeclareLaunchArgument(
            'keepout_mask', default_value='',
            description='Keep-out mask that goes with map.'),
        DeclareLaunchArgument(
            'places', default_value='',
            description='YAML file with the saved places, if not the home file.'),
        DeclareLaunchArgument(
            'posegraph', default_value='',
            description='Localise with slam_toolbox in this saved pose graph (no extension), '
                        'in place of the simulated map -> odom.'),
        DeclareLaunchArgument(
            'real_servers', default_value='',
            description='More servers, comma separated, that a launch file around this one runs '
                        'itself, so their stubs stay off (Bhidu serves /hmi/ask_user).'),
        OpaqueFunction(function=launch_setup),
    ])
