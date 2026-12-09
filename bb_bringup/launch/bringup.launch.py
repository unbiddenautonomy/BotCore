"""
Bring up Bhidu, with each part real or a stand-in, so parts can join one at a time.

    base:=mock|real    arm:=mock|real    lift:=mock|real
        A real part runs the ros2_control plugin named in robot.yaml's hardware section;
        a mock one runs mock_components/GenericSystem.
    lidar:=sim|real
        sim: bb_sim's home_sim casts /scan (and the range sensors, with safety:=mock) in the
        simulated home, and moves the robot in it by the wheel odometry. real: the RPLIDAR
        C1 through sllidar_ros2, with its port and baud from robot.yaml's lidar_driver, and
        cut to the arc the chassis leaves clear (geometry.lidar_fov_deg).
    safety:=mock|real
        mock: bb_testing's mock_safety_bridge always reports RUN (set its `state` parameter
        to stop). real: bb_safety's safety bridge, which also brings the range sensors.

All stand-ins is the mock robot (mock_robot.launch.py). The supervisor, the teleop
mapper, the base command chain (arbiter, range memory, collision monitor), place memory
and GoToPlace are the real ones in every case, and stub_servers answers every action and
service that has no real server yet. A real part whose driver is not written yet stops
the launch with a message saying so, before anything moves.

nav:=true adds Nav2. In the simulator it gets a map and a keep-out mask made from the
home (what the lidar sees, and the furniture above it that the saved map marks by hand)
and the simulator's perfect map -> odom transform; elsewhere it needs map:= and
keepout_mask:=. slam:=true adds slam_toolbox in mapping mode, and posegraph:=<file>
slam_toolbox in localisation mode, in place of that transform. odom_error:=true and
lidar_noise:=<m> make the simulated sensors less perfect.
"""
import math
import os
import tempfile

from ament_index_python.packages import (
    get_package_prefix, get_package_share_directory, PackageNotFoundError)
from ament_index_python.resources import get_resource, get_resources
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction)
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


PARTS = ('base', 'arm', 'lift')


def plugin_installed(name):
    """Return True if a ros2_control hardware plugin of this name is built and exported."""
    kind = 'hardware_interface__pluginlib__plugin'
    for package, prefix in get_resources(kind).items():
        content, _ = get_resource(kind, package)
        for line in content.replace(';', '\n').splitlines():
            path = os.path.join(prefix, line.strip())
            if line.strip() and os.path.isfile(path):
                with open(path) as stream:
                    if f'name="{name}"' in stream.read():
                        return True
    return False


def executable_installed(package, executable):
    try:
        prefix = get_package_prefix(package)
    except PackageNotFoundError:
        return False
    return os.access(os.path.join(prefix, 'lib', package, executable), os.X_OK)


def check_parts(robot, choice):
    """Raise RuntimeError naming every real part whose driver is not built yet."""
    missing = []
    present = {'base': True, 'arm': robot['body']['arm'] != 'none',
               'lift': robot['body']['lift'] != 'none'}
    for part in PARTS:
        plugin = robot['hardware'][part]
        if choice[part] == 'real' and present[part] and not plugin_installed(plugin):
            missing.append(f'{part}:=real needs the ros2_control plugin {plugin}, which is '
                           f'not built. Use {part}:=mock until it is written.')
    if choice['lidar'] == 'real':
        try:
            get_package_share_directory('sllidar_ros2')
        except PackageNotFoundError:
            missing.append('lidar:=real needs sllidar_ros2, which is not released for Jazzy: '
                           'build it from source (tools/room_mapping.repos).')
        if not executable_installed('laser_filters', 'scan_to_scan_filter_chain'):
            missing.append('lidar:=real needs laser_filters: rosdep install bb_bringup.')
    if choice['safety'] == 'real' and not executable_installed('bb_safety', 'safety_bridge'):
        missing.append('safety:=real needs bb_safety\'s safety_bridge, which comes with the '
                       'safety controller firmware and is not written yet. Use safety:=mock.')
    if missing:
        raise RuntimeError('\n'.join(missing))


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


def sensors_and_safety(context, robot, choice, home, robot_yaml, lidar_noise, odom_error,
                       publish_map_tf):
    """Return the lidar, range sensor and safety bridge nodes, simulated or real."""
    actions = []
    if choice['lidar'] == 'sim':
        actions.append(Node(
            package='bb_sim',
            executable='home_sim',
            parameters=[{'home': home, 'robot_yaml': robot_yaml,
                         'publish_map_tf': publish_map_tf,
                         'rangers': choice['safety'] == 'mock',
                         'range_noise': lidar_noise, **(ODOM_ERROR if odom_error else {})}],
            output='screen',
        ))
    else:
        driver = robot['lidar_driver']
        half_fov = math.radians(float(robot['geometry']['lidar_fov_deg'])) / 2.0
        actions += [
            Node(
                package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
                output='screen',
                parameters=[{
                    'channel_type': 'serial',
                    'serial_port': str(driver['serial_port']),
                    'serial_baudrate': int(driver['baud']),
                    'frame_id': 'lidar_link',
                    'inverted': bool(driver['inverted']),
                    'angle_compensate': True,
                    'scan_mode': str(driver['scan_mode']),
                }],
                remappings=[('scan', '/scan_raw')]),
            # The chassis blocks the back of the lidar's view. Left in, its returns would sit
            # inside the footprint and the collision monitor would never let the base move.
            # The simulated lidar casts only the clear arc already.
            Node(
                package='laser_filters', executable='scan_to_scan_filter_chain',
                name='lidar_chassis_filter', output='screen',
                parameters=[{
                    'filter1.name': 'clear_arc',
                    'filter1.type': 'laser_filters/LaserScanAngularBoundsFilter',
                    'filter1.params.lower_angle': -half_fov,
                    'filter1.params.upper_angle': half_fov,
                }],
                remappings=[('scan', '/scan_raw'), ('scan_filtered', '/scan')]),
        ]
        if choice['safety'] == 'mock' and robot['capabilities']['has_upper_rangers']:
            actions.append(LogInfo(msg=(
                'lidar:=real with safety:=mock: nothing publishes the range sensors, so the '
                'collision monitor holds the base still. For a run with no range sensors, set '
                'capabilities.has_upper_rangers to false in a copy of robot.yaml.')))
    if choice['safety'] == 'mock':
        actions.append(Node(
            package='bb_testing',
            executable='mock_safety_bridge',
            output='screen',
        ))
    else:
        actions.append(Node(
            package='bb_safety',
            executable='safety_bridge',
            parameters=[{'robot_yaml': robot_yaml}],
            output='screen',
        ))
    return actions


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
    choice = {name: LaunchConfiguration(name).perform(context)
              for name in (*PARTS, 'lidar', 'safety')}
    simulated = choice['lidar'] == 'sim'
    with open(robot_yaml) as stream:
        robot = yaml.safe_load(stream)
    arm, lift = robot['body']['arm'], robot['body']['lift']
    check_parts(robot, choice)
    if nav and not simulated and not (slam or localize):
        raise RuntimeError('nav:=true with the real lidar needs posegraph:=<saved map> '
                           '(with map:= and keepout_mask:=) or slam:=true.')
    if nav and not simulated and not nav_map:
        raise RuntimeError('nav:=true with the real lidar needs map:= and keepout_mask:=.')

    urdf = xacro.process_file(
        os.path.join(description, 'urdf', 'bhidu.urdf.xacro'),
        mappings={'robot_yaml': robot_yaml, 'arm': arm, 'lift': lift,
                  **{f'mock_{part}': str(choice[part] == 'mock').lower() for part in PARTS}},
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
    actions += sensors_and_safety(context, robot, choice, home, robot_yaml, lidar_noise,
                                  odom_error, publish_map_tf=not (slam or localize))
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
            description='The simulated home, with lidar:=sim, and its places.'),
        *[DeclareLaunchArgument(
            part, default_value='mock', choices=['mock', 'real'],
            description=f'The {part}: the plugin from robot.yaml, or a mock.')
          for part in PARTS],
        DeclareLaunchArgument(
            'lidar', default_value='sim', choices=['sim', 'real'],
            description='The lidar: the simulated home, or the RPLIDAR C1.'),
        DeclareLaunchArgument(
            'safety', default_value='mock', choices=['mock', 'real'],
            description='The safety bridge (and the range sensors behind it): mock or real.'),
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
