"""
Map a room with nothing but the RPLIDAR C1 and a laptop: no base, no wheel odometry.

Carry the lidar level and walk slowly. rf2o_laser_odometry works out how the lidar moved
from one scan to the next, which stands in for wheel odometry, and slam_toolbox builds the
map with the same settings the robot uses. Neither the lidar driver nor rf2o is released
for Jazzy, so build them from source first: docs/room_mapping.md has the steps.

    ros2 launch bb_bringup room_mapping.launch.py serial_port:=/dev/ttyUSB0

Save the map as the robot will use it:

    ros2 run nav2_map_server map_saver_cli -f ~/bhidu_maps/room
    ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
        "{filename: '$HOME/bhidu_maps/room'}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('bb_bringup')
    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='The lidar\'s USB serial port.'),
        DeclareLaunchArgument(
            'lidar_height', default_value='0.0',
            description='Height of the lidar above base_link, in metres. It does not change '
                        'the 2D map; set it to see the scan at its true height in RViz.'),
        # The C1 at 460800 baud, as Slamtec's sllidar_c1_launch.py runs it.
        Node(
            package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
            output='screen',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('serial_port'),
                'serial_baudrate': 460800,
                'frame_id': 'lidar_link',
                'inverted': False,
                'angle_compensate': True,
                'scan_mode': 'Standard',
            }]),
        # Carried by hand, the lidar is the body: base_link sits right under it.
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='lidar_mount',
            arguments=['--frame-id', 'base_link', '--child-frame-id', 'lidar_link',
                       '--z', LaunchConfiguration('lidar_height')]),
        # Scan-to-scan odometry in place of the wheels: publishes odom -> base_link.
        Node(
            package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry', output='screen',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom',
                'publish_tf': True,
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'init_pose_from_topic': '',
                'freq': 10.0,
            }]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'mapping.launch.py'))),
    ])
