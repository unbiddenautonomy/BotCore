"""
MoveIt for Bhidu's arm and lift: move_group with OMPL and pick_ik, and optionally Servo.

Start it next to a robot that already publishes /joint_states and serves the
controllers, such as bb_bringup's mock_robot.launch.py. The description is built
from the same robot.yaml, so the body (arm and lift) always matches.

    ros2 launch bb_moveit_config move_group.launch.py servo:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_param_builder import ParameterBuilder
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
import yaml


def launch_setup(context):
    description = get_package_share_directory('bb_description')
    robot_yaml = LaunchConfiguration('robot_yaml').perform(context)
    with open(robot_yaml) as stream:
        body = yaml.safe_load(stream)['body']
    mappings = {'robot_yaml': robot_yaml, 'arm': body['arm'], 'lift': body['lift'],
                'mock': LaunchConfiguration('mock').perform(context)}

    moveit_config = (
        MoveItConfigsBuilder('bhidu', package_name='bb_moveit_config')
        .robot_description(
            file_path=os.path.join(description, 'urdf', 'bhidu.urdf.xacro'),
            mappings=mappings)
        .robot_description_semantic(
            file_path='config/bhidu.srdf.xacro',
            mappings={k: mappings[k] for k in ('robot_yaml', 'arm', 'lift')})
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .planning_scene_monitor(
            publish_robot_description=False, publish_robot_description_semantic=True)
        .to_moveit_configs()
    )

    servo_params = {
        'moveit_servo': ParameterBuilder('bb_moveit_config').yaml('config/servo.yaml').to_dict()
    }

    return [
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            parameters=[moveit_config.to_dict(), {'use_sim_time': False}],
            output='screen',
        ),
        Node(
            package='moveit_servo',
            executable='servo_node',
            name='servo_node',
            parameters=[
                servo_params,
                {'update_period': 0.02, 'planning_group_name': 'arm'},
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                moveit_config.joint_limits,
            ],
            condition=IfCondition(LaunchConfiguration('servo')),
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_yaml',
            default_value=os.path.join(
                get_package_share_directory('bb_description'), 'config', 'robot.yaml'),
            description='Flags, geometry and calibration of the body.'),
        DeclareLaunchArgument('mock', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'servo', default_value='false', choices=['true', 'false'],
            description='Also start MoveIt Servo for jogging the arm.'),
        OpaqueFunction(function=launch_setup),
    ])
