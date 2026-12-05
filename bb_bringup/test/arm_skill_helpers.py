"""Shared pieces of the SetHeight and Stow contract tests."""
import copy
import os
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from bb_interfaces.msg import SkillCode
from bb_interfaces.srv import SetControlMode
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
import yaml

START_TIMEOUT = 60.0
CODE_NAMES = {getattr(SkillCode, n): n for n in dir(SkillCode) if n.isupper()}


def robot_yaml(**changes):
    """Write robot.yaml with changes, as {section: {key: value}}, to a temporary file."""
    path = os.path.join(get_package_share_directory('bb_description'), 'config', 'robot.yaml')
    with open(path) as stream:
        robot = yaml.safe_load(stream)
    robot = copy.deepcopy(robot)
    for section, values in changes.items():
        robot[section].update(values)
    handle, out = tempfile.mkstemp(prefix='bb_robot_', suffix='.yaml')
    with os.fdopen(handle, 'w') as stream:
        yaml.safe_dump(robot, stream)
    return out, robot


def mock_robot(robot_yaml_path, control='auto'):
    launch_file = os.path.join(
        get_package_share_directory('bb_bringup'), 'launch', 'mock_robot.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'robot_yaml': robot_yaml_path, 'control': control}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class SkillClient:
    """A test node that sends skill goals and watches joints and motion enable."""

    def __init__(self, name):
        self.node = rclpy.create_node(name)
        self.joints = {}
        self.enabled = None
        self.node.create_subscription(
            JointState, '/joint_states',
            lambda msg: self.joints.update(zip(msg.name, msg.position)), 10)
        self.node.create_subscription(
            Bool, '/safety/motion_enable',
            lambda msg: setattr(self, 'enabled', msg.data), 10)
        self.set_mode = self.node.create_client(SetControlMode, '/plan/set_control_mode')

    def spin_for(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if until is not None and until():
                return True
        return until is None

    def control(self, control):
        assert self.set_mode.wait_for_service(timeout_sec=START_TIMEOUT)
        future = self.set_mode.call_async(SetControlMode.Request(control=control, source='test'))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        assert future.result().accepted

    def send(self, action, name, goal):
        """Send a goal and return its handle, with feedback phases collected on handle.phases."""
        client = ActionClient(self.node, action, name)
        assert client.wait_for_server(timeout_sec=START_TIMEOUT), name
        phases = []
        future = client.send_goal_async(
            goal, feedback_callback=lambda msg: phases.append(msg.feedback.phase))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        handle = future.result()
        assert handle.accepted
        handle.phases = phases
        handle.client = client
        return handle

    def result(self, handle, timeout):
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        assert future.done(), 'the skill did not finish in time'
        return future.result().status, future.result().result

    def run(self, action, name, goal, timeout=60.0):
        return self.result(self.send(action, name, goal), timeout)
