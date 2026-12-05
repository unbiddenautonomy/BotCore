"""
The stage 0 gate, as a test: the mock robot drives in manual mode, and every seam answers.

It launches the mock robot once and checks the base command path, the speed
cap, the command timeout, the simulated sensors, the mode and motion-enable
signals, and that every action and service in the contract has a server that
answers with a typed result code.
"""
import importlib.util
import os
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from bb_interfaces.msg import Mode, SafetyState, SkillCode, TeleopIntent
from bb_interfaces.srv import SetControlMode
from bb_testing import contract
from geometry_msgs.msg import TwistStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import JointState, LaserScan, PointCloud2, Range
from std_msgs.msg import Bool
import yaml

START_TIMEOUT = 60.0


def real_servers():
    """Names whose stub the launch file has replaced with a real server."""
    path = os.path.join(
        get_package_share_directory('bb_bringup'), 'launch', 'mock_robot.launch.py')
    spec = importlib.util.spec_from_file_location('mock_robot_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return set(module.REAL_SERVERS)


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('bb_bringup'), 'launch', 'mock_robot.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file)),
        launch_testing.actions.ReadyToTest(),
    ])


class TestMockRobot(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_mock_robot')
        with open(os.path.join(
                get_package_share_directory('bb_description'), 'config', 'robot.yaml')) as f:
            cls.robot = yaml.safe_load(f)
        cls.last = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, msg_type, topic, qos in (
                ('odom', Odometry, '/odom', 10),
                ('joints', JointState, '/joint_states', 10),
                ('scan', LaserScan, '/scan', qos_profile_sensor_data),
                ('ranger', Range, contract.TOPIC_RANGERS + '/r0c1', qos_profile_sensor_data),
                ('enable', Bool, contract.TOPIC_MOTION_ENABLE, 10),
                ('safety', SafetyState, contract.TOPIC_SAFETY_STATE, 10),
                ('mode', Mode, contract.TOPIC_MODE, latched),
                ('range_memory', PointCloud2, '/perceive/range_memory', 10)):
            cls.node.create_subscription(
                msg_type, topic, lambda msg, key=key: cls.last.__setitem__(key, msg), qos)
        # Drive as a skill would: through the arbiter and the collision monitor.
        cls.cmd_pub = cls.node.create_publisher(TwistStamped, contract.TOPIC_CMD_SKILL, 10)
        cls.teleop_pub = cls.node.create_publisher(TeleopIntent, contract.TOPIC_TELEOP, 10)
        cls.set_mode = cls.node.create_client(SetControlMode, contract.SET_CONTROL_MODE)

        # Wait for the whole chain to the wheels: the drive controller's odometry, the
        # collision monitor, and the range memory it needs before it lets the base move.
        end = time.monotonic() + START_TIMEOUT
        while time.monotonic() < end and not (
                {'odom', 'range_memory'} <= cls.last.keys()
                and cls.node.count_publishers(contract.TOPIC_CMD_SAFE) > 0):
            rclpy.spin_once(cls.node, timeout_sec=0.1)
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            rclpy.spin_once(cls.node, timeout_sec=0.1)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, condition, timeout, each=None):
        """Spin until condition() is true; call each() on every pass. Return success."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if each is not None:
                each()
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def wait_for(self, key):
        self.last.pop(key, None)
        self.assertTrue(
            self.spin_until(lambda: key in self.last, START_TIMEOUT), f'no message on {key}')
        return self.last[key]

    def drive(self, speed, seconds):
        self.set_control(Mode.CONTROL_AUTO)  # Skill commands move the base only in auto.

        def send():
            cmd = TwistStamped()
            cmd.header.stamp = self.node.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_link'
            cmd.twist.linear.x = speed
            self.cmd_pub.publish(cmd)
        self.spin_until(lambda: False, seconds, each=send)

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(timeout_sec=START_TIMEOUT), client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.done(), f'{client.srv_name} did not answer')
        return future.result()

    def set_control(self, control):
        response = self.call(
            self.set_mode, SetControlMode.Request(control=control, source='test'))
        self.assertTrue(response.accepted)
        self.assertEqual(response.code, SkillCode.SUCCESS)

    def test_drives_forward_and_stops_when_commands_stop(self):
        start = self.wait_for('odom').pose.pose.position.x
        self.drive(0.1, 3.0)
        moved = self.wait_for('odom').pose.pose.position.x - start
        self.assertGreater(moved, 0.2)
        self.assertLess(moved, 0.4)
        # Setpoints stop arriving: the controller must zero the wheels by itself.
        timeout = self.robot['limits']['command_timeout']
        self.assertTrue(self.spin_until(
            lambda: abs(self.last['odom'].twist.twist.linear.x) < 1e-3, timeout + 1.0))

    def test_speed_cap_holds(self):
        cap = self.robot['limits']['base_max_speed']
        self.wait_for('odom')
        self.drive(3.0 * cap, 1.5)
        speed = self.wait_for('odom').twist.twist.linear.x
        self.assertGreater(speed, 0.5 * cap)
        self.assertLess(speed, 1.2 * cap)  # odometry is a rolling mean, so allow jitter

    def test_joint_states_cover_the_body(self):
        names = set(self.wait_for('joints').name)
        self.assertLessEqual(
            {'left_wheel_joint', 'right_wheel_joint', 'lift_joint', 'shoulder_pan'}, names)

    def test_simulated_sensors_publish(self):
        scan = self.wait_for('scan')
        self.assertEqual(scan.header.frame_id, 'lidar_link')
        fov = self.robot['geometry'].get('lidar_fov_deg', 360.0)
        self.assertEqual(len(scan.ranges), 360 if fov >= 360.0 else int(round(fov)) + 1)
        self.assertTrue(any(0.1 < r < 12.0 for r in scan.ranges))
        ranger = self.wait_for('ranger')
        self.assertEqual(ranger.header.frame_id, 'ranger_r0c1_link')

    def test_manual_mode_needs_a_held_pinch(self):
        self.set_control(Mode.CONTROL_MANUAL)
        self.assertTrue(self.spin_until(
            lambda: self.last.get('mode') is not None
            and self.last['mode'].control == Mode.CONTROL_MANUAL, 5.0))
        self.assertEqual(self.wait_for('safety').state, SafetyState.STATE_RUN)
        self.assertTrue(self.spin_until(lambda: not self.last['enable'].data, 2.0))

        def hold():
            intent = TeleopIntent(gesture=TeleopIntent.GESTURE_DRIVE, hold=True)
            intent.header.stamp = self.node.get_clock().now().to_msg()
            self.teleop_pub.publish(intent)
        self.wait_for('enable')
        self.assertTrue(self.spin_until(lambda: self.last['enable'].data, 2.0, each=hold))
        # Letting go: silence on /hmi/teleop must read as an open hand.
        self.assertTrue(self.spin_until(lambda: not self.last['enable'].data, 1.0))

    def test_mode_switch(self):
        self.set_control(Mode.CONTROL_AUTO)
        self.assertTrue(self.spin_until(
            lambda: self.last.get('mode') is not None
            and self.last['mode'].control == Mode.CONTROL_AUTO, 5.0))
        self.wait_for('enable')
        self.assertTrue(self.spin_until(lambda: self.last['enable'].data, 2.0))
        self.set_control(Mode.CONTROL_MANUAL)
        response = self.call(self.set_mode, SetControlMode.Request(control=99, source='test'))
        self.assertFalse(response.accepted)

    def test_every_action_answers_with_its_code(self):
        real = real_servers()
        for entry in contract.ACTIONS:
            if entry.name in real:
                continue  # its own package's contract test checks every code
            with self.subTest(action=entry.name):
                action = contract.action_type(entry)
                client = ActionClient(self.node, action, entry.name)
                self.assertTrue(client.wait_for_server(timeout_sec=START_TIMEOUT))
                goal_future = client.send_goal_async(action.Goal())
                rclpy.spin_until_future_complete(self.node, goal_future, timeout_sec=10.0)
                self.assertTrue(goal_future.done())
                handle = goal_future.result()
                self.assertTrue(handle.accepted)
                result_future = handle.get_result_async()
                rclpy.spin_until_future_complete(self.node, result_future, timeout_sec=10.0)
                self.assertTrue(result_future.done())
                wrapped = result_future.result()
                self.assertEqual(wrapped.result.code, getattr(SkillCode, entry.stub_code))
                self.assertNotEqual(wrapped.result.detail, '')
                self.assertEqual(wrapped.status, GoalStatus.STATUS_ABORTED)
                client.destroy()

    def test_every_service_answers_with_its_code(self):
        for entry in contract.SERVICES:
            with self.subTest(service=entry.name):
                service = contract.service_type(entry)
                client = self.node.create_client(service, entry.name)
                response = self.call(client, service.Request())
                self.assertEqual(response.code, getattr(SkillCode, entry.stub_code))
                self.node.destroy_client(client)
